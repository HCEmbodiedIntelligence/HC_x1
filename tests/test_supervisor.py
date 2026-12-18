"""Deterministic unit and multi-process supervision tests for hc_x1.process_group_guard and hc_x1.supervisor."""
from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
from typing import Any

from hc_x1.process_group_guard import (
    BootId,
    PipedCommandPair,
    ProcIdentity,
    SingleCommand,
    StageCommand,
    is_same_live_process,
    parse_cpuset,
    read_boot_id,
    read_proc_identity,
)
from hc_x1.supervisor import (
    BackoffRestartPolicy,
    ComponentId,
    ComponentSpec,
    FailureDomain,
    NeverRestartPolicy,
    RestartDomainRequest,
    StatusRequest,
    StopSupervisorRequest,
    SupervisorPhase,
    acquire_or_adopt_hardware_lock,
    derive_effective_status,
    load_manifest_dict,
    make_control_socket_path,
    probe_lock_held,
    reconcile_previous_session,
    resolve_active_manifest_path,
    send_control_request,
)

REPO_ROOT = Path(__file__).resolve().parents[1]


def _wait_until(predicate, *, timeout: float = 8.0, interval: float = 0.03, desc: str = "condition") -> Any:
    deadline = time.monotonic() + timeout
    last_val = None
    while time.monotonic() < deadline:
        last_val = predicate()
        if last_val:
            return last_val
        time.sleep(interval)
    raise AssertionError(f"Timed out after {timeout}s waiting for {desc} (last={last_val!r})")


def _pid_alive(pid: int) -> bool:
    return read_proc_identity(pid) is not None


def _write_plan_file(path: Path, specs: list[ComponentSpec], *, launch_flags: dict[str, Any] | None = None) -> Path:
    payload = {
        "launch_flags": launch_flags or {"arms": True, "camera": True},
        "startup_check_argv": [],
        "clean_cam_shm_offsets": False,
        "specs": [s.to_dict() for s in specs],
    }
    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    return path


def _start_supervisor_proc(
    project_root: Path,
    log_dir: Path,
    lock_file: Path,
    plan_file: Path,
    *,
    mode: str = "foreground",
) -> subprocess.Popen[str]:
    env = dict(os.environ)
    env["PYTHONPATH"] = f"{REPO_ROOT}{':' + env['PYTHONPATH'] if env.get('PYTHONPATH') else ''}"
    return subprocess.Popen(
        [
            sys.executable,
            "-u",
            "-m",
            "hc_x1.supervisor",
            "run",
            "--mode",
            mode,
            "--project-root",
            str(project_root),
            "--log-dir",
            str(log_dir),
            "--lock-file",
            str(lock_file),
            "--custom-plan-json",
            str(plan_file),
        ],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )


def test_proc_identity_and_cpuset_helpers() -> None:
    self_id = read_proc_identity(os.getpid())
    assert self_id is not None
    assert self_id.pid == os.getpid()
    assert self_id.boot_id == read_boot_id()
    assert is_same_live_process(self_id)
    forged = ProcIdentity(
        boot_id=self_id.boot_id,
        pid=self_id.pid,
        pgid=self_id.pgid,
        starttime_ticks=self_id.starttime_ticks + 999999,
    )
    assert not is_same_live_process(forged)
    wrong_boot = ProcIdentity(
        boot_id=BootId("00000000-0000-0000-0000-000000000000"),
        pid=self_id.pid,
        pgid=self_id.pgid,
        starttime_ticks=self_id.starttime_ticks,
    )
    assert not is_same_live_process(wrong_boot)
    assert parse_cpuset("0, 5-6, 8-11") == {0, 5, 6, 8, 9, 10, 11}
    long_sock = make_control_socket_path("session_" + ("x" * 140))
    assert len(str(long_sock).encode("utf-8")) <= 100


def test_sigkill_of_supervisor_releases_lock_immediately_and_reaps_sigterm_ignoring_grandchildren(
    tmp_path: Path,
) -> None:
    project_root = tmp_path / "proj"
    log_dir = project_root / "runtime" / "session_20261218_110000"
    lock_file = tmp_path / "hardware.lock"
    grandchild_pid_file = tmp_path / "grandchild.pid"

    stubborn_tree = (
        "import os, signal, subprocess, sys, time\n"
        "gc = subprocess.Popen([sys.executable, '-c', "
        "\"import os, pathlib, signal, time; "
        "signal.signal(signal.SIGTERM, signal.SIG_IGN); "
        f"pathlib.Path({str(grandchild_pid_file)!r}).write_text(str(os.getpid())); "
        "time.sleep(60)\"])\n"
        "time.sleep(60)\n"
    )
    specs = [
        ComponentSpec(
            component_id=ComponentId("upper_body"),
            domain=FailureDomain.MOTION,
            enabled=True,
            disabled_reason=None,
            log_relpath="drivers/upper_body.log",
            grace_stop_sec=0.2,
            restart_policy=NeverRestartPolicy(),
            command=SingleCommand(
                stage=StageCommand(argv=(sys.executable, "-u", "-c", stubborn_tree)),
                cpu_affinity="0",
                nice=0,
            ),
        )
    ]
    plan_file = _write_plan_file(tmp_path / "plan.json", specs, launch_flags={"arms": True, "camera": False})
    sup = _start_supervisor_proc(project_root, log_dir, lock_file, plan_file)
    try:
        _wait_until(lambda: grandchild_pid_file.is_file() and (log_dir / "manifest.json").is_file(), desc="grandchild ready")
        grandchild_pid = int(grandchild_pid_file.read_text(encoding="utf-8").strip())
        manifest = _wait_until(
            lambda: (
                m
                if (m := load_manifest_dict(log_dir / "manifest.json")).get("phase") == "running"
                and m["components"]["upper_body"]["subprocesses"]
                else None
            ),
            desc="running manifest with subprocesses",
        )
        guard_pid = int(manifest["components"]["upper_body"]["guard"]["pid"])
        child_pid = int(manifest["components"]["upper_body"]["subprocesses"][0]["pid"])
        assert manifest["components"]["upper_body"]["cpus"] == "0"
        assert manifest["components"]["upper_body"]["nice"] == 0
        assert manifest["launch_flags"] == {"arms": True, "camera": False}
        assert probe_lock_held(lock_file)

        os.kill(sup.pid, signal.SIGKILL)
        sup.wait(timeout=3.0)

        assert not probe_lock_held(lock_file), "FD_CLOEXEC must release hardware lock immediately on supervisor SIGKILL"
        _wait_until(
            lambda: not _pid_alive(guard_pid) and not _pid_alive(child_pid) and not _pid_alive(grandchild_pid),
            timeout=3.0,
            desc="guard, child, and SIGTERM-ignoring grandchild reaped after POLLHUP",
        )

        on_disk_before = (log_dir / "manifest.json").read_text(encoding="utf-8")
        effective = derive_effective_status(load_manifest_dict(log_dir / "manifest.json"), lock_held=False)
        assert effective["phase"] == "failed"
        assert effective["stop_reason"] == "supervisor_died_unexpectedly"
        assert effective["components"]["upper_body"]["kind"] == "stopped"
        assert (log_dir / "manifest.json").read_text(encoding="utf-8") == on_disk_before
    finally:
        if sup.poll() is None:
            os.kill(sup.pid, signal.SIGKILL)
            sup.wait()


def test_sighup_disconnect_stops_all_groups_cleanly(tmp_path: Path) -> None:
    project_root = tmp_path / "proj"
    log_dir = project_root / "runtime" / "session_20261218_110100"
    lock_file = tmp_path / "hardware.lock"

    specs = [
        ComponentSpec(
            component_id=ComponentId("upper_body"),
            domain=FailureDomain.MOTION,
            enabled=True,
            disabled_reason=None,
            log_relpath="drivers/upper_body.log",
            grace_stop_sec=1.0,
            restart_policy=NeverRestartPolicy(),
            command=SingleCommand(stage=StageCommand(argv=(sys.executable, "-c", "import time; time.sleep(60)"))),
        ),
        ComponentSpec(
            component_id=ComponentId("camera_bridge_head"),
            domain=FailureDomain.CAMERAS,
            enabled=True,
            disabled_reason=None,
            log_relpath="camera_bridge_head.log",
            grace_stop_sec=1.0,
            restart_policy=BackoffRestartPolicy(),
            command=SingleCommand(stage=StageCommand(argv=(sys.executable, "-c", "import time; time.sleep(60)"))),
        ),
    ]
    plan_file = _write_plan_file(tmp_path / "plan.json", specs)
    sup = _start_supervisor_proc(project_root, log_dir, lock_file, plan_file)
    try:
        manifest = _wait_until(
            lambda: (
                m
                if (log_dir / "manifest.json").is_file()
                and (m := load_manifest_dict(log_dir / "manifest.json")).get("phase") == "running"
                and m["components"]["camera_bridge_head"]["subprocesses"]
                else None
            ),
            desc="both domains running",
        )
        motion_guard = int(manifest["components"]["upper_body"]["guard"]["pid"])
        cam_guard = int(manifest["components"]["camera_bridge_head"]["guard"]["pid"])

        os.kill(sup.pid, signal.SIGHUP)
        rc = sup.wait(timeout=5.0)
        assert rc == 0
        assert not probe_lock_held(lock_file)
        assert not _pid_alive(motion_guard)
        assert not _pid_alive(cam_guard)

        final_m = load_manifest_dict(log_dir / "manifest.json")
        assert final_m["phase"] == "stopped"
        assert final_m["stop_reason"] == "signal_sighup"
    finally:
        if sup.poll() is None:
            os.kill(sup.pid, signal.SIGKILL)
            sup.wait()


def test_piped_pair_writer_crash_reaps_idle_reader_and_recovers_without_interrupting_motion(
    tmp_path: Path,
) -> None:
    project_root = tmp_path / "proj"
    log_dir = project_root / "runtime" / "session_20261218_110200"
    lock_file = tmp_path / "hardware.lock"
    reader_pid_file = tmp_path / "reader.pid"
    writer_attempt_file = tmp_path / "writer.attempts"

    idle_reader_code = (
        "import os, pathlib, time\n"
        f"pathlib.Path({str(reader_pid_file)!r}).write_text(str(os.getpid()))\n"
        "time.sleep(60)\n"
    )
    flaky_writer_code = (
        "import pathlib, sys, time\n"
        f"p = pathlib.Path({str(writer_attempt_file)!r})\n"
        "n = int(p.read_text()) + 1 if p.exists() else 1\n"
        "p.write_text(str(n))\n"
        "if n == 1:\n"
        "    time.sleep(0.15)\n"
        "    sys.exit(42)\n"
        "sys.stdin.buffer.read()\n"
    )

    specs = [
        ComponentSpec(
            component_id=ComponentId("upper_body"),
            domain=FailureDomain.MOTION,
            enabled=True,
            disabled_reason=None,
            log_relpath="drivers/upper_body.log",
            grace_stop_sec=1.0,
            restart_policy=NeverRestartPolicy(),
            command=SingleCommand(stage=StageCommand(argv=(sys.executable, "-c", "import time; time.sleep(60)"))),
        ),
        ComponentSpec(
            component_id=ComponentId("camera_domain_relay"),
            domain=FailureDomain.CAMERAS,
            enabled=True,
            disabled_reason=None,
            log_relpath="camera_domain_relay.log",
            grace_stop_sec=0.5,
            restart_policy=BackoffRestartPolicy(initial_backoff_sec=0.55, max_backoff_sec=2.0),
            command=PipedCommandPair(
                reader=StageCommand(
                    argv=(sys.executable, "-u", "-c", idle_reader_code),
                    env_set=(("ROS_DOMAIN_ID", "21"),),
                ),
                writer=StageCommand(
                    argv=(sys.executable, "-u", "-c", flaky_writer_code),
                    env_set=(("ROS_DOMAIN_ID", "0"),),
                ),
            ),
        ),
    ]
    plan_file = _write_plan_file(tmp_path / "plan.json", specs)
    sup = _start_supervisor_proc(project_root, log_dir, lock_file, plan_file)
    try:
        _wait_until(lambda: reader_pid_file.is_file() and (log_dir / "manifest.json").is_file(), desc="initial reader spawn")
        first_reader_pid = int(reader_pid_file.read_text(encoding="utf-8").strip())
        initial_m = load_manifest_dict(log_dir / "manifest.json")
        motion_guard_pid = int(initial_m["components"]["upper_body"]["guard"]["pid"])

        degraded_m = _wait_until(
            lambda: (
                m
                if (m := load_manifest_dict(log_dir / "manifest.json")).get("phase") == "degraded"
                and m["components"]["camera_domain_relay"]["kind"] == "backoff"
                else None
            ),
            timeout=3.0,
            desc="degraded backoff after writer crash",
        )
        assert not _pid_alive(first_reader_pid), "idle reader must be reaped immediately when writer exits"
        relay_backoff = degraded_m["components"]["camera_domain_relay"]
        assert relay_backoff["failure_role"] == "writer"
        assert relay_backoff["last_exit_code"] == 42
        assert degraded_m["domains"]["motion"]["health"] == "running"
        assert int(degraded_m["components"]["upper_body"]["guard"]["pid"]) == motion_guard_pid

        recovered_m = _wait_until(
            lambda: (
                m
                if (m := load_manifest_dict(log_dir / "manifest.json")).get("phase") == "running"
                and m["components"]["camera_domain_relay"]["generation"] == 2
                and len(m["components"]["camera_domain_relay"]["subprocesses"]) == 2
                else None
            ),
            timeout=4.0,
            desc="relay recovery to running generation 2",
        )
        assert recovered_m["components"]["camera_domain_relay"]["restarts"] == 1
        roles = {s["role"] for s in recovered_m["components"]["camera_domain_relay"]["subprocesses"]}
        assert roles == {"reader", "writer"}
        assert int(recovered_m["components"]["upper_body"]["guard"]["pid"]) == motion_guard_pid
        assert recovered_m["components"]["upper_body"]["restarts"] == 0

        stop_resp = send_control_request(project_root, StopSupervisorRequest(timeout_sec=5.0))
        assert stop_resp.ok
        assert sup.wait(timeout=5.0) == 0
    finally:
        if sup.poll() is None:
            os.kill(sup.pid, signal.SIGKILL)
            sup.wait()



def test_motion_component_crash_triggers_immediate_full_stack_shutdown(tmp_path: Path) -> None:
    project_root = tmp_path / "proj"
    log_dir = project_root / "runtime" / "session_20261218_110300"
    lock_file = tmp_path / "hardware.lock"

    specs = [
        ComponentSpec(
            component_id=ComponentId("upper_body"),
            domain=FailureDomain.MOTION,
            enabled=True,
            disabled_reason=None,
            log_relpath="drivers/upper_body.log",
            grace_stop_sec=0.5,
            restart_policy=NeverRestartPolicy(),
            command=SingleCommand(
                stage=StageCommand(argv=(sys.executable, "-c", "import sys, time; time.sleep(0.35); sys.exit(7)"))
            ),
        ),
        ComponentSpec(
            component_id=ComponentId("camera_bridge_head"),
            domain=FailureDomain.CAMERAS,
            enabled=True,
            disabled_reason=None,
            log_relpath="camera_bridge_head.log",
            grace_stop_sec=0.5,
            restart_policy=BackoffRestartPolicy(),
            command=SingleCommand(stage=StageCommand(argv=(sys.executable, "-c", "import time; time.sleep(60)"))),
        ),
    ]
    plan_file = _write_plan_file(tmp_path / "plan.json", specs)
    sup = _start_supervisor_proc(project_root, log_dir, lock_file, plan_file)
    try:
        running_m = _wait_until(
            lambda: (
                m
                if (log_dir / "manifest.json").is_file()
                and (m := load_manifest_dict(log_dir / "manifest.json")).get("phase") == "running"
                else None
            ),
            desc="initial running phase before motion crash",
        )
        cam_guard_pid = int(running_m["components"]["camera_bridge_head"]["guard"]["pid"])

        rc = sup.wait(timeout=5.0)
        assert rc == 7
        assert not probe_lock_held(lock_file)
        assert not _pid_alive(cam_guard_pid)

        final_m = load_manifest_dict(log_dir / "manifest.json")
        assert final_m["phase"] == "failed"
        assert final_m["domains"]["motion"]["health"] == "failed"
        assert final_m["components"]["upper_body"]["kind"] == "failed"
        assert final_m["components"]["upper_body"]["last_exit_code"] == 7
    finally:
        if sup.poll() is None:
            os.kill(sup.pid, signal.SIGKILL)
            sup.wait()


def test_restart_cameras_cooperative_rpc_preserves_motion_pid_and_daemon_cli(tmp_path: Path) -> None:
    project_root = tmp_path / "proj"
    log_dir = project_root / "runtime" / "session_20261218_110400"
    lock_file = tmp_path / "hardware.lock"

    graceful_cam_code = (
        "import signal, sys, time\n"
        "def _stop(*_):\n"
        "    time.sleep(0.15)\n"
        "    sys.exit(0)\n"
        "signal.signal(signal.SIGTERM, _stop)\n"
        "print('camera_ready_line', flush=True)\n"
        "time.sleep(60)\n"
    )
    specs = [
        ComponentSpec(
            component_id=ComponentId("upper_body"),
            domain=FailureDomain.MOTION,
            enabled=True,
            disabled_reason=None,
            log_relpath="drivers/upper_body.log",
            grace_stop_sec=1.0,
            restart_policy=NeverRestartPolicy(),
            command=SingleCommand(
                stage=StageCommand(
                    argv=(sys.executable, "-c", "import time; print('upper_ready_line', flush=True); time.sleep(60)")
                )
            ),
        ),
        ComponentSpec(
            component_id=ComponentId("camera_bridge_head"),
            domain=FailureDomain.CAMERAS,
            enabled=True,
            disabled_reason=None,
            log_relpath="camera_bridge_head.log",
            grace_stop_sec=2.0,
            restart_policy=BackoffRestartPolicy(),
            command=SingleCommand(stage=StageCommand(argv=(sys.executable, "-u", "-c", graceful_cam_code))),
        ),
    ]
    plan_file = _write_plan_file(tmp_path / "plan.json", specs)
    launcher = _start_supervisor_proc(project_root, log_dir, lock_file, plan_file, mode="daemon")
    out, _ = launcher.communicate(timeout=6.0)
    assert launcher.returncode == 0, out
    assert "后台守护模式" in out
    assert probe_lock_held(lock_file)

    try:
        st_before = send_control_request(project_root, StatusRequest())
        assert st_before.ok and st_before.manifest_dict is not None
        motion_pid_before = int(st_before.manifest_dict["components"]["upper_body"]["guard"]["pid"])
        cam_pid_before = int(st_before.manifest_dict["components"]["camera_bridge_head"]["guard"]["pid"])

        restart_resp = send_control_request(project_root, RestartDomainRequest(domain="cameras", timeout_sec=5.0))
        assert restart_resp.ok, restart_resp.error
        assert restart_resp.phase == SupervisorPhase.RUNNING
        assert restart_resp.manifest_dict is not None

        motion_after = restart_resp.manifest_dict["components"]["upper_body"]
        cam_after = restart_resp.manifest_dict["components"]["camera_bridge_head"]
        assert int(motion_after["guard"]["pid"]) == motion_pid_before
        assert motion_after["generation"] == 1
        assert motion_after["restarts"] == 0
        assert int(cam_after["guard"]["pid"]) != cam_pid_before
        assert cam_after["generation"] == 2
        assert cam_after["restarts"] == 0
        assert not _pid_alive(cam_pid_before)
        assert _pid_alive(int(cam_after["guard"]["pid"]))

        env = dict(os.environ, PYTHONPATH=str(REPO_ROOT))
        list_res = subprocess.run(
            [sys.executable, "-m", "hc_x1.supervisor", "logs", "--project-root", str(project_root), "--list"],
            env=env,
            capture_output=True,
            text=True,
            check=True,
        )
        assert "upper_body" in list_res.stdout
        assert "camera_bridge_head" in list_res.stdout

        log_res = subprocess.run(
            [sys.executable, "-m", "hc_x1.supervisor", "logs", "camera_bridge_head", "--project-root", str(project_root)],
            env=env,
            capture_output=True,
            text=True,
            check=True,
        )
        assert "manual_restart_cameras" in log_res.stdout
    finally:
        env = dict(os.environ, PYTHONPATH=str(REPO_ROOT))
        stop_res = subprocess.run(
            [sys.executable, "-m", "hc_x1.supervisor", "stop", "--project-root", str(project_root), "--json"],
            env=env,
            capture_output=True,
            text=True,
        )
        assert stop_res.returncode == 0, stop_res.stderr
        assert not probe_lock_held(lock_file)


def test_reconcile_previous_session_reaps_verified_orphan_and_spares_pid_reused_process(
    tmp_path: Path,
) -> None:
    project_root = tmp_path / "proj"
    stale_dir = project_root / "runtime" / "session_20261218_100000"
    stale_dir.mkdir(parents=True)
    os.symlink("session_20261218_100000", project_root / "runtime" / "current")

    orphan = subprocess.Popen(
        [sys.executable, "-c", "import time; time.sleep(60)"],
        start_new_session=True,
    )
    innocent = subprocess.Popen(
        [sys.executable, "-c", "import time; time.sleep(60)"],
        start_new_session=True,
    )
    try:
        orphan_id = read_proc_identity(orphan.pid)
        innocent_id = read_proc_identity(innocent.pid)
        assert orphan_id is not None and innocent_id is not None

        stale_PID_reuse_guard = ProcIdentity(
            boot_id=innocent_id.boot_id,
            pid=innocent_id.pid,
            pgid=innocent_id.pgid,
            starttime_ticks=max(1, innocent_id.starttime_ticks - 5000),
        )
        fake_sock = tmp_path / "stale.sock"
        fake_sock.write_text("", encoding="utf-8")

        stale_manifest = {
            "schema_version": 1,
            "session_id": "session_20261218_100000",
            "project_root": str(project_root),
            "log_dir": str(stale_dir),
            "lock_file": str(tmp_path / "hardware.lock"),
            "control_socket": str(fake_sock),
            "mode": "daemon",
            "phase": "running",
            "started_at": "2026-12-18T10:00:00+08:00",
            "updated_at": "2026-12-18T10:00:05+08:00",
            "ready_at": "2026-12-18T10:00:05+08:00",
            "stop_reason": None,
            "launch_flags": {},
            "supervisor": orphan_id.to_dict(),
            "ros_env": {},
            "cpu_topology": {},
            "hardware_config": "hardware_x1l.yaml",
            "python_smoother_config": None,
            "normalized_upper_args": [],
            "domains": {},
            "components": {
                "real_orphan": {
                    "domain": "cameras",
                    "enabled": True,
                    "kind": "running",
                    "log_relpath": "real_orphan.log",
                    "guard": orphan_id.to_dict(),
                },
                "reused_pid_bystander": {
                    "domain": "cameras",
                    "enabled": True,
                    "kind": "running",
                    "log_relpath": "bystander.log",
                    "guard": stale_PID_reuse_guard.to_dict(),
                },
            },
        }
        (stale_dir / "manifest.json").write_text(json.dumps(stale_manifest), encoding="utf-8")
        assert resolve_active_manifest_path(project_root) == (stale_dir / "manifest.json").resolve() or (
            resolve_active_manifest_path(project_root) == project_root / "runtime" / "current" / "manifest.json"
        )

        lock = acquire_or_adopt_hardware_lock(tmp_path / "hardware.lock")
        try:
            reaped = reconcile_previous_session(project_root, grace_sec=0.5)
        finally:
            lock.close()

        orphan.wait(timeout=2.0)
        assert reaped == ["real_orphan"]
        assert not _pid_alive(orphan.pid)
        assert _pid_alive(innocent.pid), "Process with mismatched starttime_ticks must never be signaled"
        assert not fake_sock.exists()

        reconciled = load_manifest_dict(stale_dir / "manifest.json")
        assert reconciled["phase"] == "stopped"
        assert reconciled["stop_reason"] == "reconciled_stale_session"
    finally:
        for proc in (orphan, innocent):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()


def test_camera_restart_budget_exhaustion_isolates_fault_and_manual_restart_resets_budget(
    tmp_path: Path,
) -> None:
    project_root = tmp_path / "proj"
    log_dir = project_root / "runtime" / "session_20261218_110500"
    lock_file = tmp_path / "hardware.lock"
    fix_flag = tmp_path / "camera_fixed"

    cam_code = (
        "import pathlib, sys, time\n"
        f"if not pathlib.Path({str(fix_flag)!r}).exists():\n"
        "    sys.exit(11)\n"
        "time.sleep(60)\n"
    )
    specs = [
        ComponentSpec(
            component_id=ComponentId("upper_body"),
            domain=FailureDomain.MOTION,
            enabled=True,
            disabled_reason=None,
            log_relpath="drivers/upper_body.log",
            grace_stop_sec=1.0,
            restart_policy=NeverRestartPolicy(),
            command=SingleCommand(stage=StageCommand(argv=(sys.executable, "-c", "import time; time.sleep(60)"))),
        ),
        ComponentSpec(
            component_id=ComponentId("camera_bridge_left_wrist"),
            domain=FailureDomain.CAMERAS,
            enabled=True,
            disabled_reason=None,
            log_relpath="camera_bridge_left_wrist.log",
            grace_stop_sec=0.5,
            restart_policy=BackoffRestartPolicy(
                initial_backoff_sec=0.08,
                max_backoff_sec=0.2,
                multiplier=1.5,
                max_restarts_in_window=2,
                window_sec=30.0,
            ),
            command=SingleCommand(stage=StageCommand(argv=(sys.executable, "-u", "-c", cam_code))),
        ),
    ]
    plan_file = _write_plan_file(tmp_path / "plan.json", specs)
    sup = _start_supervisor_proc(project_root, log_dir, lock_file, plan_file)
    try:
        exhausted_m = _wait_until(
            lambda: (
                m
                if (log_dir / "manifest.json").is_file()
                and (m := load_manifest_dict(log_dir / "manifest.json"))["components"]["camera_bridge_left_wrist"]["kind"]
                == "failed"
                else None
            ),
            timeout=5.0,
            desc="camera restart budget exhausted",
        )
        motion_pid = int(exhausted_m["components"]["upper_body"]["guard"]["pid"])
        assert exhausted_m["phase"] == "degraded"
        assert exhausted_m["domains"]["motion"]["health"] == "running"
        assert exhausted_m["domains"]["cameras"]["health"] == "failed"
        assert "restart budget exhausted" in exhausted_m["components"]["camera_bridge_left_wrist"]["error"]

        fix_flag.write_text("ok", encoding="utf-8")
        resp = send_control_request(project_root, RestartDomainRequest(domain="cameras", timeout_sec=5.0))
        assert resp.ok, resp.error
        assert resp.manifest_dict is not None
        assert resp.manifest_dict["phase"] == "running"
        assert resp.manifest_dict["domains"]["cameras"]["health"] == "running"
        assert resp.manifest_dict["components"]["camera_bridge_left_wrist"]["restarts"] == 0
        assert int(resp.manifest_dict["components"]["upper_body"]["guard"]["pid"]) == motion_pid

        stop_resp = send_control_request(project_root, StopSupervisorRequest(timeout_sec=5.0))
        assert stop_resp.ok
        assert sup.wait(timeout=5.0) == 0
    finally:
        if sup.poll() is None:
            os.kill(sup.pid, signal.SIGKILL)
            sup.wait()



def test_build_hc_x1_specs_honors_passed_env_home(tmp_path: Path) -> None:
    from hc_x1.supervisor import CpuTopologySnapshot, RosEnvSnapshot, build_hc_x1_specs

    fake_home = tmp_path / "isolated_home"
    cam_ws_setup = fake_home / "Projects" / "ROS2_WS" / "install" / "setup.bash"
    cam_ws_setup.parent.mkdir(parents=True)
    cam_ws_setup.write_text("", encoding="utf-8")

    specs = build_hc_x1_specs(
        project_root=tmp_path / "proj",
        hardware_config=tmp_path / "hardware_x1l.yaml",
        python_smoother_config=None,
        smoother_script=tmp_path / "joint_command_smoother.py",
        relay_script=tmp_path / "camera_domain_relay.py",
        upper_body_script=tmp_path / "run_hc_tj.sh",
        normalized_upper_args=("arms:=true",),
        enable_chassis=False,
        chassis_control=False,
        enable_hands=False,
        hands_control=False,
        enable_camera=True,
        enable_head_camera=True,
        enable_wrist_cameras=False,
        enable_gpio_estop=False,
        ros_env=RosEnvSnapshot(0, "rmw_fastrtps_cpp", 21, "rmw_cyclonedds_cpp", None, None),
        cpu_topology=CpuTopologySnapshot(True, "test", "4", "5-6", "8-11", -15, -3),
        env={"HOME": str(fake_home)},
    )
    relay_cmd = specs[ComponentId("camera_domain_relay")].command
    assert isinstance(relay_cmd, PipedCommandPair)
    assert str(cam_ws_setup) in relay_cmd.reader.argv
    assert str(cam_ws_setup) in relay_cmd.writer.argv

def _prepare_ctl_stub_workspace(root: Path) -> dict[str, str]:
    for rel in (
        "bin",
        "home",
        "hc_x1",
        "scripts",
        "src/hc_tj",
        "src/omnihand_o10_rs485_bridge",
        "src/hc_tj/hc_tj_camera_bridge/config",
        "install/hc_tj_marvin_bridge_cpp/share/hc_tj_marvin_bridge_cpp/config",
        "install/hc_tj_camera_bridge/share/hc_tj_camera_bridge/config",
        "install/hc_tj_camera_bridge/lib/hc_tj_camera_bridge",
    ):
        (root / rel).mkdir(parents=True, exist_ok=True)

    start_text = (REPO_ROOT / "start.sh").read_text(encoding="utf-8")
    start_text = start_text.replace("source /opt/ros/humble/setup.bash", ": # stub ros environment")
    (root / "start.sh").write_text(start_text, encoding="utf-8")
    (root / "start.sh").chmod(0o755)

    shutil.copyfile(REPO_ROOT / "hc_x1_ctl.sh", root / "hc_x1_ctl.sh")
    (root / "hc_x1_ctl.sh").chmod(0o755)
    (root / "install/setup.bash").write_text("", encoding="utf-8")

    for helper in (
        "scripts/x1l_ros_env.sh",
        "hc_x1/__init__.py",
        "hc_x1/launch_config.py",
        "hc_x1/yaml_loader.py",
        "hc_x1/process_group_guard.py",
        "hc_x1/supervisor_model.py",
        "hc_x1/supervisor_cli.py",
        "hc_x1/supervisor.py",
    ):
        shutil.copyfile(REPO_ROOT / helper, root / helper)

    shutil.copytree(REPO_ROOT / "config", root / "config")
    for cfg in ("hardware.yaml", "hardware_x1l.yaml", "common_hardware.yaml"):
        shutil.copyfile(
            REPO_ROOT / "src/hc_tj/config" / cfg,
            root / "install/hc_tj_marvin_bridge_cpp/share/hc_tj_marvin_bridge_cpp/config" / cfg,
        )
    (root / "src/hc_tj/hc_tj_camera_bridge/config/cyclonedds_domain21.xml").write_text(
        "<CycloneDDS/>\n", encoding="utf-8"
    )
    (root / "install/hc_tj_camera_bridge/share/hc_tj_camera_bridge/config/common_cameras.yaml").write_text(
        "{}\n", encoding="utf-8"
    )
    (root / "install/hc_tj_camera_bridge/share/hc_tj_camera_bridge/config/cameras.yaml").write_text(
        "{}\n", encoding="utf-8"
    )
    (root / "install/hc_tj_camera_bridge/share/hc_tj_camera_bridge/config/cameras_x1l.yaml").write_text(
        "{}\n", encoding="utf-8"
    )

    pgrep = root / "bin/pgrep"
    pgrep.write_text("#!/bin/sh\nexit 1\n", encoding="utf-8")
    pgrep.chmod(0o755)

    scripts = {
        "src/hc_tj/run_hc_tj.sh": (
            "#!/usr/bin/env bash\n"
            'echo "[upper_body] args=$*"\n'
            "exec /usr/bin/python3 -c 'import time; time.sleep(60)'\n"
        ),
        "src/hc_tj/run_chassis_bridge.sh": (
            "#!/usr/bin/env bash\n"
            'echo "[chassis] args=$*"\n'
            "exec /usr/bin/python3 -c 'import time; time.sleep(60)'\n"
        ),
        "src/omnihand_o10_rs485_bridge/run_omnihand_rs485.sh": (
            "#!/usr/bin/env bash\n"
            'if [[ "$*" == *"--prepare-only"* ]]; then exit 0; fi\n'
            'echo "[hands] args=$*"\n'
            "exec /usr/bin/python3 -c 'import time; time.sleep(60)'\n"
        ),
        "install/hc_tj_camera_bridge/lib/hc_tj_camera_bridge/image_jpeg_compressor": (
            "#!/usr/bin/env bash\n"
            'echo "[jpeg] domain=${ROS_DOMAIN_ID} rmw=${RMW_IMPLEMENTATION} args=$*"\n'
            "exec /usr/bin/python3 -c 'import time; time.sleep(60)'\n"
        ),
        "install/hc_tj_camera_bridge/lib/hc_tj_camera_bridge/depth_png_compressor": (
            "#!/usr/bin/env bash\n"
            'echo "[depth] domain=${ROS_DOMAIN_ID} rmw=${RMW_IMPLEMENTATION} args=$*"\n'
            "exec /usr/bin/python3 -c 'import time; time.sleep(60)'\n"
        ),
        "install/hc_tj_camera_bridge/lib/hc_tj_camera_bridge/camera_calibration_json_bridge": (
            "#!/usr/bin/env bash\n"
            'echo "[calib] domain=${ROS_DOMAIN_ID} pub_mode=${RMW_FASTRTPS_PUBLICATION_MODE:-unset}"\n'
            "exec /usr/bin/python3 -c 'import time; time.sleep(60)'\n"
        ),
    }
    for rel, body in scripts.items():
        target = root / rel
        target.write_text(body, encoding="utf-8")
        target.chmod(0o755)

    (root / "hc_x1/joint_command_smoother.py").write_text("import time\ntime.sleep(60)\n", encoding="utf-8")
    (root / "hc_x1/camera_domain_relay.py").write_text(
        "import argparse, os, sys, time\n"
        "p = argparse.ArgumentParser()\n"
        "p.add_argument('--mode', choices=('read', 'write'), required=True)\n"
        "a = p.parse_args()\n"
        "if a.mode == 'read':\n"
        "    out = os.fdopen(os.dup(1), 'wb', buffering=0)\n"
        "    os.dup2(2, 1)\n"
        "    print(f'[relay-reader] domain={os.environ.get(\"ROS_DOMAIN_ID\")}', file=sys.stderr, flush=True)\n"
        "    out.write(b'cdr_frame_ok\\n')\n"
        "    time.sleep(60)\n"
        "else:\n"
        "    line = sys.stdin.buffer.readline().decode('utf-8', errors='replace').strip()\n"
        "    print(f'[relay-writer] domain={os.environ.get(\"ROS_DOMAIN_ID\")} payload={line}', file=sys.stderr, flush=True)\n"
        "    sys.stdin.buffer.read()\n",
        encoding="utf-8",
    )
    (root / "hc_x1/startup_check.py").write_text(
        "import argparse, os, sys\n"
        "p = argparse.ArgumentParser()\n"
        "p.add_argument('--pid', type=int, action='append', default=[])\n"
        "a, _ = p.parse_known_args()\n"
        "for pid in a.pid:\n"
        "    os.kill(pid, 0)\n"
        "print('[HC_X1] 初始化与标准关节接口启动检查通过。', flush=True)\n"
        "sys.exit(0)\n",
        encoding="utf-8",
    )

    env = dict(
        os.environ,
        HOME=str(root / "home"),
        PATH=f"{root / 'bin'}:{os.environ['PATH']}",
        HC_X1_LOCK_FILE=str(root / "hardware.lock"),
        HC_X1_STARTUP_TIMEOUT_SEC="5",
    )
    for k in (
        "HC_X1_LOG_DIR",
        "HC_X1_SUPERVISOR_MODE",
        "ROS_DOMAIN_ID",
        "RMW_IMPLEMENTATION",
        "CYCLONEDDS_URI",
        "FASTRTPS_DEFAULT_PROFILES_FILE",
        "FASTDDS_DEFAULT_PROFILES_FILE",
        "HC_X1_ROS_DOMAIN_ID",
        "HC_X1_RMW_IMPLEMENTATION",
        "HC_X1_FORCE_PYTHON_SMOOTHER",
    ):
        env.pop(k, None)
    return env


def test_hc_x1_ctl_end_to_end_lifecycle_on_stub_workspace(tmp_path: Path) -> None:
    root = tmp_path / "ws"
    env = _prepare_ctl_stub_workspace(root)
    env["HC_X1_PROFILE"] = "x1l"
    ctl = str(root / "hc_x1_ctl.sh")
    lock_file = Path(env["HC_X1_LOCK_FILE"])
    launcher_pid: int | None = None

    try:
        start_res = subprocess.run(
            [ctl, "start", "--daemon", "--no-wrist-cameras", "arms_control:=false"],
            env=env,
            capture_output=True,
            text=True,
            timeout=10.0,
        )
        assert start_res.returncode == 0, start_res.stdout + start_res.stderr
        assert "启动检查通过" in start_res.stdout
        assert probe_lock_held(lock_file)
        assert (root / "runtime" / "current").is_symlink()

        status_res = subprocess.run(
            [ctl, "status", "--json"],
            env=env,
            capture_output=True,
            text=True,
            timeout=5.0,
        )
        assert status_res.returncode == 0, status_res.stderr
        status = json.loads(status_res.stdout)
        assert status["phase"] == "running"
        assert status["mode"] == "daemon"
        assert "--daemon" not in status["normalized_upper_args"]
        assert "arms_control:=false" in status["normalized_upper_args"]
        assert status["launch_flags"]["arms_control"] is False
        assert status["launch_flags"]["wrist_cameras"] is False
        assert status["domains"]["motion"]["health"] == "running"
        assert status["domains"]["cameras"]["health"] == "running"
        assert status["components"]["camera_bridge_left_wrist"]["kind"] == "disabled"
        assert len(status["components"]["camera_domain_relay"]["subprocesses"]) == 2
        assert status["launcher"] is not None
        launcher_pid = int(status["launcher"]["pid"])
        launcher_cmdline = Path(f"/proc/{launcher_pid}/cmdline").read_bytes().replace(b"\x00", b" ").decode().strip()
        assert launcher_cmdline == "bash ./start.sh --no-wrist-cameras arms_control:=false"
        sup_pid = int(status["supervisor"]["pid"])
        assert read_proc_identity(sup_pid) is not None

        upper_pid_before = int(status["components"]["upper_body"]["guard"]["pid"])
        head_cam_pid_before = int(status["components"]["camera_bridge_head"]["guard"]["pid"])

        help_while_locked = subprocess.run(
            [str(root / "start.sh"), "--help"],
            env=env,
            capture_output=True,
            text=True,
            timeout=5.0,
        )
        assert help_while_locked.returncode == 0
        assert "hc_x1_ctl.sh" in help_while_locked.stdout

        default_logs = subprocess.run(
            [ctl, "logs"],
            env=env,
            capture_output=True,
            text=True,
            timeout=5.0,
        )
        assert default_logs.returncode == 0, default_logs.stderr
        assert "后台守护模式" in default_logs.stdout

        list_res = subprocess.run(
            [ctl, "logs", "--list"],
            env=env,
            capture_output=True,
            text=True,
            timeout=5.0,
        )
        assert list_res.returncode == 0, list_res.stderr
        assert "upper_body" in list_res.stdout
        assert "camera_domain_relay" in list_res.stdout

        upper_log = subprocess.run(
            [ctl, "logs", "upper_body"],
            env=env,
            capture_output=True,
            text=True,
            timeout=5.0,
        )
        assert upper_log.returncode == 0, upper_log.stderr
        assert "arms_control:=false" in upper_log.stdout
        assert "--daemon" not in upper_log.stdout

        _wait_until(
            lambda: "payload=cdr_frame_ok"
            in subprocess.run(
                [ctl, "logs", "camera_domain_relay"],
                env=env,
                capture_output=True,
                text=True,
                timeout=5.0,
            ).stdout,
            timeout=3.0,
            desc="relay pipe frame delivery",
        )

        calib_log = subprocess.run(
            [ctl, "logs", "camera_calibration"],
            env=env,
            capture_output=True,
            text=True,
            timeout=5.0,
        )
        assert "pub_mode=SYNCHRONOUS" in calib_log.stdout

        restart_res = subprocess.run(
            [ctl, "restart-cameras", "--json"],
            env=env,
            capture_output=True,
            text=True,
            timeout=10.0,
        )
        assert restart_res.returncode == 0, restart_res.stderr
        restarted = json.loads(restart_res.stdout)["manifest"]
        assert int(restarted["components"]["upper_body"]["guard"]["pid"]) == upper_pid_before
        assert restarted["components"]["upper_body"]["generation"] == 1
        head_cam_pid_after = int(restarted["components"]["camera_bridge_head"]["guard"]["pid"])
        assert head_cam_pid_after != head_cam_pid_before
        assert restarted["components"]["camera_bridge_head"]["generation"] == 2
        assert not _pid_alive(head_cam_pid_before)
        assert _pid_alive(head_cam_pid_after)
    finally:
        stop1 = subprocess.run([ctl, "stop"], env=env, capture_output=True, text=True, timeout=10.0)
        assert stop1.returncode == 0, stop1.stdout + stop1.stderr
        assert not probe_lock_held(lock_file)

        stop2 = subprocess.run([ctl, "stop"], env=env, capture_output=True, text=True, timeout=5.0)
        assert stop2.returncode == 0, stop2.stdout + stop2.stderr

        after_stop_status = subprocess.run([ctl, "status"], env=env, capture_output=True, text=True, timeout=5.0)
        assert after_stop_status.returncode == 3
        if launcher_pid is not None:
            _wait_until(lambda: not _pid_alive(launcher_pid), timeout=3.0, desc="launcher bash ./start.sh exited")


def test_sigkill_of_start_sh_launcher_stops_supervisor_and_releases_lock(tmp_path: Path) -> None:
    root = tmp_path / "ws"
    env = _prepare_ctl_stub_workspace(root)
    env["HC_X1_PROFILE"] = "x1l"
    ctl = str(root / "hc_x1_ctl.sh")
    lock_file = Path(env["HC_X1_LOCK_FILE"])
    launcher_pid: int | None = None

    try:
        start_res = subprocess.run(
            [ctl, "start", "--no-camera", "--no-hands", "--no-chassis"],
            env=env,
            capture_output=True,
            text=True,
            timeout=10.0,
        )
        assert start_res.returncode == 0, start_res.stdout + start_res.stderr

        status = json.loads(
            subprocess.run([ctl, "status", "--json"], env=env, capture_output=True, text=True, check=True).stdout
        )
        launcher_pid = int(status["launcher"]["pid"])
        sup_pid = int(status["supervisor"]["pid"])
        guard_pid = int(status["components"]["upper_body"]["guard"]["pid"])
        cmdline = Path(f"/proc/{launcher_pid}/cmdline").read_bytes().replace(b"\x00", b" ").decode().strip()
        assert cmdline == "bash ./start.sh --no-camera --no-hands --no-chassis"

        os.kill(launcher_pid, signal.SIGKILL)
        _wait_until(
            lambda: not _pid_alive(sup_pid) and not _pid_alive(guard_pid) and not probe_lock_held(lock_file),
            timeout=4.0,
            desc="supervisor and hardware guard exited cleanly after SIGKILL of bash ./start.sh",
        )
    finally:
        subprocess.run([ctl, "stop"], env=env, capture_output=True, text=True, timeout=5.0)


def test_build_hc_x1_specs_x1_profile_uses_direct_domain13_cameras(tmp_path: Path) -> None:
    from hc_x1.supervisor import CpuTopologySnapshot, RosEnvSnapshot, build_hc_x1_specs

    proj = tmp_path / "proj"
    cam_cfg_dir = proj / "install/hc_tj_camera_bridge/share/hc_tj_camera_bridge/config"
    cam_cfg_dir.mkdir(parents=True)
    (cam_cfg_dir / "common_cameras.yaml").write_text("{}\n", encoding="utf-8")
    (cam_cfg_dir / "cameras.yaml").write_text("{}\n", encoding="utf-8")
    shm = tmp_path / "shm_profile.xml"
    shm.write_text("<profiles/>\n", encoding="utf-8")

    specs = build_hc_x1_specs(
        project_root=proj,
        hardware_config=tmp_path / "hardware.yaml",
        python_smoother_config=None,
        smoother_script=tmp_path / "joint_command_smoother.py",
        relay_script=tmp_path / "camera_domain_relay.py",
        upper_body_script=tmp_path / "run_hc_tj.sh",
        normalized_upper_args=("arms:=true",),
        enable_chassis=True,
        chassis_control=True,
        enable_hands=True,
        hands_control=True,
        enable_camera=True,
        enable_head_camera=True,
        enable_wrist_cameras=True,
        enable_gpio_estop=False,
        ros_env=RosEnvSnapshot(
            control_domain_id=13,
            control_rmw="rmw_fastrtps_cpp",
            camera_domain_id=13,
            camera_rmw="rmw_fastrtps_cpp",
            fastrtps_profiles_file=str(shm),
            cyclonedds_uri=None,
        ),
        cpu_topology=CpuTopologySnapshot(
            active=True,
            source="builtin",
            marvin_rt_cpu="4",
            support_cpus="5-6",
            media_cpus="8-11",
            marvin_nice=-15,
            camera_nice=-3,
        ),
        env={"HOME": str(tmp_path)},
        robot_profile="x1",
        enable_d405=True,
        d405_left=True,
        d405_right=False,
    )

    assert "camera_domain_relay" not in specs
    assert "camera_bridge_left_wrist" not in specs
    assert "camera_bridge_right_wrist" not in specs
    assert set(specs.keys()) == {
        "upper_body",
        "chassis",
        "hands",
        "joint_smoother",
        "camera_bridge_head",
        "camera_bridge_head_depth",
        "camera_bridge_overhead",
        "camera_calibration",
        "d405_camera",
        "gpio_estop",
    }
    head_spec = specs["camera_bridge_head"]
    assert head_spec.enabled is True
    assert str(cam_cfg_dir / "cameras.yaml") in head_spec.command.stage.argv
    assert ("ROS_DOMAIN_ID", "13") in head_spec.command.stage.env_set
    assert ("FASTRTPS_DEFAULT_PROFILES_FILE", str(shm)) in head_spec.command.stage.env_set
    assert specs["d405_camera"].enabled is True
    assert "right_enabled:=false" in specs["d405_camera"].command.stage.argv
    assert specs["camera_calibration"].enabled is True


def test_ctl_x1_profile_daemon_status_restart_cameras_and_stop(tmp_path: Path) -> None:
    root = tmp_path / "ws"
    env = _prepare_ctl_stub_workspace(root)
    env.pop("HC_X1_PROFILE", None)
    ctl = str(root / "hc_x1_ctl.sh")
    lock_file = Path(env["HC_X1_LOCK_FILE"])

    try:
        start_res = subprocess.run(
            [ctl, "start", "--no-hands", "--no-chassis", "left_arm_control:=false", "waist_control:=false"],
            env=env,
            capture_output=True,
            text=True,
            timeout=10.0,
        )
        assert start_res.returncode == 0, start_res.stdout + start_res.stderr

        status_res = subprocess.run([ctl, "status", "--json"], env=env, capture_output=True, text=True, timeout=5.0)
        assert status_res.returncode == 0, status_res.stderr
        status = json.loads(status_res.stdout)
        assert status["phase"] == "running"
        assert status["launch_flags"]["profile"] == "x1"
        assert status["ros_env"]["control_domain_id"] == 13
        assert status["ros_env"]["camera_domain_id"] == 13
        assert status["ros_env"]["camera_rmw"] == "rmw_fastrtps_cpp"
        assert status["domains"]["motion"]["health"] == "running"
        assert status["domains"]["cameras"]["health"] == "running"
        assert status["components"]["camera_bridge_head"]["kind"] == "running"
        assert status["components"]["camera_bridge_overhead"]["kind"] == "running"
        assert status["components"]["d405_camera"]["kind"] == "disabled"
        assert "camera_domain_relay" not in status["components"]

        cam_before = int(status["components"]["camera_bridge_head"]["guard"]["pid"])
        upper_before = int(status["components"]["upper_body"]["guard"]["pid"])

        rc_res = subprocess.run(
            [ctl, "restart-cameras", "--json"], env=env, capture_output=True, text=True, timeout=15.0
        )
        assert rc_res.returncode == 0, rc_res.stderr

        status_after = json.loads(
            subprocess.run([ctl, "status", "--json"], env=env, capture_output=True, text=True, check=True).stdout
        )
        assert int(status_after["components"]["upper_body"]["guard"]["pid"]) == upper_before
        assert int(status_after["components"]["camera_bridge_head"]["guard"]["pid"]) != cam_before
        assert status_after["components"]["camera_bridge_head"]["generation"] == 2
    finally:
        stop_res = subprocess.run([ctl, "stop"], env=env, capture_output=True, text=True, timeout=10.0)
        assert stop_res.returncode == 0, stop_res.stdout + stop_res.stderr
        assert not probe_lock_held(lock_file)


