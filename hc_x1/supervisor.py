#!/usr/bin/env python3
"""Single-threaded HC_X1 process supervisor event loop, daemon readiness handoff, and CLI dispatcher."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import errno
import glob
import json
import os
from pathlib import Path
import selectors
import signal
import socket
import subprocess
import sys
import time
from typing import Any

from hc_x1.process_group_guard import (
    ProcIdentity, SubprocessRecord, is_same_live_process, read_proc_identity, terminate_process_group,
)
from hc_x1.supervisor_cli import (
    build_hc_x1_specs, build_run_parser, cli_logs, cli_restart_cameras,
    cli_status, cli_stop, parse_bool, plan_from_run_args, send_control_request,
)
from hc_x1.supervisor_model import (
    DEFAULT_LOCK_FILE, BackoffRestartPolicy, BackoffState, ComponentId, ComponentLifecycle,
    ComponentSpec, ControlRequest, ControlResponse, CpuTopologySnapshot, DisabledState,
    DomainHealth, DomainSummary, FailedState, FailureDomain, HardwareLockHandle, LaunchPlan,
    LockBusyError, NeverRestartPolicy, PendingState, RestartDomainRequest, RestartPolicy,
    RosEnvSnapshot, RunningState, SessionId, SessionManifest, StatusRequest, StoppedState,
    StoppingState, StopSupervisorRequest, SupervisorPhase, acquire_or_adopt_hardware_lock,
    apply_component_exit, compute_domain_summary, compute_supervisor_phase, derive_effective_status,
    dump_manifest_atomic, load_manifest_dict, make_control_socket_path, manifest_to_dict,
    probe_lock_held, reconcile_previous_session, resolve_active_manifest_path,
    restart_policy_from_dict, update_current_symlink, wall_now,
)

__all__ = [
    "DEFAULT_LOCK_FILE", "BackoffRestartPolicy", "BackoffState", "ComponentId", "ComponentLifecycle",
    "ComponentSpec", "ControlRequest", "ControlResponse", "CpuTopologySnapshot", "DisabledState",
    "DomainHealth", "DomainSummary", "FailedState", "FailureDomain", "HardwareLockHandle", "LaunchPlan",
    "LockBusyError", "NeverRestartPolicy", "PendingState", "RestartDomainRequest", "RestartPolicy",
    "RosEnvSnapshot", "RunningState", "SessionId", "SessionManifest", "StatusRequest",
    "StopSupervisorRequest", "StoppedState", "StoppingState", "Supervisor", "SupervisorPhase",
    "acquire_or_adopt_hardware_lock", "apply_component_exit", "build_hc_x1_specs", "build_run_parser",
    "cli_logs", "cli_restart_cameras", "cli_status", "cli_stop", "compute_domain_summary",
    "compute_supervisor_phase", "derive_effective_status", "dump_manifest_atomic", "load_manifest_dict",
    "main", "make_control_socket_path", "manifest_to_dict", "parse_bool", "plan_from_run_args",
    "probe_lock_held", "reconcile_previous_session", "resolve_active_manifest_path",
    "restart_policy_from_dict", "send_control_request", "update_current_symlink", "wall_now",
]


def _clean_camera_clock_offsets() -> None:
    for path in glob.glob("/dev/shm/hc_cam_clock_*.offset"):
        try:
            os.unlink(path)
        except OSError:
            pass


@dataclass
class _PendingCameraRestart:
    conn: socket.socket | None
    deadline_mono: float


class Supervisor:
    """Single-threaded selectors event loop owning motion and cameras failure domains."""

    def __init__(self, plan: LaunchPlan, lock: HardwareLockHandle) -> None:
        self.plan = plan
        self.lock = lock
        self.started_at = wall_now()
        self.ready_at: str | None = None
        self.startup_passed = False
        self.stopping = False
        self.stopped = False
        self.fatal_failed = False
        self.stop_reason: str | None = None
        self.exit_code = 0
        self.launcher_identity: ProcIdentity | None = plan.launcher

        ident = read_proc_identity(os.getpid())
        if ident is None:
            raise RuntimeError("Unable to read supervisor /proc/self/stat identity")
        self.identity = ident

        self.lifecycles: dict[ComponentId, ComponentLifecycle] = {
            cid: (PendingState() if spec.enabled else DisabledState(reason=spec.disabled_reason or "flag_off"))
            for cid, spec in plan.specs.items()
        }
        self.guard_procs: dict[ComponentId, subprocess.Popen[bytes]] = {}
        self.heartbeat_write_fds: dict[ComponentId, int] = {}
        self.report_read_fds: dict[ComponentId, int] = {}
        self.report_buffers: dict[ComponentId, bytes] = {}
        self.last_exit_reports: dict[ComponentId, dict[str, Any]] = {}

        self.sel = selectors.DefaultSelector()
        self.startup_check_proc: subprocess.Popen[bytes] | None = None
        self.startup_check_r_fd: int | None = None
        self.startup_check_buf = b""

        self.server_sock: socket.socket | None = None
        self.client_buffers: dict[int, tuple[socket.socket, bytes]] = {}
        self.pending_stop_conns: list[socket.socket] = []
        self.pending_camera_restart: _PendingCameraRestart | None = None

        self._sup_log_fd: int | None = None
        self._ready_notify_fd: int | None = None

    def _tag(self) -> str:
        return os.environ.get("HC_X1_TAG") or (
            "HC_X1L" if self.plan.launch_flags.get("profile") == "x1l" else "HC_X1"
        )

    def _emit_line(self, text: str, *, error: bool = False) -> None:
        tag = self._tag()
        prefix = f"\033[1;31m[{tag} ERR]\033[0m " if error else f"\033[1;34m[{tag}]\033[0m "
        formatted = text if text.startswith(("[HC_X1", "\033[")) else f"{prefix}{text}"
        line = formatted if formatted.endswith("\n") else f"{formatted}\n"

        if self._sup_log_fd is not None:
            try:
                os.write(self._sup_log_fd, line.encode("utf-8", errors="replace"))
            except OSError:
                pass

        if self.plan.mode == "foreground":
            stream = sys.stderr if error else sys.stdout
            stream.write(line)
            stream.flush()
        elif self._ready_notify_fd is not None:
            msg = json.dumps(
                {"kind": "log", "stream": "stderr" if error else "stdout", "text": line},
                ensure_ascii=False,
            ) + "\n"
            try:
                os.write(self._ready_notify_fd, msg.encode("utf-8"))
            except OSError:
                pass

    def _notify_startup_verdict(self, *, ok: bool, exit_code: int) -> None:
        if self._ready_notify_fd is None:
            return
        msg = json.dumps({"kind": "verdict", "ok": ok, "exit_code": exit_code}) + "\n"
        try:
            os.write(self._ready_notify_fd, msg.encode("utf-8"))
        except OSError:
            pass
        try:
            os.close(self._ready_notify_fd)
        except OSError:
            pass
        self._ready_notify_fd = None

    def snapshot_manifest(self) -> SessionManifest:
        motion_entries = [
            (spec, self.lifecycles[cid]) for cid, spec in self.plan.specs.items() if spec.domain == FailureDomain.MOTION
        ]
        camera_entries = [
            (spec, self.lifecycles[cid]) for cid, spec in self.plan.specs.items() if spec.domain == FailureDomain.CAMERAS
        ]
        motion_summary = compute_domain_summary(
            motion_entries, startup_passed=self.startup_passed, stopping=self.stopping, stopped=self.stopped, domain=FailureDomain.MOTION
        )
        camera_summary = compute_domain_summary(
            camera_entries, startup_passed=self.startup_passed, stopping=self.stopping, stopped=self.stopped, domain=FailureDomain.CAMERAS
        )
        phase = compute_supervisor_phase(
            motion_summary, camera_summary, startup_passed=self.startup_passed, stopping=self.stopping, stopped=self.stopped, fatal_failed=self.fatal_failed
        )
        return SessionManifest(
            schema_version=1,
            session_id=self.plan.session_id,
            project_root=self.plan.project_root,
            log_dir=self.plan.log_dir,
            lock_file=self.plan.lock_file,
            control_socket=self.plan.control_socket,
            mode=self.plan.mode,
            phase=phase,
            started_at=self.started_at,
            updated_at=wall_now(),
            ready_at=self.ready_at,
            stop_reason=self.stop_reason,
            launch_flags=self.plan.launch_flags,
            supervisor=self.identity,
            ros_env=self.plan.ros_env,
            cpu_topology=self.plan.cpu_topology,
            hardware_config=self.plan.hardware_config,
            python_smoother_config=self.plan.python_smoother_config,
            normalized_upper_args=self.plan.normalized_upper_args,
            domains={FailureDomain.MOTION: motion_summary, FailureDomain.CAMERAS: camera_summary},
            components={cid: (spec, self.lifecycles[cid]) for cid, spec in self.plan.specs.items()},
            launcher=self.launcher_identity,
        )

    def persist_manifest(self) -> dict[str, Any]:
        return dump_manifest_atomic(self.snapshot_manifest())

    def _bind_control_socket(self) -> None:
        sock_path = self.plan.control_socket
        sock_dir = sock_path.parent
        sock_dir.mkdir(parents=True, mode=0o700, exist_ok=True)
        try:
            os.chmod(sock_dir, 0o700)
        except OSError:
            pass
        try:
            os.unlink(sock_path)
        except FileNotFoundError:
            pass

        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        os.set_inheritable(srv.fileno(), False)
        srv.setblocking(False)
        old_umask = os.umask(0o177)
        try:
            srv.bind(str(sock_path))
        finally:
            os.umask(old_umask)
        srv.listen(16)
        self.server_sock = srv
        self.sel.register(srv, selectors.EVENT_READ, ("accept", None))

    def spawn_component(
        self,
        cid: ComponentId,
        *,
        generation: int,
        restarts: int,
        history: tuple[float, ...],
        banner_reason: str | None = None,
    ) -> None:
        spec = self.plan.specs[cid]
        log_path = self.plan.log_dir / spec.log_relpath
        log_path.parent.mkdir(parents=True, exist_ok=True)
        if banner_reason:
            banner = f"\n=== [supervisor] {cid} gen={generation} restart=#{restarts} at {wall_now()} ({banner_reason}) ===\n"
            fd = os.open(log_path, os.O_WRONLY | os.O_CREAT | os.O_APPEND | os.O_CLOEXEC, 0o644)
            try:
                os.write(fd, banner.encode("utf-8"))
            finally:
                os.close(fd)
        elif not log_path.exists():
            log_path.write_bytes(b"")

        hb_r, hb_w = os.pipe()
        rep_r, rep_w = os.pipe()
        os.set_inheritable(hb_w, False)
        os.set_inheritable(rep_r, False)
        os.set_blocking(rep_r, False)

        guard_log_fd = os.open(log_path, os.O_WRONLY | os.O_CREAT | os.O_APPEND | os.O_CLOEXEC, 0o644)
        spec_json = json.dumps(spec.command.to_dict(), ensure_ascii=False)
        guard_argv = [
            sys.executable, "-u", "-m", "hc_x1.process_group_guard",
            "--parent-pid", str(self.identity.pid),
            "--parent-starttime", str(self.identity.starttime_ticks),
            "--parent-boot-id", str(self.identity.boot_id),
            "--log-path", str(log_path),
            "--grace", str(spec.grace_stop_sec),
            "--heartbeat-fd", str(hb_r),
            "--report-fd", str(rep_w),
            "--spec-json", spec_json,
        ]
        try:
            proc = subprocess.Popen(
                guard_argv,
                stdin=subprocess.DEVNULL,
                stdout=guard_log_fd,
                stderr=guard_log_fd,
                pass_fds=(hb_r, rep_w),
                close_fds=True,
                start_new_session=True,
            )
        except Exception:
            for fd_to_close in (hb_r, hb_w, rep_r, rep_w, guard_log_fd):
                os.close(fd_to_close)
            raise

        os.close(guard_log_fd)
        os.close(hb_r)
        os.close(rep_w)

        guard_ident = read_proc_identity(proc.pid) or ProcIdentity(
            self.identity.boot_id, proc.pid, proc.pid, self.identity.starttime_ticks
        )
        self.guard_procs[cid] = proc
        self.heartbeat_write_fds[cid] = hb_w
        self.report_read_fds[cid] = rep_r
        self.report_buffers[cid] = b""
        self.last_exit_reports.pop(cid, None)
        self.sel.register(rep_r, selectors.EVENT_READ, ("report", cid))

        self.lifecycles[cid] = RunningState(
            guard=guard_ident,
            subprocesses=(),
            started_at_mono=time.monotonic(),
            started_at_wall=wall_now(),
            generation=generation,
            restarts=restarts,
            restart_timestamps_mono=history,
        )

    def _spawn_startup_check(self) -> None:
        if self.plan.custom_startup_check_argv is not None:
            if len(self.plan.custom_startup_check_argv) == 0:
                self._mark_startup_passed()
                return
            check_argv = list(self.plan.custom_startup_check_argv)
        else:
            motion_pids = [
                str(st.guard.pid)
                for cid, st in self.lifecycles.items()
                if self.plan.specs[cid].domain == FailureDomain.MOTION and isinstance(st, RunningState)
            ]
            if not motion_pids:
                self._mark_startup_passed()
                return
            self._emit_line(f"等待 X1L 硬件初始化与标准关节接口就绪（最多 {self.plan.startup_timeout_sec:g} 秒）...")
            check_argv = [
                sys.executable, "-u", str(self.plan.project_root / "hc_x1" / "startup_check.py"),
                "--hardware-config", str(self.plan.hardware_config),
                "--log", str(self.plan.log_dir / "drivers" / "upper_body.log"),
                "--timeout", str(self.plan.startup_timeout_sec),
                *(arg for pid in motion_pids for arg in ("--pid", pid)),
                *(f"--launch-arg={a}" for a in self.plan.normalized_upper_args),
            ]

        chk_r, chk_w = os.pipe()
        os.set_inheritable(chk_r, False)
        os.set_blocking(chk_r, False)
        try:
            proc = subprocess.Popen(
                check_argv,
                stdin=subprocess.DEVNULL,
                stdout=chk_w,
                stderr=chk_w,
                close_fds=True,
                start_new_session=True,
            )
        except Exception:
            os.close(chk_r)
            os.close(chk_w)
            raise
        os.close(chk_w)
        self.startup_check_proc = proc
        self.startup_check_r_fd = chk_r
        self.startup_check_buf = b""
        self.sel.register(chk_r, selectors.EVENT_READ, ("startup_check", None))

    def _drain_startup_check_output(self) -> None:
        fd = self.startup_check_r_fd
        if fd is None:
            return
        while True:
            try:
                chunk = os.read(fd, 4096)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                chunk = b""
            if not chunk:
                break
            self.startup_check_buf += chunk
            while b"\n" in self.startup_check_buf:
                raw_line, self.startup_check_buf = self.startup_check_buf.split(b"\n", 1)
                line = raw_line.decode("utf-8", errors="replace")
                self._emit_line(line, error=("ERR]" in line or "[ERROR]" in line))

    def _close_startup_check_pipe(self) -> None:
        if self.startup_check_r_fd is None:
            return
        self._drain_startup_check_output()
        if self.startup_check_buf:
            leftover = self.startup_check_buf.decode("utf-8", errors="replace")
            self.startup_check_buf = b""
            self._emit_line(leftover, error=("ERR]" in leftover))
        try:
            self.sel.unregister(self.startup_check_r_fd)
        except (KeyError, ValueError):
            pass
        try:
            os.close(self.startup_check_r_fd)
        except OSError:
            pass
        self.startup_check_r_fd = None

    def _abort_startup_check_if_running(self) -> None:
        proc = self.startup_check_proc
        if proc is None:
            return
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait()
        self._close_startup_check_pipe()
        self.startup_check_proc = None

    def _mark_startup_passed(self) -> None:
        if self.startup_passed or self.stopping:
            return
        self.startup_passed = True
        self.ready_at = wall_now()
        self.persist_manifest()
        tag = self._tag()
        hw_label = "X1L" if tag == "HC_X1L" else "X1"
        if self.plan.mode == "foreground":
            self._emit_line(f"{tag} 已启动；标准接口为 /action/*、/observation/*、/control/*、/status/*。按 Ctrl+C 只停止 {hw_label} 硬件侧。")
        else:
            self._emit_line(
                f"{tag} 已启动（后台守护模式，session={self.plan.session_id}, pid={self.identity.pid}）；"
                "可使用 ./hc_x1_ctl.sh status 查看状态，./hc_x1_ctl.sh stop 停止。"
            )
            self._notify_startup_verdict(ok=True, exit_code=0)

    def _poll_startup_check(self) -> None:
        proc = self.startup_check_proc
        if proc is None:
            return
        self._drain_startup_check_output()
        rc = proc.poll()
        if rc is None:
            return
        self._close_startup_check_pipe()
        self.startup_check_proc = None
        if self.stopping:
            return
        if rc == 0:
            self._mark_startup_passed()
        else:
            self.fatal_failed = True
            self.exit_code = rc if rc > 0 else 1
            self._emit_line(f"{self._tag()} 启动失败；请先排除上方故障。正在清理本次启动的进程。", error=True)
            self.begin_stop("startup_check_failed")

    def _drain_report_pipe(self, cid: ComponentId) -> None:
        fd = self.report_read_fds.get(cid)
        if fd is None:
            return
        buf = self.report_buffers.get(cid, b"")
        while True:
            try:
                chunk = os.read(fd, 4096)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                chunk = b""
            if not chunk:
                break
            buf += chunk
            while b"\n" in buf:
                line_bytes, buf = buf.split(b"\n", 1)
                self._apply_report_event(cid, line_bytes)
        self.report_buffers[cid] = buf

    def _apply_report_event(self, cid: ComponentId, line_bytes: bytes) -> None:
        try:
            ev = json.loads(line_bytes.decode("utf-8", errors="replace"))
        except json.JSONDecodeError:
            return
        if not isinstance(ev, dict):
            return
        kind = ev.get("event")
        st = self.lifecycles.get(cid)
        if kind == "started" and isinstance(st, RunningState):
            try:
                guard = ProcIdentity.from_dict(ev["guard"]) if isinstance(ev.get("guard"), dict) else st.guard
                subs = tuple(
                    SubprocessRecord.from_dict(s) for s in ev.get("subprocesses", ()) if isinstance(s, dict)
                )
            except (KeyError, TypeError, ValueError):
                return
            self.lifecycles[cid] = RunningState(
                guard=guard,
                subprocesses=subs,
                started_at_mono=st.started_at_mono,
                started_at_wall=st.started_at_wall,
                generation=st.generation,
                restarts=st.restarts,
                restart_timestamps_mono=st.restart_timestamps_mono,
                last_failure_role=st.last_failure_role,
            )
            self.persist_manifest()
        elif kind == "exited":
            self.last_exit_reports[cid] = ev

    def _close_component_pipes(self, cid: ComponentId) -> None:
        self._drain_report_pipe(cid)
        rep_r = self.report_read_fds.pop(cid, None)
        if rep_r is not None:
            try:
                self.sel.unregister(rep_r)
            except (KeyError, ValueError):
                pass
            try:
                os.close(rep_r)
            except OSError:
                pass
        self.report_buffers.pop(cid, None)

        hb_w = self.heartbeat_write_fds.pop(cid, None)
        if hb_w is not None:
            try:
                os.close(hb_w)
            except OSError:
                pass

    def reap_children(self) -> None:
        self._poll_startup_check()
        changed = False
        now_mono = time.monotonic()
        now_wall = wall_now()

        for cid, proc in list(self.guard_procs.items()):
            rc = proc.poll()
            if rc is None:
                continue
            self._close_component_pipes(cid)
            self.guard_procs.pop(cid, None)
            report = self.last_exit_reports.pop(cid, {})
            exit_code = int(report.get("exit_code", rc if rc >= 0 else 128 - rc))
            failure_role = str(report["failure_role"]) if report.get("failure_role") is not None else None

            st = self.lifecycles[cid]
            spec = self.plan.specs[cid]
            if isinstance(st, (RunningState, StoppingState)):
                terminate_process_group(st.guard, grace_sec=0.2)
                next_st, trigger_fatal = apply_component_exit(
                    spec, st, exit_code,
                    failure_role=failure_role, now_mono=now_mono, now_wall=now_wall, supervisor_stopping=self.stopping,
                )
                self.lifecycles[cid] = next_st
                changed = True

                if trigger_fatal:
                    self.fatal_failed = True
                    self.exit_code = exit_code if exit_code > 0 else 1
                    log_file = self.plan.log_dir / spec.log_relpath
                    if not self.startup_passed:
                        self._abort_startup_check_if_running()
                        self._tail_fault_excerpt(log_file)
                        self._emit_line(f"{self._tag()} 启动失败；请先排除上方故障。正在清理本次启动的进程。", error=True)
                        self.begin_stop(f"motion_startup_exit:{cid}")
                    else:
                        self._emit_line(f"子进程 {cid} 异常退出 (code={exit_code})，请检查 {self.plan.log_dir}", error=True)
                        self.begin_stop(f"motion_runtime_exit:{cid}")
                elif isinstance(next_st, BackoffState):
                    self._emit_line(
                        f"相机故障域组件 {cid} 退出 (code={exit_code}, role={failure_role or 'main'})，"
                        f"将在 {next_st.retry_at_mono - now_mono:.1f}s 后自动重启 (不影响运动控制)。"
                    )
                elif isinstance(next_st, FailedState) and spec.domain == FailureDomain.CAMERAS:
                    self._emit_line(
                        f"相机故障域组件 {cid} 重启次数已达上限 ({next_st.error})；"
                        "运动控制继续运行，修复后可执行 ./hc_x1_ctl.sh restart-cameras。",
                        error=True,
                    )

        if self.pending_camera_restart is not None:
            self._advance_pending_camera_restart()
            changed = True

        if changed:
            self.persist_manifest()

    def _tail_fault_excerpt(self, log_file: Path) -> None:
        if not log_file.is_file():
            return
        try:
            lines = log_file.read_text(encoding="utf-8", errors="replace").splitlines()[-12:]
        except OSError:
            return
        for line in lines:
            self._emit_line(line, error=True)

    def _tick_timers(self) -> None:
        now_mono = time.monotonic()
        changed = False

        for cid, st in list(self.lifecycles.items()):
            if isinstance(st, StoppingState) and not st.escalated_sigkill and now_mono >= st.deadline_mono:
                terminate_process_group(st.guard, grace_sec=0.05)
                self.lifecycles[cid] = StoppingState(
                    guard=st.guard,
                    deadline_mono=st.deadline_mono,
                    escalated_sigkill=True,
                    generation=st.generation,
                    restarts=st.restarts,
                    restart_timestamps_mono=st.restart_timestamps_mono,
                    restart_after_stop=st.restart_after_stop,
                )
                changed = True
            elif (
                not self.stopping
                and self.pending_camera_restart is None
                and isinstance(st, BackoffState)
                and now_mono >= st.retry_at_mono
            ):
                self.spawn_component(
                    cid,
                    generation=st.generation + 1,
                    restarts=st.restarts,
                    history=st.restart_timestamps_mono,
                    banner_reason=f"auto_backoff_retry after exit_code={st.last_exit_code}",
                )
                changed = True

        if self.pending_camera_restart is not None:
            self._advance_pending_camera_restart()

        if changed:
            self.persist_manifest()

    def _start_camera_domain_restart(self, conn: socket.socket | None, timeout_sec: float) -> None:
        if self.stopping:
            if conn is not None:
                self._send_rpc_response(
                    conn, ControlResponse(ok=False, phase=SupervisorPhase.STOPPING, message="", error="supervisor is stopping")
                )
            return
        if self.pending_camera_restart is not None:
            if conn is not None:
                self._send_rpc_response(
                    conn,
                    ControlResponse(
                        ok=False, phase=self.snapshot_manifest().phase, message="", error="camera restart already in progress"
                    ),
                )
            return

        cam_cids = [cid for cid, spec in self.plan.specs.items() if spec.domain == FailureDomain.CAMERAS and spec.enabled]
        if not cam_cids:
            if conn is not None:
                self._send_rpc_response(
                    conn,
                    ControlResponse(
                        ok=False, phase=self.snapshot_manifest().phase, message="", error="cameras domain is disabled in this session"
                    ),
                )
            return

        now_mono = time.monotonic()
        for cid in cam_cids:
            st = self.lifecycles[cid]
            spec = self.plan.specs[cid]
            if isinstance(st, RunningState):
                deadline = now_mono + min(spec.grace_stop_sec + 1.0, max(0.5, timeout_sec))
                self.lifecycles[cid] = StoppingState(
                    guard=st.guard,
                    deadline_mono=deadline,
                    generation=st.generation,
                    restarts=st.restarts,
                    restart_timestamps_mono=(),
                    restart_after_stop=True,
                )
                try:
                    os.killpg(st.guard.pgid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
            elif isinstance(st, (BackoffState, FailedState)):
                self.lifecycles[cid] = StoppedState(stopped_at_wall=wall_now(), generation=st.generation, restarts=st.restarts)

        self.pending_camera_restart = _PendingCameraRestart(conn=conn, deadline_mono=now_mono + max(1.0, timeout_sec))
        self.persist_manifest()
        self._advance_pending_camera_restart()

    def _advance_pending_camera_restart(self) -> None:
        pending = self.pending_camera_restart
        if pending is None:
            return

        cam_cids = [cid for cid, spec in self.plan.specs.items() if spec.domain == FailureDomain.CAMERAS and spec.enabled]
        still_live = [
            cid for cid in cam_cids if cid in self.guard_procs or isinstance(self.lifecycles[cid], (RunningState, StoppingState))
        ]
        if still_live:
            if time.monotonic() >= pending.deadline_mono:
                for cid in still_live:
                    st = self.lifecycles[cid]
                    if isinstance(st, (RunningState, StoppingState)):
                        terminate_process_group(st.guard, grace_sec=0.05)
            return

        self.pending_camera_restart = None
        if self.stopping:
            if pending.conn is not None:
                self._send_rpc_response(
                    pending.conn,
                    ControlResponse(ok=False, phase=SupervisorPhase.STOPPING, message="", error="supervisor stopping"),
                )
            return

        if self.plan.clean_cam_shm_offsets:
            _clean_camera_clock_offsets()

        for cid in cam_cids:
            prev_gen = getattr(self.lifecycles[cid], "generation", 0)
            self.spawn_component(cid, generation=prev_gen + 1, restarts=0, history=(), banner_reason="manual_restart_cameras")

        manifest_dict = self.persist_manifest()
        self._emit_line(f"相机故障域已重启 ({len(cam_cids)} 个组件，运动控制未中断)。")
        if pending.conn is not None:
            self._send_rpc_response(
                pending.conn,
                ControlResponse(
                    ok=True,
                    phase=SupervisorPhase(str(manifest_dict["phase"])),
                    message=f"restarted {len(cam_cids)} camera components",
                    manifest_dict=manifest_dict,
                ),
            )

    def begin_stop(self, reason: str) -> None:
        if self.stopping:
            return
        self.stopping = True
        self.stop_reason = reason
        self._abort_startup_check_if_running()
        self._emit_line("正在停止 X1L 硬件驱动与标准接口节点...")

        now_mono = time.monotonic()
        # Signal cameras first, then motion, so downstream relays detach cleanly.
        ordered_cids = [
            *(cid for cid, s in self.plan.specs.items() if s.domain == FailureDomain.CAMERAS),
            *(cid for cid, s in self.plan.specs.items() if s.domain == FailureDomain.MOTION),
        ]
        for cid in ordered_cids:
            st = self.lifecycles[cid]
            spec = self.plan.specs[cid]
            if isinstance(st, RunningState):
                self.lifecycles[cid] = StoppingState(
                    guard=st.guard,
                    deadline_mono=now_mono + spec.grace_stop_sec + 1.0,
                    generation=st.generation,
                    restarts=st.restarts,
                )
                try:
                    os.killpg(st.guard.pgid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
            elif isinstance(st, BackoffState):
                self.lifecycles[cid] = StoppedState(
                    stopped_at_wall=wall_now(), generation=st.generation, restarts=st.restarts, last_exit_code=st.last_exit_code
                )
        self.persist_manifest()

    def _accept_control_clients(self) -> None:
        if self.server_sock is None:
            return
        while True:
            try:
                conn, _addr = self.server_sock.accept()
            except (BlockingIOError, OSError):
                break
            os.set_inheritable(conn.fileno(), False)
            conn.setblocking(False)
            self.client_buffers[conn.fileno()] = (conn, b"")
            self.sel.register(conn, selectors.EVENT_READ, ("client", conn.fileno()))

    def _read_control_client(self, fd: int) -> None:
        entry = self.client_buffers.get(fd)
        if entry is None:
            return
        conn, buf = entry
        try:
            chunk = conn.recv(8192)
        except BlockingIOError:
            return
        except OSError:
            chunk = b""

        if not chunk or len(buf) + len(chunk) > 65536:
            self._close_client_fd(fd)
            return

        buf += chunk
        if b"\n" not in buf:
            self.client_buffers[fd] = (conn, buf)
            return

        line_bytes, _rest = buf.split(b"\n", 1)
        try:
            self.sel.unregister(conn)
        except (KeyError, ValueError):
            pass
        self.client_buffers.pop(fd, None)
        self._dispatch_rpc_line(conn, line_bytes)

    def _close_client_fd(self, fd: int) -> None:
        entry = self.client_buffers.pop(fd, None)
        if entry is None:
            return
        conn, _ = entry
        try:
            self.sel.unregister(conn)
        except (KeyError, ValueError):
            pass
        try:
            conn.close()
        except OSError:
            pass

    def _send_rpc_response(self, conn: socket.socket, resp: ControlResponse) -> None:
        data = (json.dumps(resp.to_dict(), ensure_ascii=False) + "\n").encode("utf-8")
        try:
            conn.setblocking(True)
            conn.sendall(data)
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def _dispatch_rpc_line(self, conn: socket.socket, line_bytes: bytes) -> None:
        try:
            raw = json.loads(line_bytes.decode("utf-8", errors="replace"))
            op = raw.get("op") if isinstance(raw, dict) else None
        except json.JSONDecodeError:
            op = None
            raw = {}

        if op == "status":
            manifest_dict = self.persist_manifest()
            self._send_rpc_response(
                conn,
                ControlResponse(
                    ok=True, phase=SupervisorPhase(str(manifest_dict["phase"])), message="ok", manifest_dict=manifest_dict
                ),
            )
        elif op == "stop":
            self.pending_stop_conns.append(conn)
            self.begin_stop("rpc_stop")
        elif op == "restart_domain" and raw.get("domain", "cameras") == "cameras":
            self._start_camera_domain_restart(conn, float(raw.get("timeout_sec", 15.0)))
        else:
            self._send_rpc_response(
                conn,
                ControlResponse(
                    ok=False, phase=self.snapshot_manifest().phase, message="", error=f"unsupported control op: {op!r}"
                ),
            )

    def run(self, *, ready_notify_fd: int | None = None) -> int:
        self._ready_notify_fd = ready_notify_fd
        reconcile_previous_session(self.plan.project_root)

        (self.plan.log_dir / "drivers").mkdir(parents=True, exist_ok=True)
        self._sup_log_fd = os.open(
            self.plan.log_dir / "supervisor.log", os.O_WRONLY | os.O_CREAT | os.O_APPEND | os.O_CLOEXEC, 0o644
        )
        update_current_symlink(self.plan.project_root, self.plan.log_dir)
        self._bind_control_socket()
        self.lock.write_owner_metadata(
            self.identity, self.plan.session_id, self.plan.log_dir / "manifest.json", self.plan.control_socket
        )
        self.persist_manifest()

        wake_r, wake_w = os.pipe()
        os.set_blocking(wake_r, False)
        os.set_blocking(wake_w, False)
        os.set_inheritable(wake_r, False)
        os.set_inheritable(wake_w, False)

        pending_signals: list[int] = []

        def _on_signal(signum: int, _frame: Any) -> None:
            if signum in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
                pending_signals.append(signum)

        old_wakeup = signal.set_wakeup_fd(wake_w, warn_on_full_buffer=False)
        for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM, signal.SIGCHLD):
            signal.signal(sig, _on_signal)

        self.sel.register(wake_r, selectors.EVENT_READ, ("wake", None))

        try:
            if self.plan.clean_cam_shm_offsets and any(
                s.domain == FailureDomain.CAMERAS and s.enabled for s in self.plan.specs.values()
            ):
                _clean_camera_clock_offsets()

            if "upper_body" in self.plan.specs:
                (self.plan.log_dir / "drivers" / "upper_body.log").write_bytes(b"")

            for cid, spec in self.plan.specs.items():
                if spec.enabled:
                    self.spawn_component(cid, generation=1, restarts=0, history=())
            self.persist_manifest()
            self._spawn_startup_check()

            while True:
                if self.launcher_identity is not None and not self.stopping:
                    if os.getppid() != self.launcher_identity.pid or not is_same_live_process(self.launcher_identity):
                        self.begin_stop("launcher_lost")

                if pending_signals:
                    sig_num = pending_signals.pop(0)
                    pending_signals.clear()
                    self.begin_stop(f"signal_{signal.Signals(sig_num).name.lower()}")

                self.reap_children()
                self._tick_timers()

                if self.stopping and not self.guard_procs and self.startup_check_proc is None:
                    break

                for key, _mask in self.sel.select(timeout=0.1):
                    tag, meta = key.data
                    if tag == "wake":
                        while True:
                            try:
                                if not os.read(wake_r, 256):
                                    break
                            except OSError as exc:
                                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                                    break
                                raise
                    elif tag == "report":
                        self._drain_report_pipe(meta)
                    elif tag == "startup_check":
                        self._drain_startup_check_output()
                    elif tag == "accept":
                        self._accept_control_clients()
                    elif tag == "client":
                        self._read_control_client(int(meta))
        finally:
            self._abort_startup_check_if_running()
            for cid in list(self.guard_procs.keys()):
                st = self.lifecycles[cid]
                if isinstance(st, (RunningState, StoppingState)):
                    terminate_process_group(st.guard, grace_sec=1.0)
                self._close_component_pipes(cid)
            for proc in self.guard_procs.values():
                try:
                    proc.wait(timeout=0.5)
                except subprocess.TimeoutExpired:
                    pass
            self.guard_procs.clear()

            self.stopped = True
            final_manifest = self.persist_manifest()

            if not self.startup_passed and self._ready_notify_fd is not None:
                self._notify_startup_verdict(ok=False, exit_code=self.exit_code or 1)

            for conn in self.pending_stop_conns:
                self._send_rpc_response(
                    conn,
                    ControlResponse(
                        ok=True, phase=SupervisorPhase(str(final_manifest["phase"])), message="stopped", manifest_dict=final_manifest
                    ),
                )
            self.pending_stop_conns.clear()

            for fd in list(self.client_buffers.keys()):
                self._close_client_fd(fd)

            if self.server_sock is not None:
                try:
                    self.sel.unregister(self.server_sock)
                except (KeyError, ValueError):
                    pass
                try:
                    self.server_sock.close()
                except OSError:
                    pass
                self.server_sock = None
            try:
                os.unlink(self.plan.control_socket)
            except OSError:
                pass

            self.sel.close()
            signal.set_wakeup_fd(old_wakeup)
            os.close(wake_r)
            os.close(wake_w)
            if self._sup_log_fd is not None:
                os.close(self._sup_log_fd)
                self._sup_log_fd = None
            self.lock.close()

        return self.exit_code


def _spawn_daemon_and_wait_ready(
    raw_run_argv: list[str],
    args: argparse.Namespace,
    lock: HardwareLockHandle,
) -> int:
    ready_r, ready_w = os.pipe()
    args.log_dir.mkdir(parents=True, exist_ok=True)
    sup_log_fd = os.open(
        args.log_dir / "supervisor.log", os.O_WRONLY | os.O_CREAT | os.O_APPEND | os.O_CLOEXEC, 0o644
    )

    cleaned: list[str] = []
    skip_next = False
    for tok in raw_run_argv:
        if skip_next:
            skip_next = False
            continue
        if tok in ("--mode", "--lock-fd", "--ready-fd", "--launcher-pid", "--user-arg"):
            skip_next = True
            continue
        if tok.startswith(("--mode=", "--lock-fd=", "--ready-fd=", "--launcher-pid=", "--user-arg=")):
            continue
        cleaned.append(tok)

    project_root = args.project_root.resolve()
    start_script = project_root / "start.sh"
    if start_script.is_file():
        child_env = os.environ.copy()
        child_env["HC_X1_INTERNAL_DAEMON_WORKER"] = "1"
        child_env["HC_X1_INTERNAL_LOCK_FD"] = str(lock.fd)
        child_env["HC_X1_INTERNAL_READY_FD"] = str(ready_w)
        child_env["HC_X1_INTERNAL_SUP_ARGV_JSON"] = json.dumps(cleaned)
        existing_pp = child_env.get("PYTHONPATH", "")
        child_env["PYTHONPATH"] = f"{project_root}:{existing_pp}" if existing_pp else str(project_root)
        # Spawn `bash ./start.sh <user_args>` as the detached session leader so `ps -ef | grep ./start.sh` matches `run.sh`.
        worker = subprocess.Popen(
            ["bash", "./start.sh", *args.user_arg],
            cwd=str(project_root),
            env=child_env,
            stdin=subprocess.DEVNULL,
            stdout=sup_log_fd,
            stderr=sup_log_fd,
            pass_fds=(lock.fd, ready_w),
            close_fds=True,
            start_new_session=True,
        )
    else:
        worker_argv = [
            sys.executable, "-u", "-m", "hc_x1.supervisor", "run",
            "--mode", "_daemon_worker", "--lock-fd", str(lock.fd), "--ready-fd", str(ready_w),
            *cleaned,
        ]
        worker = subprocess.Popen(
            worker_argv,
            stdin=subprocess.DEVNULL,
            stdout=sup_log_fd,
            stderr=sup_log_fd,
            pass_fds=(lock.fd, ready_w),
            close_fds=True,
            start_new_session=True,
        )
    os.close(sup_log_fd)
    os.close(ready_w)
    # Close parent descriptor without LOCK_UN so the open file description stays locked exclusively by worker.
    lock._closed = True
    os.close(lock.fd)

    verdict_code: int | None = None
    try:
        with os.fdopen(ready_r, "r", encoding="utf-8", errors="replace") as stream:
            for line in stream:
                line = line.strip()
                if not line:
                    continue
                try:
                    msg = json.loads(line)
                except json.JSONDecodeError:
                    print(line, flush=True)
                    continue
                if msg.get("kind") == "log":
                    out = sys.stderr if msg.get("stream") == "stderr" else sys.stdout
                    out.write(str(msg.get("text", "")))
                    out.flush()
                elif msg.get("kind") == "verdict":
                    verdict_code = int(msg.get("exit_code", 0 if msg.get("ok") else 1))
                    break
    except KeyboardInterrupt:
        try:
            os.kill(worker.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        worker.wait(timeout=10.0)
        return 130

    if verdict_code is not None:
        if verdict_code != 0:
            worker.wait(timeout=10.0)
        return verdict_code

    rc = worker.wait(timeout=10.0)
    return rc if rc != 0 else 1


def _cmd_run(raw_argv: list[str]) -> int:
    parser = build_run_parser()
    args = parser.parse_args(raw_argv)
    try:
        lock = acquire_or_adopt_hardware_lock(args.lock_file, inherited_fd=args.lock_fd)
    except LockBusyError:
        tag = os.environ.get("HC_X1_TAG", "HC_X1")
        print(f"[{tag} ERR] 已有一个 HC_X1 硬件启动器在运行。", file=sys.stderr)
        return 2

    if args.mode == "daemon":
        return _spawn_daemon_and_wait_ready(raw_argv, args, lock)

    if args.ready_fd is not None:
        os.set_inheritable(args.ready_fd, False)

    plan = plan_from_run_args(args, dict(os.environ))
    sup = Supervisor(plan, lock)
    return sup.run(ready_notify_fd=args.ready_fd)


def main(argv: list[str] | None = None) -> int:
    args_list = list(sys.argv[1:] if argv is None else argv)
    if not args_list or args_list[0] in ("-h", "--help"):
        print("Usage: python3 -m hc_x1.supervisor <run|status|stop|logs|restart-cameras> [options]")
        return 0

    sub, rest = args_list[0], args_list[1:]
    if sub == "run":
        return _cmd_run(rest)

    if sub == "_worker_from_env":
        p = argparse.ArgumentParser(prog="hc_x1.supervisor _worker_from_env")
        p.add_argument("--launcher-pid", type=int, required=True)
        p.add_argument("--lock-fd", type=int, required=True)
        p.add_argument("--ready-fd", type=int, required=True)
        ns = p.parse_args(rest)
        cleaned_raw = os.environ.pop("HC_X1_INTERNAL_SUP_ARGV_JSON", "[]")
        cleaned = [str(item) for item in json.loads(cleaned_raw)]
        return _cmd_run([
            "--mode", "_daemon_worker",
            "--launcher-pid", str(ns.launcher_pid),
            "--lock-fd", str(ns.lock_fd),
            "--ready-fd", str(ns.ready_fd),
            *cleaned,
        ])

    if sub == "reconcile":
        p = argparse.ArgumentParser(prog="hc_x1.supervisor reconcile")
        p.add_argument("--project-root", type=Path, default=Path.cwd())
        reconcile_previous_session(p.parse_args(rest).project_root.resolve())
        return 0

    if sub == "status":
        p = argparse.ArgumentParser(prog="hc_x1.supervisor status")
        p.add_argument("--project-root", type=Path, default=Path.cwd())
        p.add_argument("--json", action="store_true")
        ns = p.parse_args(rest)
        return cli_status(ns.project_root.resolve(), as_json=ns.json)

    if sub == "stop":
        p = argparse.ArgumentParser(prog="hc_x1.supervisor stop")
        p.add_argument("--project-root", type=Path, default=Path.cwd())
        p.add_argument("--timeout", type=float, default=10.0)
        p.add_argument("--json", action="store_true")
        ns = p.parse_args(rest)
        return cli_stop(ns.project_root.resolve(), timeout_sec=ns.timeout, as_json=ns.json)

    if sub == "restart-cameras":
        p = argparse.ArgumentParser(prog="hc_x1.supervisor restart-cameras")
        p.add_argument("--project-root", type=Path, default=Path.cwd())
        p.add_argument("--timeout", type=float, default=15.0)
        p.add_argument("--json", action="store_true")
        ns = p.parse_args(rest)
        return cli_restart_cameras(ns.project_root.resolve(), timeout_sec=ns.timeout, as_json=ns.json)

    if sub == "logs":
        p = argparse.ArgumentParser(prog="hc_x1.supervisor logs")
        p.add_argument("target", nargs="?", default=None)
        p.add_argument("--project-root", type=Path, default=Path.cwd())
        p.add_argument("-f", "--follow", action="store_true")
        p.add_argument("-n", "--lines", type=int, default=50)
        p.add_argument("--list", action="store_true")
        p.add_argument("--session", type=str, default=None)
        ns = p.parse_args(rest)
        return cli_logs(
            ns.project_root.resolve(), ns.target,
            follow=ns.follow, lines=ns.lines, list_only=ns.list, session_id=ns.session,
        )

    tag = os.environ.get("HC_X1_TAG", "HC_X1")
    print(f"[{tag} ERR] Unknown subcommand: {sub}", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
