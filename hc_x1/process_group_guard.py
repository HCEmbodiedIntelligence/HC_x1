#!/usr/bin/env python3
"""Own one isolated component process group and reap all verified members on parent loss or stop."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import errno
import json
import os
from pathlib import Path
import selectors
import signal
import subprocess
import time
from typing import Any, Literal, NewType, Sequence

BootId = NewType("BootId", str)
SubprocessRole = Literal["main", "reader", "writer", "member"]

_CACHED_BOOT_ID: BootId | None = None


@dataclass(frozen=True)
class ProcIdentity:
    """Unforgeable Linux process identity across PID wraparound and reboots."""

    boot_id: BootId
    pid: int
    pgid: int
    starttime_ticks: int

    def to_dict(self) -> dict[str, Any]:
        return {
            "boot_id": str(self.boot_id),
            "pid": self.pid,
            "pgid": self.pgid,
            "starttime_ticks": self.starttime_ticks,
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> ProcIdentity:
        return cls(
            boot_id=BootId(str(raw["boot_id"])),
            pid=int(raw["pid"]),
            pgid=int(raw["pgid"]),
            starttime_ticks=int(raw["starttime_ticks"]),
        )


@dataclass(frozen=True)
class SubprocessRecord:
    role: SubprocessRole
    pid: int
    starttime_ticks: int
    comm: str

    def to_dict(self) -> dict[str, Any]:
        return {
            "role": self.role,
            "pid": self.pid,
            "starttime_ticks": self.starttime_ticks,
            "comm": self.comm,
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> SubprocessRecord:
        role = str(raw["role"])
        if role not in ("main", "reader", "writer", "member"):
            role = "member"
        return cls(
            role=role,  # type: ignore[arg-type]
            pid=int(raw["pid"]),
            starttime_ticks=int(raw["starttime_ticks"]),
            comm=str(raw["comm"]),
        )


@dataclass(frozen=True)
class StageCommand:
    argv: tuple[str, ...]
    env_set: tuple[tuple[str, str], ...] = ()
    env_unset: tuple[str, ...] = ()

    def to_dict(self) -> dict[str, Any]:
        return {
            "argv": list(self.argv),
            "env_set": [list(pair) for pair in self.env_set],
            "env_unset": list(self.env_unset),
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> StageCommand:
        argv = tuple(str(x) for x in raw["argv"])
        if not argv:
            raise ValueError("StageCommand.argv must not be empty")
        env_set = tuple((str(k), str(v)) for k, v in raw.get("env_set", ()))
        env_unset = tuple(str(k) for k in raw.get("env_unset", ()))
        return cls(argv=argv, env_set=env_set, env_unset=env_unset)


@dataclass(frozen=True)
class SingleCommand:
    stage: StageCommand
    cpu_affinity: str | None = None
    nice: int | None = None
    kind: Literal["single"] = "single"

    def to_dict(self) -> dict[str, Any]:
        return {
            "kind": "single",
            "stage": self.stage.to_dict(),
            "cpu_affinity": self.cpu_affinity,
            "nice": self.nice,
        }


@dataclass(frozen=True)
class PipedCommandPair:
    reader: StageCommand
    writer: StageCommand
    cpu_affinity: str | None = None
    nice: int | None = None
    kind: Literal["piped_pair"] = "piped_pair"

    def to_dict(self) -> dict[str, Any]:
        return {
            "kind": "piped_pair",
            "reader": self.reader.to_dict(),
            "writer": self.writer.to_dict(),
            "cpu_affinity": self.cpu_affinity,
            "nice": self.nice,
        }


ComponentCommand = SingleCommand | PipedCommandPair


def command_from_dict(raw: dict[str, Any]) -> ComponentCommand:
    kind = raw.get("kind")
    cpu_affinity = str(raw["cpu_affinity"]) if raw.get("cpu_affinity") is not None else None
    nice = int(raw["nice"]) if raw.get("nice") is not None else None
    if kind == "single":
        return SingleCommand(
            stage=StageCommand.from_dict(raw["stage"]),
            cpu_affinity=cpu_affinity,
            nice=nice,
        )
    if kind == "piped_pair":
        return PipedCommandPair(
            reader=StageCommand.from_dict(raw["reader"]),
            writer=StageCommand.from_dict(raw["writer"]),
            cpu_affinity=cpu_affinity,
            nice=nice,
        )
    raise ValueError(f"Unsupported command kind: {kind!r}")


def read_boot_id() -> BootId:
    global _CACHED_BOOT_ID
    if _CACHED_BOOT_ID is None:
        _CACHED_BOOT_ID = BootId(Path("/proc/sys/kernel/random/boot_id").read_text(encoding="utf-8").strip())
    return _CACHED_BOOT_ID


def _read_proc_stat(pid: int) -> tuple[str, str, int, int, int] | None:
    """Return (comm, state, ppid, pgrp, starttime_ticks) or None if process does not exist."""
    try:
        raw = Path(f"/proc/{pid}/stat").read_text(encoding="utf-8", errors="replace")
        open_paren = raw.index("(")
        close_paren = raw.rindex(")")
        comm = raw[open_paren + 1 : close_paren]
        # Field 3 (state) is index 0 after ')'; field 22 (starttime) is index 19.
        fields = raw[close_paren + 1 :].split()
        return comm, fields[0], int(fields[1]), int(fields[2]), int(fields[19])
    except (OSError, ValueError, IndexError):
        return None


def read_proc_identity(pid: int, *, expected_boot_id: BootId | None = None) -> ProcIdentity | None:
    boot_id = read_boot_id()
    if expected_boot_id is not None and expected_boot_id != boot_id:
        return None
    parsed = _read_proc_stat(pid)
    if parsed is None:
        return None
    _comm, state, _ppid, pgrp, starttime_ticks = parsed
    if state == "Z":
        return None
    return ProcIdentity(
        boot_id=boot_id,
        pid=pid,
        pgid=pgrp,
        starttime_ticks=starttime_ticks,
    )


def is_same_live_process(target: ProcIdentity) -> bool:
    if target.boot_id != read_boot_id():
        return False
    live = read_proc_identity(target.pid)
    return live is not None and live.starttime_ticks == target.starttime_ticks


def group_members_verified(
    group_leader: ProcIdentity,
    *,
    exclude_pids: set[int] | None = None,
) -> tuple[SubprocessRecord, ...]:
    """Return non-zombie processes in group_leader.pgid spawned at or after group_leader.starttime_ticks."""
    if group_leader.boot_id != read_boot_id():
        return ()
    excluded = {group_leader.pid}
    if exclude_pids:
        excluded |= exclude_pids
    records: list[SubprocessRecord] = []
    try:
        entries = list(Path("/proc").iterdir())
    except OSError:
        return ()
    for entry in entries:
        name = entry.name
        if not name.isdigit():
            continue
        pid = int(name)
        if pid in excluded:
            continue
        parsed = _read_proc_stat(pid)
        if parsed is None:
            continue
        comm, state, _ppid, pgrp, starttime_ticks = parsed
        if state != "Z" and pgrp == group_leader.pgid and starttime_ticks >= group_leader.starttime_ticks:
            records.append(
                SubprocessRecord(
                    role="member",
                    pid=pid,
                    starttime_ticks=starttime_ticks,
                    comm=comm,
                )
            )
    records.sort(key=lambda r: (r.starttime_ticks, r.pid))
    return tuple(records)


def parse_cpuset(spec: str) -> set[int]:
    cpus: set[int] = set()
    for part in spec.split(","):
        token = part.strip()
        if not token:
            continue
        if "-" in token:
            low_s, high_s = token.split("-", 1)
            low, high = int(low_s), int(high_s)
            if low < 0 or high < low:
                raise ValueError(f"Invalid CPU range: {spec!r}")
            cpus.update(range(low, high + 1))
        else:
            cpu = int(token)
            if cpu < 0:
                raise ValueError(f"Invalid CPU index: {spec!r}")
            cpus.add(cpu)
    if not cpus:
        raise ValueError(f"Empty CPU set: {spec!r}")
    return cpus


def apply_process_tuning(cpu_affinity: str | None, nice: int | None) -> None:
    """Apply inherited CPU affinity and scheduling priority to this guard before spawning children."""
    if cpu_affinity and cpu_affinity.lower() not in ("off", "none"):
        try:
            os.sched_setaffinity(0, parse_cpuset(cpu_affinity))
        except (OSError, ValueError):
            pass
    if nice is not None:
        try:
            os.setpriority(os.PRIO_PROCESS, 0, nice)
        except OSError:
            pass


def build_stage_env(stage: StageCommand, base_env: dict[str, str]) -> dict[str, str]:
    env = dict(base_env)
    for key in stage.env_unset:
        env.pop(key, None)
    for key, val in stage.env_set:
        env[key] = val
    return env


def _normalize_returncode(rc: int) -> int:
    return rc if rc >= 0 else 128 - rc


def _emit_report(report_fd: int | None, payload: dict[str, Any]) -> None:
    if report_fd is None:
        return
    line = (json.dumps(payload, ensure_ascii=False) + "\n").encode("utf-8")
    try:
        os.write(report_fd, line)
    except OSError:
        pass


def _make_subprocess_record(pid: int, role: SubprocessRole) -> SubprocessRecord:
    parsed = _read_proc_stat(pid)
    if parsed is None:
        return SubprocessRecord(role=role, pid=pid, starttime_ticks=0, comm="exited")
    comm, _state, _ppid, _pgrp, starttime_ticks = parsed
    return SubprocessRecord(role=role, pid=pid, starttime_ticks=starttime_ticks, comm=comm)


def terminate_own_group(
    self_identity: ProcIdentity,
    grace_sec: float,
    *,
    direct_children: Sequence[subprocess.Popen[Any]] = (),
) -> None:
    """Terminate all members of this guard's process group without SIGKILLing the guard itself."""
    try:
        os.killpg(self_identity.pgid, signal.SIGTERM)
    except ProcessLookupError:
        for proc in direct_children:
            try:
                proc.wait(timeout=0.1)
            except subprocess.TimeoutExpired:
                pass
        return

    deadline = time.monotonic() + max(0.05, grace_sec)
    while time.monotonic() < deadline:
        for proc in direct_children:
            proc.poll()
        if not group_members_verified(self_identity):
            break
        time.sleep(0.03)

    # Never call os.killpg(..., SIGKILL) here because this guard is the PGID leader;
    # killing individual verified survivors lets the guard reap children and send its final report.
    for _ in range(2):
        survivors = group_members_verified(self_identity)
        if not survivors:
            break
        for member in survivors:
            candidate = ProcIdentity(
                boot_id=self_identity.boot_id,
                pid=member.pid,
                pgid=self_identity.pgid,
                starttime_ticks=member.starttime_ticks,
            )
            if is_same_live_process(candidate):
                try:
                    os.kill(member.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        for proc in direct_children:
            proc.poll()
        time.sleep(0.03)

    for proc in direct_children:
        try:
            proc.wait(timeout=0.5)
        except subprocess.TimeoutExpired:
            pass


def terminate_process_group(target: ProcIdentity, *, grace_sec: float = 3.0) -> bool:
    """Terminate an external process group verified by (boot_id, pgid, starttime_ticks)."""
    if target.boot_id != read_boot_id():
        return False
    leader_alive = is_same_live_process(target)
    members = group_members_verified(target)
    if not leader_alive and not members:
        return False

    sent = False
    try:
        os.killpg(target.pgid, signal.SIGTERM)
        sent = True
    except (ProcessLookupError, PermissionError):
        for pid, ticks in [(target.pid, target.starttime_ticks), *((m.pid, m.starttime_ticks) for m in members)]:
            ident = ProcIdentity(target.boot_id, pid, target.pgid, ticks)
            if is_same_live_process(ident):
                try:
                    os.kill(pid, signal.SIGTERM)
                    sent = True
                except ProcessLookupError:
                    pass
    if not sent and not is_same_live_process(target) and not group_members_verified(target):
        return False

    deadline = time.monotonic() + max(0.05, grace_sec)
    while time.monotonic() < deadline:
        if not is_same_live_process(target) and not group_members_verified(target):
            return True
        time.sleep(0.04)

    for member in group_members_verified(target):
        ident = ProcIdentity(target.boot_id, member.pid, target.pgid, member.starttime_ticks)
        if is_same_live_process(ident):
            try:
                os.kill(member.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    if is_same_live_process(target):
        try:
            os.kill(target.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    return True


def _parent_still_owns_us(parent: ProcIdentity) -> bool:
    return os.getppid() == parent.pid and is_same_live_process(parent)


def _attribute_pipe_exit(
    r_rc: int | None,
    w_rc: int | None,
    *,
    clean_shutdown: bool,
) -> tuple[int, Literal["reader", "writer"] | None]:
    if clean_shutdown:
        rc = _normalize_returncode(w_rc if w_rc is not None else (r_rc if r_rc is not None else 0))
        return rc, None
    # If writer died first while reader was writing, reader receives SIGPIPE (-13).
    if r_rc == -signal.SIGPIPE and w_rc is not None:
        return _normalize_returncode(w_rc) or 1, "writer"
    if r_rc is not None and r_rc != 0 and (w_rc is None or w_rc == 0):
        return _normalize_returncode(r_rc), "reader"
    if w_rc is not None and w_rc != 0 and (r_rc is None or r_rc == 0):
        return _normalize_returncode(w_rc), "writer"
    if r_rc is not None and w_rc is None:
        return _normalize_returncode(r_rc) or 1, "reader"
    if w_rc is not None and r_rc is None:
        return _normalize_returncode(w_rc) or 1, "writer"
    if r_rc is not None and r_rc != 0:
        return _normalize_returncode(r_rc), "reader"
    return 1, "reader"


def _run_guard_loop(
    *,
    parent: ProcIdentity,
    cmd: ComponentCommand,
    log_path: Path,
    grace_sec: float,
    heartbeat_fd: int | None,
    report_fd: int | None,
) -> int:
    if os.getpgrp() != os.getpid():
        os.setsid()

    if heartbeat_fd is not None:
        os.set_inheritable(heartbeat_fd, False)
    if report_fd is not None:
        os.set_inheritable(report_fd, False)

    self_identity = read_proc_identity(os.getpid())
    if self_identity is None:
        return 1

    wake_r, wake_w = os.pipe()
    os.set_blocking(wake_r, False)
    os.set_blocking(wake_w, False)

    stopping = False
    parent_lost = False

    def _on_signal(signum: int, _frame: Any) -> None:
        nonlocal stopping
        if signum in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
            stopping = True

    old_wakeup = signal.set_wakeup_fd(wake_w, warn_on_full_buffer=False)
    for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM, signal.SIGCHLD):
        signal.signal(sig, _on_signal)

    if not _parent_still_owns_us(parent):
        signal.set_wakeup_fd(old_wakeup)
        os.close(wake_r)
        os.close(wake_w)
        return 1

    apply_process_tuning(cmd.cpu_affinity, cmd.nice)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_fd = os.open(log_path, os.O_WRONLY | os.O_CREAT | os.O_APPEND | os.O_CLOEXEC, 0o644)

    children: list[subprocess.Popen[bytes]] = []
    reader_proc: subprocess.Popen[bytes] | None = None
    writer_proc: subprocess.Popen[bytes] | None = None
    single_proc: subprocess.Popen[bytes] | None = None

    sel = selectors.DefaultSelector()
    sel.register(wake_r, selectors.EVENT_READ, "wake")
    if heartbeat_fd is not None:
        os.set_blocking(heartbeat_fd, False)
        sel.register(heartbeat_fd, selectors.EVENT_READ, "heartbeat")

    exit_code = 1
    failure_role: Literal["main", "reader", "writer"] | None = None

    try:
        base_env = dict(os.environ)
        if isinstance(cmd, SingleCommand):
            single_proc = subprocess.Popen(
                cmd.stage.argv,
                stdin=subprocess.DEVNULL,
                stdout=log_fd,
                stderr=log_fd,
                env=build_stage_env(cmd.stage, base_env),
                close_fds=True,
            )
            children.append(single_proc)
            _emit_report(
                report_fd,
                {
                    "event": "started",
                    "guard": self_identity.to_dict(),
                    "subprocesses": [_make_subprocess_record(single_proc.pid, "main").to_dict()],
                },
            )
        else:
            pipe_r, pipe_w = os.pipe()
            try:
                reader_proc = subprocess.Popen(
                    cmd.reader.argv,
                    stdin=subprocess.DEVNULL,
                    stdout=pipe_w,
                    stderr=log_fd,
                    env=build_stage_env(cmd.reader, base_env),
                    close_fds=True,
                )
                children.append(reader_proc)
            finally:
                # Close guard's copy of write end immediately so writer receives EOF on reader death.
                os.close(pipe_w)
            try:
                writer_proc = subprocess.Popen(
                    cmd.writer.argv,
                    stdin=pipe_r,
                    stdout=log_fd,
                    stderr=log_fd,
                    env=build_stage_env(cmd.writer, base_env),
                    close_fds=True,
                )
                children.append(writer_proc)
            finally:
                # Close guard's copy of read end immediately so reader receives EPIPE on writer death.
                os.close(pipe_r)
            _emit_report(
                report_fd,
                {
                    "event": "started",
                    "guard": self_identity.to_dict(),
                    "subprocesses": [
                        _make_subprocess_record(reader_proc.pid, "reader").to_dict(),
                        _make_subprocess_record(writer_proc.pid, "writer").to_dict(),
                    ],
                },
            )

        os.close(log_fd)
        log_fd = -1

        while not stopping and not parent_lost:
            if not _parent_still_owns_us(parent):
                parent_lost = True
                break

            if single_proc is not None:
                if single_proc.poll() is not None:
                    break
            elif reader_proc is not None and writer_proc is not None:
                if reader_proc.poll() is not None or writer_proc.poll() is not None:
                    break

            events = sel.select(timeout=0.1)
            for key, _mask in events:
                if key.data == "wake":
                    while True:
                        try:
                            if not os.read(wake_r, 256):
                                break
                        except OSError as exc:
                            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                                break
                            raise
                elif key.data == "heartbeat" and heartbeat_fd is not None:
                    try:
                        chunk = os.read(heartbeat_fd, 64)
                    except OSError as exc:
                        if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                            continue
                        chunk = b""
                    if chunk == b"":
                        parent_lost = True
                        break
    finally:
        clean_shutdown = stopping or parent_lost
        r_first = reader_proc.poll() if reader_proc is not None else None
        w_first = writer_proc.poll() if writer_proc is not None else None
        s_first = single_proc.poll() if single_proc is not None else None

        terminate_own_group(self_identity, grace_sec, direct_children=children)

        if single_proc is not None:
            rc_raw = s_first if s_first is not None else (single_proc.returncode or 0)
            exit_code = _normalize_returncode(rc_raw)
            failure_role = None if clean_shutdown else "main"
        elif reader_proc is not None and writer_proc is not None:
            if r_first is not None or w_first is not None:
                r_attr, w_attr = r_first, w_first
            else:
                r_attr, w_attr = reader_proc.returncode, writer_proc.returncode
            exit_code, failure_role = _attribute_pipe_exit(
                r_attr,
                w_attr,
                clean_shutdown=clean_shutdown,
            )

        reason = "parent_lost" if parent_lost else ("signal_stop" if stopping else "child_exit")
        _emit_report(
            report_fd,
            {
                "event": "exited",
                "exit_code": exit_code,
                "failure_role": failure_role,
                "reason": reason,
            },
        )

        sel.close()
        signal.set_wakeup_fd(old_wakeup)
        os.close(wake_r)
        os.close(wake_w)
        if log_fd >= 0:
            os.close(log_fd)
        if heartbeat_fd is not None:
            try:
                os.close(heartbeat_fd)
            except OSError:
                pass
        if report_fd is not None:
            try:
                os.close(report_fd)
            except OSError:
                pass

    return exit_code


def supervise_single(
    parent: ProcIdentity,
    cmd: SingleCommand,
    log_path: Path,
    grace_sec: float = 3.0,
    *,
    heartbeat_fd: int | None = None,
    report_fd: int | None = None,
) -> int:
    return _run_guard_loop(
        parent=parent,
        cmd=cmd,
        log_path=log_path,
        grace_sec=grace_sec,
        heartbeat_fd=heartbeat_fd,
        report_fd=report_fd,
    )


def supervise_piped_pair(
    parent: ProcIdentity,
    cmd: PipedCommandPair,
    log_path: Path,
    grace_sec: float = 3.0,
    *,
    heartbeat_fd: int | None = None,
    report_fd: int | None = None,
) -> int:
    return _run_guard_loop(
        parent=parent,
        cmd=cmd,
        log_path=log_path,
        grace_sec=grace_sec,
        heartbeat_fd=heartbeat_fd,
        report_fd=report_fd,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parent-pid", type=int, required=True)
    parser.add_argument("--parent-starttime", type=int, required=True)
    parser.add_argument("--parent-boot-id", type=str, required=True)
    parser.add_argument("--log-path", type=Path, required=True)
    parser.add_argument("--grace", type=float, default=3.0)
    parser.add_argument("--heartbeat-fd", type=int, default=None)
    parser.add_argument("--report-fd", type=int, default=None)
    parser.add_argument("--spec-json", type=str, required=True)
    args = parser.parse_args(argv)

    if args.grace <= 0:
        parser.error("--grace must be positive")

    parent = ProcIdentity(
        boot_id=BootId(args.parent_boot_id),
        pid=args.parent_pid,
        pgid=args.parent_pid,
        starttime_ticks=args.parent_starttime,
    )
    cmd = command_from_dict(json.loads(args.spec_json))
    if isinstance(cmd, SingleCommand):
        return supervise_single(
            parent,
            cmd,
            args.log_path,
            args.grace,
            heartbeat_fd=args.heartbeat_fd,
            report_fd=args.report_fd,
        )
    return supervise_piped_pair(
        parent,
        cmd,
        args.log_path,
        args.grace,
        heartbeat_fd=args.heartbeat_fd,
        report_fd=args.report_fd,
    )


if __name__ == "__main__":
    raise SystemExit(main())
