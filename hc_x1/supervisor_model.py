"""Data structures, state transitions, atomic manifest IO, FD_CLOEXEC hardware lock, and stale-session reaper."""
from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
from enum import Enum
import fcntl
import hashlib
import json
import os
from pathlib import Path
import time
from typing import Any, Literal, NewType, Sequence

from hc_x1.process_group_guard import (
    ComponentCommand,
    ProcIdentity,
    SubprocessRecord,
    command_from_dict,
    group_members_verified,
    is_same_live_process,
    terminate_process_group,
)

ComponentId = NewType("ComponentId", str)
SessionId = NewType("SessionId", str)

DEFAULT_LOCK_FILE = Path("/tmp/hc_x1_hardware.lock")


class LockBusyError(RuntimeError):
    """Raised when another active HC_X1 supervisor holds the exclusive hardware lock."""


class FailureDomain(str, Enum):
    MOTION = "motion"
    CAMERAS = "cameras"


class SupervisorPhase(str, Enum):
    STARTING = "starting"
    RUNNING = "running"
    DEGRADED = "degraded"
    STOPPING = "stopping"
    STOPPED = "stopped"
    FAILED = "failed"


class DomainHealth(str, Enum):
    DISABLED = "disabled"
    STARTING = "starting"
    RUNNING = "running"
    DEGRADED = "degraded"
    FAILED = "failed"
    STOPPED = "stopped"


@dataclass(frozen=True)
class NeverRestartPolicy:
    kind: Literal["never"] = "never"

    def to_dict(self) -> dict[str, Any]:
        return {"kind": "never"}


@dataclass(frozen=True)
class BackoffRestartPolicy:
    initial_backoff_sec: float = 1.0
    max_backoff_sec: float = 15.0
    multiplier: float = 2.0
    max_restarts_in_window: int = 5
    window_sec: float = 60.0
    stable_reset_sec: float = 30.0
    kind: Literal["on_failure"] = "on_failure"

    def to_dict(self) -> dict[str, Any]:
        return {
            "kind": "on_failure",
            "initial_backoff_sec": self.initial_backoff_sec,
            "max_backoff_sec": self.max_backoff_sec,
            "multiplier": self.multiplier,
            "max_restarts_in_window": self.max_restarts_in_window,
            "window_sec": self.window_sec,
            "stable_reset_sec": self.stable_reset_sec,
        }


RestartPolicy = NeverRestartPolicy | BackoffRestartPolicy


def restart_policy_from_dict(raw: dict[str, Any]) -> RestartPolicy:
    kind = raw.get("kind", "never")
    if kind == "never":
        return NeverRestartPolicy()
    if kind == "on_failure":
        return BackoffRestartPolicy(
            initial_backoff_sec=float(raw.get("initial_backoff_sec", 1.0)),
            max_backoff_sec=float(raw.get("max_backoff_sec", 15.0)),
            multiplier=float(raw.get("multiplier", 2.0)),
            max_restarts_in_window=int(raw.get("max_restarts_in_window", 5)),
            window_sec=float(raw.get("window_sec", 60.0)),
            stable_reset_sec=float(raw.get("stable_reset_sec", 30.0)),
        )
    raise ValueError(f"Unknown restart policy kind: {kind!r}")


@dataclass(frozen=True)
class ComponentSpec:
    component_id: ComponentId
    domain: FailureDomain
    enabled: bool
    disabled_reason: str | None
    log_relpath: str
    grace_stop_sec: float
    restart_policy: RestartPolicy
    command: ComponentCommand

    @property
    def cpus(self) -> str | None:
        return self.command.cpu_affinity

    @property
    def nice(self) -> int | None:
        return self.command.nice

    def to_dict(self) -> dict[str, Any]:
        return {
            "component_id": str(self.component_id),
            "domain": self.domain.value,
            "enabled": self.enabled,
            "disabled_reason": self.disabled_reason,
            "log_relpath": self.log_relpath,
            "grace_stop_sec": self.grace_stop_sec,
            "restart_policy": self.restart_policy.to_dict(),
            "command": self.command.to_dict(),
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> ComponentSpec:
        return cls(
            component_id=ComponentId(str(raw["component_id"])),
            domain=FailureDomain(str(raw["domain"])),
            enabled=bool(raw["enabled"]),
            disabled_reason=str(raw["disabled_reason"]) if raw.get("disabled_reason") is not None else None,
            log_relpath=str(raw["log_relpath"]),
            grace_stop_sec=float(raw.get("grace_stop_sec", 3.0)),
            restart_policy=restart_policy_from_dict(raw.get("restart_policy", {"kind": "never"})),
            command=command_from_dict(raw["command"]),
        )


@dataclass(frozen=True)
class DisabledState:
    reason: str = "flag_off"
    kind: Literal["disabled"] = "disabled"


@dataclass(frozen=True)
class PendingState:
    kind: Literal["pending"] = "pending"


@dataclass(frozen=True)
class RunningState:
    guard: ProcIdentity
    subprocesses: tuple[SubprocessRecord, ...]
    started_at_mono: float
    started_at_wall: str
    generation: int = 1
    restarts: int = 0
    restart_timestamps_mono: tuple[float, ...] = ()
    last_failure_role: str | None = None
    kind: Literal["running"] = "running"


@dataclass(frozen=True)
class BackoffState:
    retry_at_mono: float
    retry_at_wall: str
    generation: int
    restarts: int
    restart_timestamps_mono: tuple[float, ...]
    last_exit_code: int
    failure_role: str | None
    error: str
    kind: Literal["backoff"] = "backoff"


@dataclass(frozen=True)
class StoppingState:
    guard: ProcIdentity
    deadline_mono: float
    escalated_sigkill: bool = False
    generation: int = 1
    restarts: int = 0
    restart_timestamps_mono: tuple[float, ...] = ()
    restart_after_stop: bool = False
    kind: Literal["stopping"] = "stopping"


@dataclass(frozen=True)
class StoppedState:
    stopped_at_wall: str
    generation: int = 1
    restarts: int = 0
    last_exit_code: int | None = None
    kind: Literal["stopped"] = "stopped"


@dataclass(frozen=True)
class FailedState:
    failed_at_wall: str
    generation: int
    restarts: int
    exit_code: int
    failure_role: str | None
    error: str
    kind: Literal["failed"] = "failed"


ComponentLifecycle = (
    DisabledState
    | PendingState
    | RunningState
    | BackoffState
    | StoppingState
    | StoppedState
    | FailedState
)


@dataclass(frozen=True)
class RosEnvSnapshot:
    control_domain_id: int
    control_rmw: str
    camera_domain_id: int
    camera_rmw: str
    fastrtps_profiles_file: str | None
    cyclonedds_uri: str | None

    def to_dict(self) -> dict[str, Any]:
        return {
            "control_domain_id": self.control_domain_id,
            "control_rmw": self.control_rmw,
            "camera_domain_id": self.camera_domain_id,
            "camera_rmw": self.camera_rmw,
            "fastrtps_profiles_file": self.fastrtps_profiles_file,
            "cyclonedds_uri": self.cyclonedds_uri,
        }


@dataclass(frozen=True)
class CpuTopologySnapshot:
    active: bool
    source: str
    marvin_rt_cpu: str
    support_cpus: str
    media_cpus: str
    marvin_nice: int
    camera_nice: int

    def to_dict(self) -> dict[str, Any]:
        return {
            "active": self.active,
            "source": self.source,
            "marvin_rt_cpu": self.marvin_rt_cpu,
            "support_cpus": self.support_cpus,
            "media_cpus": self.media_cpus,
            "marvin_nice": self.marvin_nice,
            "camera_nice": self.camera_nice,
        }


@dataclass(frozen=True)
class DomainSummary:
    health: DomainHealth
    enabled_count: int
    running_count: int
    failed_components: tuple[ComponentId, ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "health": self.health.value,
            "enabled_count": self.enabled_count,
            "running_count": self.running_count,
            "failed_components": [str(c) for c in self.failed_components],
        }


@dataclass(frozen=True)
class SessionManifest:
    schema_version: Literal[1]
    session_id: SessionId
    project_root: Path
    log_dir: Path
    lock_file: Path
    control_socket: Path
    mode: Literal["foreground", "daemon"]
    phase: SupervisorPhase
    started_at: str
    updated_at: str
    ready_at: str | None
    stop_reason: str | None
    launch_flags: dict[str, Any]
    supervisor: ProcIdentity
    ros_env: RosEnvSnapshot
    cpu_topology: CpuTopologySnapshot
    hardware_config: Path
    python_smoother_config: Path | None
    normalized_upper_args: tuple[str, ...]
    domains: dict[FailureDomain, DomainSummary]
    components: dict[ComponentId, tuple[ComponentSpec, ComponentLifecycle]]
    launcher: ProcIdentity | None = None


@dataclass(frozen=True)
class StatusRequest:
    op: Literal["status"] = "status"

    def to_dict(self) -> dict[str, Any]:
        return {"op": "status"}


@dataclass(frozen=True)
class StopSupervisorRequest:
    timeout_sec: float = 10.0
    op: Literal["stop"] = "stop"

    def to_dict(self) -> dict[str, Any]:
        return {"op": "stop", "timeout_sec": self.timeout_sec}


@dataclass(frozen=True)
class RestartDomainRequest:
    domain: Literal["cameras"] = "cameras"
    timeout_sec: float = 15.0
    op: Literal["restart_domain"] = "restart_domain"

    def to_dict(self) -> dict[str, Any]:
        return {"op": "restart_domain", "domain": self.domain, "timeout_sec": self.timeout_sec}


ControlRequest = StatusRequest | StopSupervisorRequest | RestartDomainRequest


@dataclass(frozen=True)
class ControlResponse:
    ok: bool
    phase: SupervisorPhase
    message: str
    error: str | None = None
    manifest_dict: dict[str, Any] | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "phase": self.phase.value,
            "message": self.message,
            "error": self.error,
            "manifest": self.manifest_dict,
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> ControlResponse:
        return cls(
            ok=bool(raw["ok"]),
            phase=SupervisorPhase(str(raw.get("phase", "failed"))),
            message=str(raw.get("message", "")),
            error=str(raw["error"]) if raw.get("error") is not None else None,
            manifest_dict=raw.get("manifest") if isinstance(raw.get("manifest"), dict) else None,
        )


@dataclass(frozen=True)
class LaunchPlan:
    mode: Literal["foreground", "daemon"]
    project_root: Path
    session_id: SessionId
    log_dir: Path
    lock_file: Path
    control_socket: Path
    startup_timeout_sec: float
    hardware_config: Path
    python_smoother_config: Path | None
    normalized_upper_args: tuple[str, ...]
    launch_flags: dict[str, Any]
    ros_env: RosEnvSnapshot
    cpu_topology: CpuTopologySnapshot
    specs: dict[ComponentId, ComponentSpec]
    custom_startup_check_argv: tuple[str, ...] | None = None
    clean_cam_shm_offsets: bool = True
    launcher: ProcIdentity | None = None


def wall_now() -> str:
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def _wall_from_offset(offset_sec: float) -> str:
    return datetime.fromtimestamp(time.time() + offset_sec).astimezone().isoformat(timespec="milliseconds")


def make_control_socket_path(session_id: SessionId, *, uid: int | None = None) -> Path:
    effective_uid = os.getuid() if uid is None else uid
    sock_dir = Path(f"/tmp/hc_x1_ctl_{effective_uid}")
    candidate = sock_dir / f"{session_id}.sock"
    # Linux sockaddr_un.sun_path accepts at most 107 non-NUL bytes.
    if len(str(candidate).encode("utf-8")) > 100:
        digest = hashlib.sha256(str(session_id).encode("utf-8")).hexdigest()[:16]
        candidate = sock_dir / f"s_{digest}.sock"
    return candidate


def apply_component_exit(
    spec: ComponentSpec,
    current: RunningState | StoppingState,
    exit_code: int,
    *,
    failure_role: str | None,
    now_mono: float,
    now_wall: str,
    supervisor_stopping: bool,
) -> tuple[ComponentLifecycle, bool]:
    """Compute pure next ComponentLifecycle and whether this exit triggers fatal full-stack shutdown."""
    if supervisor_stopping or isinstance(current, StoppingState):
        return (
            StoppedState(
                stopped_at_wall=now_wall,
                generation=current.generation,
                restarts=current.restarts,
                last_exit_code=exit_code,
            ),
            False,
        )

    role_note = f" (role={failure_role})" if failure_role else ""
    policy = spec.restart_policy
    if isinstance(policy, NeverRestartPolicy):
        return (
            FailedState(
                failed_at_wall=now_wall,
                generation=current.generation,
                restarts=current.restarts,
                exit_code=exit_code,
                failure_role=failure_role,
                error=f"exited with code {exit_code}{role_note}",
            ),
            True,
        )

    history = current.restart_timestamps_mono
    if (now_mono - current.started_at_mono) >= policy.stable_reset_sec:
        history = ()
    cutoff = now_mono - policy.window_sec
    recent = tuple(ts for ts in history if ts >= cutoff)
    if len(recent) >= policy.max_restarts_in_window:
        return (
            FailedState(
                failed_at_wall=now_wall,
                generation=current.generation,
                restarts=current.restarts,
                exit_code=exit_code,
                failure_role=failure_role,
                error=f"restart budget exhausted ({policy.max_restarts_in_window} in {policy.window_sec:g}s), last code {exit_code}{role_note}",
            ),
            False,
        )

    delay = min(policy.max_backoff_sec, policy.initial_backoff_sec * (policy.multiplier ** len(recent)))
    next_restarts = current.restarts + 1
    return (
        BackoffState(
            retry_at_mono=now_mono + delay,
            retry_at_wall=_wall_from_offset(delay),
            generation=current.generation,
            restarts=next_restarts,
            restart_timestamps_mono=(*recent, now_mono),
            last_exit_code=exit_code,
            failure_role=failure_role,
            error=f"exited with code {exit_code}{role_note}; retry #{next_restarts} in {delay:.1f}s",
        ),
        False,
    )


def compute_domain_summary(
    entries: Sequence[tuple[ComponentSpec, ComponentLifecycle]],
    *,
    startup_passed: bool,
    stopping: bool,
    stopped: bool,
    domain: FailureDomain,
) -> DomainSummary:
    enabled = [(spec, st) for spec, st in entries if spec.enabled]
    if not enabled:
        return DomainSummary(DomainHealth.DISABLED, 0, 0, ())

    running_count = sum(1 for _, st in enabled if isinstance(st, RunningState))
    failed_cids = tuple(
        spec.component_id
        for spec, st in enabled
        if isinstance(st, (FailedState, BackoffState))
    )
    hard_failed = sum(1 for _, st in enabled if isinstance(st, FailedState))

    if stopped:
        health = DomainHealth.FAILED if hard_failed > 0 else DomainHealth.STOPPED
    elif stopping:
        health = DomainHealth.STOPPED if running_count == 0 else DomainHealth.DEGRADED
    elif domain == FailureDomain.MOTION:
        if hard_failed > 0:
            health = DomainHealth.FAILED
        elif not startup_passed or running_count < len(enabled):
            health = DomainHealth.STARTING
        else:
            health = DomainHealth.RUNNING
    else:
        if hard_failed == len(enabled):
            health = DomainHealth.FAILED
        elif failed_cids or any(isinstance(st, StoppingState) for _, st in enabled):
            health = DomainHealth.DEGRADED
        elif running_count < len(enabled):
            health = DomainHealth.STARTING
        else:
            health = DomainHealth.RUNNING

    return DomainSummary(
        health=health,
        enabled_count=len(enabled),
        running_count=running_count,
        failed_components=failed_cids,
    )


def compute_supervisor_phase(
    motion: DomainSummary,
    cameras: DomainSummary,
    *,
    startup_passed: bool,
    stopping: bool,
    stopped: bool,
    fatal_failed: bool,
) -> SupervisorPhase:
    if stopped:
        return SupervisorPhase.FAILED if fatal_failed else SupervisorPhase.STOPPED
    if stopping:
        return SupervisorPhase.STOPPING
    if fatal_failed or motion.health == DomainHealth.FAILED:
        return SupervisorPhase.FAILED
    if not startup_passed:
        return SupervisorPhase.STARTING
    if cameras.health in (DomainHealth.DEGRADED, DomainHealth.FAILED, DomainHealth.STARTING):
        return SupervisorPhase.DEGRADED
    return SupervisorPhase.RUNNING


def _serialize_component_entry(spec: ComponentSpec, st: ComponentLifecycle) -> dict[str, Any]:
    base: dict[str, Any] = {
        "domain": spec.domain.value,
        "enabled": spec.enabled,
        "kind": st.kind,
        "log_relpath": spec.log_relpath,
        "cpus": spec.cpus,
        "nice": spec.nice,
        "guard": None,
        "subprocesses": [],
        "generation": 0,
        "restarts": 0,
        "started_at": None,
        "retry_at": None,
        "last_exit_code": None,
        "failure_role": None,
        "error": None,
        "disabled_reason": spec.disabled_reason,
    }
    if isinstance(st, DisabledState):
        base["disabled_reason"] = st.reason
    elif isinstance(st, RunningState):
        known_pids = {s.pid for s in st.subprocesses}
        live_extra = [m for m in group_members_verified(st.guard) if m.pid not in known_pids]
        live_subs = [
            s for s in st.subprocesses
            if is_same_live_process(ProcIdentity(st.guard.boot_id, s.pid, st.guard.pgid, s.starttime_ticks))
        ]
        base.update(
            guard=st.guard.to_dict(),
            subprocesses=[s.to_dict() for s in (*live_subs, *live_extra)],
            generation=st.generation,
            restarts=st.restarts,
            started_at=st.started_at_wall,
            failure_role=st.last_failure_role,
        )
    elif isinstance(st, BackoffState):
        base.update(
            generation=st.generation,
            restarts=st.restarts,
            retry_at=st.retry_at_wall,
            last_exit_code=st.last_exit_code,
            failure_role=st.failure_role,
            error=st.error,
        )
    elif isinstance(st, StoppingState):
        base.update(guard=st.guard.to_dict(), generation=st.generation, restarts=st.restarts)
    elif isinstance(st, StoppedState):
        base.update(generation=st.generation, restarts=st.restarts, last_exit_code=st.last_exit_code)
    elif isinstance(st, FailedState):
        base.update(
            generation=st.generation,
            restarts=st.restarts,
            last_exit_code=st.exit_code,
            failure_role=st.failure_role,
            error=st.error,
        )
    return base


def manifest_to_dict(manifest: SessionManifest) -> dict[str, Any]:
    return {
        "schema_version": manifest.schema_version,
        "session_id": str(manifest.session_id),
        "project_root": str(manifest.project_root),
        "log_dir": str(manifest.log_dir),
        "lock_file": str(manifest.lock_file),
        "control_socket": str(manifest.control_socket),
        "mode": manifest.mode,
        "phase": manifest.phase.value,
        "started_at": manifest.started_at,
        "updated_at": manifest.updated_at,
        "ready_at": manifest.ready_at,
        "stop_reason": manifest.stop_reason,
        "launch_flags": dict(manifest.launch_flags),
        "supervisor": manifest.supervisor.to_dict(),
        "ros_env": manifest.ros_env.to_dict(),
        "cpu_topology": manifest.cpu_topology.to_dict(),
        "hardware_config": str(manifest.hardware_config),
        "python_smoother_config": str(manifest.python_smoother_config) if manifest.python_smoother_config else None,
        "normalized_upper_args": list(manifest.normalized_upper_args),
        "domains": {k.value: v.to_dict() for k, v in manifest.domains.items()},
        "components": {
            str(cid): _serialize_component_entry(spec, st)
            for cid, (spec, st) in manifest.components.items()
        },
        "launcher": manifest.launcher.to_dict() if manifest.launcher else None,
    }


def dump_manifest_atomic(manifest: SessionManifest) -> dict[str, Any]:
    payload = manifest_to_dict(manifest)
    manifest.log_dir.mkdir(parents=True, exist_ok=True)
    target = manifest.log_dir / "manifest.json"
    tmp = manifest.log_dir / f".manifest.json.tmp.{os.getpid()}"
    encoded = (json.dumps(payload, ensure_ascii=False, indent=2) + "\n").encode("utf-8")
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_CLOEXEC, 0o644)
    try:
        os.write(fd, encoded)
        os.fsync(fd)
    finally:
        os.close(fd)
    os.replace(tmp, target)
    return payload


def load_manifest_dict(manifest_path: Path) -> dict[str, Any]:
    raw = json.loads(manifest_path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict) or raw.get("schema_version") != 1:
        raise ValueError(f"Unsupported manifest schema at {manifest_path}")
    return raw


def derive_effective_status(manifest_dict: dict[str, Any], *, lock_held: bool) -> dict[str, Any]:
    """Merge persisted manifest with live /proc truth without mutating manifest.json on disk."""
    effective = json.loads(json.dumps(manifest_dict))
    phase = str(effective.get("phase", "stopped"))
    sup_raw = effective.get("supervisor")
    sup_alive = False
    if isinstance(sup_raw, dict):
        try:
            sup_alive = is_same_live_process(ProcIdentity.from_dict(sup_raw))
        except (KeyError, TypeError, ValueError):
            sup_alive = False

    if phase in ("starting", "running", "degraded", "stopping") and (not lock_held or not sup_alive):
        effective["phase"] = "failed"
        effective["stop_reason"] = effective.get("stop_reason") or "supervisor_died_unexpectedly"
        for _cid, comp in effective.get("components", {}).items():
            guard_raw = comp.get("guard")
            if isinstance(guard_raw, dict):
                try:
                    guard_ident = ProcIdentity.from_dict(guard_raw)
                    alive = is_same_live_process(guard_ident) or bool(group_members_verified(guard_ident))
                except (KeyError, TypeError, ValueError):
                    alive = False
                if alive:
                    comp["kind"] = "orphaned"
                    comp["error"] = "orphaned after supervisor death"
                elif comp.get("kind") in ("running", "stopping", "pending"):
                    comp["kind"] = "stopped"
        for dom in effective.get("domains", {}).values():
            if isinstance(dom, dict) and dom.get("enabled_count", 0) > 0:
                dom["health"] = "failed"
                dom["running_count"] = 0
    return effective


@dataclass
class HardwareLockHandle:
    path: Path
    fd: int
    _closed: bool = False

    def write_owner_metadata(
        self,
        owner: ProcIdentity,
        session_id: SessionId,
        manifest_path: Path,
        socket_path: Path,
    ) -> None:
        payload = json.dumps(
            {
                "owner": owner.to_dict(),
                "session_id": str(session_id),
                "manifest_path": str(manifest_path),
                "control_socket": str(socket_path),
                "updated_at": wall_now(),
            },
            ensure_ascii=False,
        ) + "\n"
        os.lseek(self.fd, 0, os.SEEK_SET)
        os.ftruncate(self.fd, 0)
        os.write(self.fd, payload.encode("utf-8"))
        os.fsync(self.fd)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            fcntl.flock(self.fd, fcntl.LOCK_UN)
        except OSError:
            pass
        try:
            os.close(self.fd)
        except OSError:
            pass


def acquire_or_adopt_hardware_lock(
    lock_path: Path,
    *,
    inherited_fd: int | None = None,
) -> HardwareLockHandle:
    if inherited_fd is not None:
        # Strip inheritability immediately so no guard, ROS node, or check subprocess leaks the lock fd.
        os.set_inheritable(inherited_fd, False)
        try:
            fcntl.flock(inherited_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise LockBusyError(f"Hardware lock {lock_path} is held by another process") from exc
        return HardwareLockHandle(path=lock_path, fd=inherited_fd)

    lock_path.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open(lock_path, os.O_CREAT | os.O_RDWR | os.O_CLOEXEC, 0o644)
    os.set_inheritable(fd, False)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        os.close(fd)
        raise LockBusyError(f"Hardware lock {lock_path} is held by another process") from exc
    return HardwareLockHandle(path=lock_path, fd=fd)


def probe_lock_held(lock_path: Path) -> bool:
    if not lock_path.exists():
        return False
    try:
        fd = os.open(lock_path, os.O_RDWR | os.O_CLOEXEC)
    except OSError:
        return False
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.flock(fd, fcntl.LOCK_UN)
        return False
    except BlockingIOError:
        return True
    finally:
        os.close(fd)


def resolve_active_manifest_path(project_root: Path, *, session_id: str | None = None) -> Path | None:
    runtime_root = project_root / "runtime"
    if session_id:
        cand = runtime_root / session_id / "manifest.json"
        if cand.is_file():
            return cand
        if not session_id.startswith("session_"):
            cand2 = runtime_root / f"session_{session_id}" / "manifest.json"
            if cand2.is_file():
                return cand2
        return None

    env_dir = os.environ.get("HC_X1_LOG_DIR")
    if env_dir:
        cand = Path(env_dir) / "manifest.json"
        if cand.is_file():
            return cand

    current_cand = runtime_root / "current" / "manifest.json"
    if current_cand.is_file():
        return current_cand

    flat_cand = runtime_root / "manifest.json"
    if flat_cand.is_file():
        return flat_cand

    if runtime_root.is_dir():
        sessions = sorted(runtime_root.glob("session_*/manifest.json"), reverse=True)
        if sessions:
            return sessions[0]
    return None


def update_current_symlink(project_root: Path, log_dir: Path) -> None:
    runtime_root = (project_root / "runtime").resolve()
    resolved_log = log_dir.resolve()
    if resolved_log == runtime_root:
        return
    runtime_root.mkdir(parents=True, exist_ok=True)
    link_target = resolved_log.name if resolved_log.parent == runtime_root else str(resolved_log)
    current_link = runtime_root / "current"
    tmp_link = runtime_root / f".current.tmp.{os.getpid()}"
    try:
        os.unlink(tmp_link)
    except FileNotFoundError:
        pass
    os.symlink(link_target, tmp_link)
    os.replace(tmp_link, current_link)


def reconcile_previous_session(project_root: Path, *, grace_sec: float = 3.0) -> list[str]:
    """Reap orphaned component process groups recorded in a stale manifest using verified ProcIdentity."""
    manifest_path = resolve_active_manifest_path(project_root)
    if manifest_path is None:
        return []
    try:
        raw = load_manifest_dict(manifest_path)
    except (OSError, ValueError, json.JSONDecodeError):
        return []

    reaped: list[str] = []
    for cid, comp in raw.get("components", {}).items():
        if not isinstance(comp, dict):
            continue
        guard_raw = comp.get("guard")
        if not isinstance(guard_raw, dict):
            continue
        try:
            guard_ident = ProcIdentity.from_dict(guard_raw)
        except (KeyError, TypeError, ValueError):
            continue
        if terminate_process_group(guard_ident, grace_sec=grace_sec):
            reaped.append(str(cid))
        if comp.get("kind") in ("running", "stopping", "pending"):
            comp["kind"] = "stopped"

    sock_str = raw.get("control_socket")
    if isinstance(sock_str, str) and sock_str:
        try:
            os.unlink(sock_str)
        except OSError:
            pass

    if raw.get("mode") == "daemon" and isinstance(raw.get("launcher"), dict):
        try:
            launcher_ident = ProcIdentity.from_dict(raw["launcher"])
            if launcher_ident.pid == launcher_ident.pgid and is_same_live_process(launcher_ident):
                os.kill(launcher_ident.pid, signal.SIGTERM)
        except (KeyError, TypeError, ValueError, OSError):
            pass

    if raw.get("phase") in ("starting", "running", "degraded", "stopping"):
        raw["phase"] = "stopped"
        raw["stop_reason"] = raw.get("stop_reason") or "reconciled_stale_session"
        raw["updated_at"] = wall_now()
        tmp = manifest_path.parent / f".manifest.reconcile.tmp.{os.getpid()}"
        try:
            tmp.write_text(json.dumps(raw, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            os.replace(tmp, manifest_path)
        except OSError:
            pass

    return reaped
