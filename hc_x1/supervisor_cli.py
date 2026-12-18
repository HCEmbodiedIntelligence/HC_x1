"""HC_X1 component specification builder, Unix control socket client, and operator CLI handlers."""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import socket
import sys
import time
from typing import Any, Literal

from hc_x1.process_group_guard import (
    PipedCommandPair,
    ProcIdentity,
    SingleCommand,
    StageCommand,
    is_same_live_process,
    read_proc_identity,
    terminate_process_group,
)
from hc_x1.supervisor_model import (
    DEFAULT_LOCK_FILE,
    BackoffRestartPolicy,
    ComponentId,
    ComponentSpec,
    ControlRequest,
    ControlResponse,
    CpuTopologySnapshot,
    FailureDomain,
    LaunchPlan,
    LockBusyError,
    NeverRestartPolicy,
    RestartDomainRequest,
    RosEnvSnapshot,
    SessionId,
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
)


from hc_x1.yaml_loader import load_yaml_with_base


def parse_bool(raw: str) -> bool:
    low = raw.strip().lower()
    if low in ("true", "1", "yes", "on"):
        return True
    if low in ("false", "0", "no", "off"):
        return False
    raise ValueError(f"Invalid boolean flag: {raw!r}")


def resolve_robot_profile(
    hardware_config: Path,
    env: dict[str, str],
    explicit: str | None = None,
) -> Literal["x1", "x1l"]:
    raw = (explicit if explicit is not None else env.get("HC_X1_PROFILE", "")).strip().lower()
    if raw:
        if raw == "x1":
            return "x1"
        if raw == "x1l":
            return "x1l"
        raise ValueError(f"Invalid robot profile: {raw!r} (expected 'x1' or 'x1l')")
    if hardware_config.name == "hardware.yaml":
        return "x1"
    if hardware_config.name == "hardware_x1l.yaml":
        return "x1l"
    if hardware_config.is_file():
        try:
            loaded = load_yaml_with_base(hardware_config)
            if isinstance(loaded, dict):
                if loaded.get("robot_name") == "hc_tj_x1l":
                    return "x1l"
                if loaded.get("robot_name") == "hc_tj":
                    return "x1"
        except Exception:
            pass
    return "x1"


def _cli_tag() -> str:
    return os.environ.get("HC_X1_TAG", "HC_X1")


def build_hc_x1_specs(
    *,
    project_root: Path,
    hardware_config: Path,
    python_smoother_config: Path | None,
    smoother_script: Path,
    relay_script: Path,
    upper_body_script: Path,
    normalized_upper_args: tuple[str, ...],
    enable_chassis: bool,
    chassis_control: bool,
    enable_hands: bool,
    hands_control: bool,
    enable_camera: bool,
    enable_head_camera: bool,
    enable_wrist_cameras: bool,
    enable_gpio_estop: bool,
    ros_env: RosEnvSnapshot,
    cpu_topology: CpuTopologySnapshot,
    env: dict[str, str],
    robot_profile: Literal["x1", "x1l"] | None = None,
    enable_d405: bool = False,
    d405_left: bool = True,
    d405_right: bool = True,
) -> dict[ComponentId, ComponentSpec]:
    resolved_profile = resolve_robot_profile(hardware_config, env, robot_profile)
    support_cpus = (
        cpu_topology.support_cpus
        if cpu_topology.active and cpu_topology.support_cpus.lower() != "off"
        else None
    )
    media_cpus = (
        cpu_topology.media_cpus
        if cpu_topology.active and cpu_topology.media_cpus.lower() != "off"
        else None
    )
    smoother_cpu_env = env.get("HC_X1_SMOOTHER_CPU", "").strip()
    if smoother_cpu_env and smoother_cpu_env.lower() != "off":
        smoother_cpus: str | None = smoother_cpu_env
    elif smoother_cpu_env.lower() == "off":
        smoother_cpus = None
    else:
        smoother_cpus = support_cpus

    specs: dict[ComponentId, ComponentSpec] = {}

    specs[ComponentId("upper_body")] = ComponentSpec(
        component_id=ComponentId("upper_body"),
        domain=FailureDomain.MOTION,
        enabled=True,
        disabled_reason=None,
        log_relpath="drivers/upper_body.log",
        grace_stop_sec=5.0,
        restart_policy=NeverRestartPolicy(),
        command=SingleCommand(
            stage=StageCommand(
                argv=(
                    "bash",
                    str(upper_body_script),
                    f"hardware_config:={hardware_config}",
                    *normalized_upper_args,
                )
            ),
            cpu_affinity=support_cpus,
            nice=cpu_topology.marvin_nice,
        ),
    )

    specs[ComponentId("chassis")] = ComponentSpec(
        component_id=ComponentId("chassis"),
        domain=FailureDomain.MOTION,
        enabled=enable_chassis,
        disabled_reason=None if enable_chassis else "flag_off",
        log_relpath="drivers/chassis.log",
        grace_stop_sec=4.0,
        restart_policy=NeverRestartPolicy(),
        command=SingleCommand(
            stage=StageCommand(
                argv=(
                    "bash",
                    str(project_root / "src" / "hc_tj" / "run_chassis_bridge.sh"),
                    f"control:={str(chassis_control).lower()}",
                )
            ),
            cpu_affinity=support_cpus,
            nice=None,
        ),
    )

    specs[ComponentId("hands")] = ComponentSpec(
        component_id=ComponentId("hands"),
        domain=FailureDomain.MOTION,
        enabled=enable_hands,
        disabled_reason=None if enable_hands else "flag_off",
        log_relpath="drivers/hands.log",
        grace_stop_sec=4.0,
        restart_policy=NeverRestartPolicy(),
        command=SingleCommand(
            stage=StageCommand(
                argv=(
                    "bash",
                    str(project_root / "src" / "omnihand_o10_rs485_bridge" / "run_omnihand_rs485.sh"),
                    "--skip-uart-config",
                    f"enable_control:={str(hands_control).lower()}",
                )
            ),
            cpu_affinity=support_cpus,
            nice=None,
        ),
    )

    smoother_enabled = python_smoother_config is not None
    smoother_cfg_str = str(python_smoother_config) if python_smoother_config else ""
    specs[ComponentId("joint_smoother")] = ComponentSpec(
        component_id=ComponentId("joint_smoother"),
        domain=FailureDomain.MOTION,
        enabled=smoother_enabled,
        disabled_reason=None if smoother_enabled else "cpp_internal_smoother",
        log_relpath="joint_smoother.log",
        grace_stop_sec=3.0,
        restart_policy=NeverRestartPolicy(),
        command=SingleCommand(
            stage=StageCommand(
                argv=(
                    "/usr/bin/python3",
                    "-u",
                    str(smoother_script),
                    "--config",
                    smoother_cfg_str or "disabled",
                    *(f"--launch-arg={a}" for a in normalized_upper_args),
                )
            ),
            cpu_affinity=smoother_cpus,
            nice=None,
        ),
    )

    cam_share = project_root / "install" / "hc_tj_camera_bridge" / "share" / "hc_tj_camera_bridge" / "config"
    common_cam_cfg = cam_share / "common_cameras.yaml"
    cam_cfg = cam_share / ("cameras.yaml" if resolved_profile == "x1" else "cameras_x1l.yaml")
    cam_bin_dir = project_root / "install" / "hc_tj_camera_bridge" / "lib" / "hc_tj_camera_bridge"
    cam_param_args: tuple[str, ...] = (
        ("--params-file", str(common_cam_cfg), "--params-file", str(cam_cfg))
        if common_cam_cfg.is_file()
        else ("--params-file", str(cam_cfg))
    )

    if resolved_profile == "x1":
        head_video_only = env.get("HC_X1_HEAD_VIDEO_ONLY", "0").strip().lower() in ("1", "true", "yes", "on")
        x1_cam_env_list: list[tuple[str, str]] = [
            ("ROS_DOMAIN_ID", str(ros_env.control_domain_id)),
            ("RMW_IMPLEMENTATION", ros_env.control_rmw),
        ]
        head_dds = env.get("HC_X1_HEAD_CAMERA_DDS_PROFILE") or ros_env.fastrtps_profiles_file or ""
        if head_dds and Path(head_dds).is_file():
            x1_cam_env_list.append(("FASTRTPS_DEFAULT_PROFILES_FILE", head_dds))
            x1_cam_env_list.append(("FASTDDS_DEFAULT_PROFILES_FILE", head_dds))
        x1_cam_env_set = tuple(x1_cam_env_list)
        x1_cam_env_unset: tuple[str, ...] = (
            ("CYCLONEDDS_URI",) if ros_env.control_rmw != "rmw_cyclonedds_cpp" else ()
        )

        depth_enabled = enable_camera and enable_head_camera and not head_video_only
        depth_reason = None if depth_enabled else ("head_video_only" if (enable_camera and enable_head_camera and head_video_only) else "flag_off")
        x1_cam_nodes: tuple[tuple[str, str, bool, str | None], ...] = (
            ("camera_bridge_head", "image_jpeg_compressor", enable_camera and enable_head_camera, None if (enable_camera and enable_head_camera) else "flag_off"),
            ("camera_bridge_head_depth", "depth_png_compressor", depth_enabled, depth_reason),
            ("camera_bridge_overhead", "image_jpeg_compressor", enable_camera and enable_head_camera, None if (enable_camera and enable_head_camera) else "flag_off"),
        )
        for node_name, bin_name, node_enabled, node_reason in x1_cam_nodes:
            specs[ComponentId(node_name)] = ComponentSpec(
                component_id=ComponentId(node_name),
                domain=FailureDomain.CAMERAS,
                enabled=node_enabled,
                disabled_reason=node_reason,
                log_relpath=f"{node_name}.log",
                grace_stop_sec=3.0,
                restart_policy=BackoffRestartPolicy(),
                command=SingleCommand(
                    stage=StageCommand(
                        argv=(
                            str(cam_bin_dir / bin_name),
                            "--ros-args",
                            "-r",
                            f"__node:={node_name}",
                            *cam_param_args,
                        ),
                        env_set=x1_cam_env_set,
                        env_unset=x1_cam_env_unset,
                    ),
                    cpu_affinity=media_cpus,
                    nice=cpu_topology.camera_nice,
                ),
            )

        specs[ComponentId("camera_calibration")] = ComponentSpec(
            component_id=ComponentId("camera_calibration"),
            domain=FailureDomain.CAMERAS,
            enabled=enable_camera,
            disabled_reason=None if enable_camera else "flag_off",
            log_relpath="camera_calibration.log",
            grace_stop_sec=3.0,
            restart_policy=BackoffRestartPolicy(),
            command=SingleCommand(
                stage=StageCommand(
                    argv=(
                        str(cam_bin_dir / "camera_calibration_json_bridge"),
                        "--ros-args",
                        "-r",
                        "__node:=camera_bridge_head_calibration",
                        *cam_param_args,
                    ),
                    env_set=(*x1_cam_env_set, ("RMW_FASTRTPS_PUBLICATION_MODE", "SYNCHRONOUS")),
                    env_unset=x1_cam_env_unset,
                ),
                cpu_affinity=support_cpus,
                nice=cpu_topology.camera_nice,
            ),
        )

        d405_args: list[str] = []
        if not d405_left:
            d405_args.append("left_enabled:=false")
        if not d405_right:
            d405_args.append("right_enabled:=false")
        d405_active = enable_camera and enable_d405
        specs[ComponentId("d405_camera")] = ComponentSpec(
            component_id=ComponentId("d405_camera"),
            domain=FailureDomain.CAMERAS,
            enabled=d405_active,
            disabled_reason=None if d405_active else "flag_off",
            log_relpath="d405_camera.log",
            grace_stop_sec=4.0,
            restart_policy=BackoffRestartPolicy(),
            command=SingleCommand(
                stage=StageCommand(
                    argv=(
                        "bash",
                        str(project_root / "src" / "hc_d405_stereo_camera" / "run_camera.sh"),
                        *d405_args,
                    ),
                    env_set=x1_cam_env_set,
                    env_unset=x1_cam_env_unset,
                ),
                cpu_affinity=media_cpus,
                nice=cpu_topology.camera_nice,
            ),
        )
    else:
        cyclone_uri = ros_env.cyclonedds_uri or ""
        cyclone_file_ok = bool(cyclone_uri) and Path(cyclone_uri.removeprefix("file://")).is_file()
        cam_domain_env_set: tuple[tuple[str, str], ...] = (
            ("ROS_DOMAIN_ID", str(ros_env.camera_domain_id)),
            ("RMW_IMPLEMENTATION", ros_env.camera_rmw),
            *((("CYCLONEDDS_URI", cyclone_uri),) if cyclone_file_ok else ()),
        )
        cam_domain_env_unset: tuple[str, ...] = (
            "FASTRTPS_DEFAULT_PROFILES_FILE",
            "FASTDDS_DEFAULT_PROFILES_FILE",
            *( () if cyclone_file_ok else ("CYCLONEDDS_URI",) ),
        )

        cam_nodes = (
            ("camera_bridge_head", "image_jpeg_compressor", enable_camera and enable_head_camera),
            ("camera_bridge_head_depth", "depth_png_compressor", enable_camera and enable_head_camera),
            ("camera_bridge_left_wrist", "image_jpeg_compressor", enable_camera and enable_wrist_cameras),
            ("camera_bridge_left_wrist_depth", "depth_png_compressor", enable_camera and enable_wrist_cameras),
            ("camera_bridge_right_wrist", "image_jpeg_compressor", enable_camera and enable_wrist_cameras),
            ("camera_bridge_right_wrist_depth", "depth_png_compressor", enable_camera and enable_wrist_cameras),
        )
        for node_name, bin_name, node_enabled in cam_nodes:
            specs[ComponentId(node_name)] = ComponentSpec(
                component_id=ComponentId(node_name),
                domain=FailureDomain.CAMERAS,
                enabled=node_enabled,
                disabled_reason=None if node_enabled else "flag_off",
                log_relpath=f"{node_name}.log",
                grace_stop_sec=3.0,
                restart_policy=BackoffRestartPolicy(),
                command=SingleCommand(
                    stage=StageCommand(
                        argv=(
                            str(cam_bin_dir / bin_name),
                            "--ros-args",
                            "-r",
                            f"__node:={node_name}",
                            *cam_param_args,
                        ),
                        env_set=cam_domain_env_set,
                        env_unset=cam_domain_env_unset,
                    ),
                    cpu_affinity=media_cpus,
                    nice=cpu_topology.camera_nice,
                ),
            )

        home_dir = Path(env.get("HOME") or str(Path.home()))
        cam_ws_root = Path(env.get("HC_X1L_CAMERA_WS") or (home_dir / "Projects" / "ROS2_WS"))
        cam_ws_setup = cam_ws_root / "install" / "setup.bash"
        own_setup = project_root / "install" / "setup.bash"

        def _relay_stage_argv(mode: Literal["read", "write"]) -> tuple[str, ...]:
            if cam_ws_setup.is_file():
                return (
                    "bash",
                    "-c",
                    'set +u; source "$1"; [[ -f "$2" ]] && source "$2"; set -u; exec /usr/bin/python3 "$3" --mode "$4"',
                    "_",
                    str(cam_ws_setup),
                    str(own_setup),
                    str(relay_script),
                    mode,
                )
            return ("/usr/bin/python3", str(relay_script), "--mode", mode)

        writer_env_set: list[tuple[str, str]] = [
            ("ROS_DOMAIN_ID", str(ros_env.control_domain_id)),
            ("RMW_IMPLEMENTATION", ros_env.control_rmw),
        ]
        writer_env_unset: list[str] = []
        if ros_env.control_rmw != "rmw_cyclonedds_cpp":
            writer_env_unset.append("CYCLONEDDS_URI")
        if ros_env.fastrtps_profiles_file and Path(ros_env.fastrtps_profiles_file).is_file():
            writer_env_set.append(("FASTRTPS_DEFAULT_PROFILES_FILE", ros_env.fastrtps_profiles_file))
            writer_env_set.append(("FASTDDS_DEFAULT_PROFILES_FILE", ros_env.fastrtps_profiles_file))

        specs[ComponentId("camera_domain_relay")] = ComponentSpec(
            component_id=ComponentId("camera_domain_relay"),
            domain=FailureDomain.CAMERAS,
            enabled=enable_camera,
            disabled_reason=None if enable_camera else "flag_off",
            log_relpath="camera_domain_relay.log",
            grace_stop_sec=3.0,
            restart_policy=BackoffRestartPolicy(),
            command=PipedCommandPair(
                reader=StageCommand(
                    argv=_relay_stage_argv("read"),
                    env_set=cam_domain_env_set,
                    env_unset=cam_domain_env_unset,
                ),
                writer=StageCommand(
                    argv=_relay_stage_argv("write"),
                    env_set=tuple(writer_env_set),
                    env_unset=tuple(writer_env_unset),
                ),
                cpu_affinity=media_cpus,
                nice=cpu_topology.camera_nice,
            ),
        )

        specs[ComponentId("camera_calibration")] = ComponentSpec(
            component_id=ComponentId("camera_calibration"),
            domain=FailureDomain.CAMERAS,
            enabled=enable_camera,
            disabled_reason=None if enable_camera else "flag_off",
            log_relpath="camera_calibration.log",
            grace_stop_sec=3.0,
            restart_policy=BackoffRestartPolicy(),
            command=SingleCommand(
                stage=StageCommand(
                    argv=(
                        str(cam_bin_dir / "camera_calibration_json_bridge"),
                        "--ros-args",
                        "-r",
                        "__node:=camera_bridge_head_calibration",
                        *cam_param_args,
                    ),
                    env_set=(("RMW_FASTRTPS_PUBLICATION_MODE", "SYNCHRONOUS"),),
                ),
                cpu_affinity=support_cpus,
                nice=cpu_topology.camera_nice,
            ),
        )

    gpio_path = Path(env.get("HC_GPIO_ESTOP_PATH", "/sys/class/gpio/gpio309/value"))
    gpio_trigger = env.get("HC_GPIO_ESTOP_TRIGGER", "1")
    gpio_readable = os.access(gpio_path, os.R_OK)
    gpio_active = enable_gpio_estop and gpio_readable
    gpio_reason = None if gpio_active else ("flag_off" if not enable_gpio_estop else f"unreadable:{gpio_path}")
    specs[ComponentId("gpio_estop")] = ComponentSpec(
        component_id=ComponentId("gpio_estop"),
        domain=FailureDomain.MOTION,
        enabled=gpio_active,
        disabled_reason=gpio_reason,
        log_relpath="gpio_estop.log",
        grace_stop_sec=3.0,
        restart_policy=NeverRestartPolicy(),
        command=SingleCommand(
            stage=StageCommand(
                argv=(
                    "/usr/bin/python3",
                    "-u",
                    str(project_root / "hc_x1" / "gpio_estop_bridge.py"),
                    "--gpio-path",
                    str(gpio_path),
                    "--trigger-value",
                    str(gpio_trigger),
                )
            ),
            cpu_affinity=support_cpus,
            nice=None,
        ),
    )

    return specs


def send_control_request(
    project_root: Path,
    request: ControlRequest,
    *,
    socket_timeout_sec: float = 25.0,
) -> ControlResponse:
    manifest_path = resolve_active_manifest_path(project_root)
    if manifest_path is None:
        return ControlResponse(
            ok=False,
            phase=SupervisorPhase.STOPPED,
            message="",
            error="no active HC_X1 session manifest found",
        )
    raw = load_manifest_dict(manifest_path)
    sock_path = Path(str(raw["control_socket"]))
    if not sock_path.exists():
        return ControlResponse(
            ok=False,
            phase=SupervisorPhase.STOPPED,
            message="",
            error=f"control socket not running: {sock_path}",
        )

    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as cli:
        cli.settimeout(socket_timeout_sec)
        try:
            cli.connect(str(sock_path))
            cli.sendall((json.dumps(request.to_dict()) + "\n").encode("utf-8"))
            chunks: list[bytes] = []
            while True:
                part = cli.recv(8192)
                if not part:
                    break
                chunks.append(part)
                if b"\n" in part:
                    break
        except OSError as exc:
            return ControlResponse(
                ok=False,
                phase=SupervisorPhase.FAILED,
                message="",
                error=f"control socket communication failed: {exc}",
            )

    data = b"".join(chunks).split(b"\n", 1)[0]
    if not data:
        return ControlResponse(
            ok=False,
            phase=SupervisorPhase.FAILED,
            message="",
            error="empty response from supervisor control socket",
        )
    return ControlResponse.from_dict(json.loads(data.decode("utf-8")))


def _format_duration_since(iso_ts: str | None) -> str:
    if not iso_ts:
        return "-"
    try:
        dt = datetime.fromisoformat(iso_ts)
        delta = max(0, int((datetime.now(dt.tzinfo) - dt).total_seconds()))
    except ValueError:
        return "-"
    mins, secs = divmod(delta, 60)
    hrs, mins = divmod(mins, 60)
    if hrs:
        return f"{hrs}h{mins:02d}m{secs:02d}s"
    if mins:
        return f"{mins}m{secs:02d}s"
    return f"{secs}s"


def _print_human_status(status: dict[str, Any]) -> None:
    phase = str(status.get("phase", "stopped"))
    uptime = _format_duration_since(status.get("started_at")) if phase in ("starting", "running", "degraded") else "-"
    domains = status.get("domains", {})
    mot = domains.get("motion", {})
    cam = domains.get("cameras", {})
    ros = status.get("ros_env", {})
    topo = status.get("cpu_topology", {})

    print(f"Session:  {status.get('session_id')}  (phase={phase}, mode={status.get('mode')}, uptime={uptime})")
    if status.get("stop_reason"):
        print(f"Reason:   {status.get('stop_reason')}")
    print(
        f"Domains:  motion={mot.get('health')} ({mot.get('running_count', 0)}/{mot.get('enabled_count', 0)})  "
        f"cameras={cam.get('health')} ({cam.get('running_count', 0)}/{cam.get('enabled_count', 0)})"
    )
    print(
        f"ROS 2:    control_domain={ros.get('control_domain_id')} ({ros.get('control_rmw')})  "
        f"camera_domain={ros.get('camera_domain_id')} ({ros.get('camera_rmw')})"
    )
    print(
        f"CPU pin:  active={topo.get('active')}  marvin_rt={topo.get('marvin_rt_cpu')}  "
        f"support={topo.get('support_cpus')}  media={topo.get('media_cpus')}"
    )
    print(f"Logs:     {status.get('log_dir')}")
    print("")
    print(f"{'COMPONENT':<33} {'DOMAIN':<8} {'STATE':<9} {'PID':<7} {'PGID':<7} {'RESTARTS':<8} {'UPTIME':<8} DETAIL")
    for cid, comp in status.get("components", {}).items():
        kind = str(comp.get("kind", "-"))
        guard = comp.get("guard") or {}
        pid_s = str(guard["pid"]) if "pid" in guard and kind in ("running", "stopping", "orphaned") else "-"
        pgid_s = str(guard["pgid"]) if "pgid" in guard and kind in ("running", "stopping", "orphaned") else "-"
        up_s = _format_duration_since(comp.get("started_at")) if kind == "running" else "-"
        subs = comp.get("subprocesses") or []
        if kind == "disabled":
            detail = str(comp.get("disabled_reason") or "disabled")
        elif comp.get("error"):
            detail = f"{comp['error']} ({comp.get('log_relpath')})"
        elif any(s.get("role") in ("reader", "writer") for s in subs):
            roles = " ".join(f"{s['role']}={s['pid']}" for s in subs if s.get("role") in ("reader", "writer"))
            detail = f"{roles} ({comp.get('log_relpath')})"
        else:
            detail = str(comp.get("log_relpath", ""))
        print(
            f"{cid:<33} {str(comp.get('domain', '')):<8} {kind:<9} "
            f"{pid_s:<7} {pgid_s:<7} {int(comp.get('restarts', 0)):<8} {up_s:<8} {detail}"
        )


def cli_status(project_root: Path, *, as_json: bool) -> int:
    manifest_path = resolve_active_manifest_path(project_root)
    if manifest_path is None:
        if as_json:
            print(json.dumps({"phase": "stopped", "session_id": None, "message": "no session found"}))
        else:
            print(f"[{_cli_tag()}] 尚未找到运行记录 (stopped)。")
        return 3

    manifest_dict = load_manifest_dict(manifest_path)
    lock_file = Path(str(manifest_dict.get("lock_file", DEFAULT_LOCK_FILE)))
    lock_held = probe_lock_held(lock_file)

    if lock_held:
        resp = send_control_request(project_root, StatusRequest(), socket_timeout_sec=3.0)
        if resp.ok and resp.manifest_dict is not None:
            effective = resp.manifest_dict
        else:
            effective = derive_effective_status(manifest_dict, lock_held=probe_lock_held(lock_file))
    else:
        effective = derive_effective_status(manifest_dict, lock_held=False)

    if as_json:
        print(json.dumps(effective, ensure_ascii=False, indent=2))
    else:
        _print_human_status(effective)

    phase = str(effective.get("phase", "stopped"))
    if phase == "running":
        return 0
    if phase in ("starting", "degraded", "failed"):
        return 1
    return 3


def cli_stop(project_root: Path, *, timeout_sec: float, as_json: bool, lock_override: Path | None = None) -> int:
    manifest_path = resolve_active_manifest_path(project_root)
    lock_path = lock_override or DEFAULT_LOCK_FILE
    if manifest_path is not None:
        try:
            raw = load_manifest_dict(manifest_path)
            lock_path = Path(str(raw.get("lock_file", lock_path)))
        except (OSError, ValueError):
            raw = {}
    else:
        raw = {}

    if probe_lock_held(lock_path):
        resp = send_control_request(
            project_root,
            StopSupervisorRequest(timeout_sec=timeout_sec),
            socket_timeout_sec=max(5.0, timeout_sec + 5.0),
        )
        if not resp.ok and raw.get("supervisor"):
            sup_ident = ProcIdentity.from_dict(raw["supervisor"])
            terminate_process_group(sup_ident, grace_sec=min(5.0, timeout_sec))

        deadline = time.monotonic() + max(1.0, timeout_sec)
        while time.monotonic() < deadline and probe_lock_held(lock_path):
            time.sleep(0.03)

        if raw.get("mode") == "daemon" and isinstance(raw.get("launcher"), dict):
            try:
                launcher_ident = ProcIdentity.from_dict(raw["launcher"])
                wait_end = time.monotonic() + 0.5
                while time.monotonic() < wait_end and is_same_live_process(launcher_ident):
                    time.sleep(0.02)
                if is_same_live_process(launcher_ident):
                    os.kill(launcher_ident.pid, signal.SIGTERM)
            except (KeyError, TypeError, ValueError, OSError):
                pass

        ok = not probe_lock_held(lock_path)
        if as_json:
            print(json.dumps({"ok": ok, "phase": "stopped" if ok else "stopping", "message": resp.message or "stopped"}))
        elif ok:
            print(f"[{_cli_tag()}] 已安全停止硬件进程组。")
        else:
            print(f"[{_cli_tag()} ERR] 停止等待超时，锁仍被占用。", file=sys.stderr)
        return 0 if ok else 1

    try:
        lock = acquire_or_adopt_hardware_lock(lock_path)
    except LockBusyError:
        return cli_stop(project_root, timeout_sec=timeout_sec, as_json=as_json, lock_override=lock_path)
    try:
        reaped = reconcile_previous_session(project_root, grace_sec=min(3.0, timeout_sec))
    finally:
        lock.close()

    if as_json:
        print(json.dumps({"ok": True, "phase": "stopped", "reaped_orphans": reaped}))
    elif reaped:
        print(f"[{_cli_tag()}] 已清理遗留进程组: {', '.join(reaped)}")
    else:
        print(f"[{_cli_tag()}] 当前无运行中的 HC_X1 实例。")
    return 0


def cli_restart_cameras(project_root: Path, *, timeout_sec: float, as_json: bool) -> int:
    resp = send_control_request(
        project_root,
        RestartDomainRequest(domain="cameras", timeout_sec=timeout_sec),
        socket_timeout_sec=max(5.0, timeout_sec + 5.0),
    )
    if as_json:
        print(json.dumps(resp.to_dict(), ensure_ascii=False, indent=2))
    elif resp.ok:
        print(f"[{_cli_tag()}] 相机故障域重启完成: {resp.message}")
    else:
        print(f"[{_cli_tag()} ERR] 相机故障域重启失败: {resp.error}", file=sys.stderr)
    return 0 if resp.ok else 1


def cli_logs(
    project_root: Path,
    target: str | None,
    *,
    follow: bool,
    lines: int,
    list_only: bool,
    session_id: str | None,
) -> int:
    manifest_path = resolve_active_manifest_path(project_root, session_id=session_id)
    if manifest_path is None:
        print(f"[{_cli_tag()} ERR] 未找到会话日志清单 (manifest.json)。", file=sys.stderr)
        return 1
    raw = load_manifest_dict(manifest_path)
    log_dir = Path(str(raw["log_dir"]))
    components: dict[str, Any] = raw.get("components", {})

    if list_only:
        sup_log = log_dir / "supervisor.log"
        sup_size = sup_log.stat().st_size if sup_log.is_file() else 0
        print(f"{'TARGET':<33} {'DOMAIN':<10} {'STATE':<10} {'BYTES':<10} PATH")
        print(f"{'supervisor':<33} {'system':<10} {str(raw.get('phase', '-')):<10} {sup_size:<10} {sup_log}")
        for cid, comp in components.items():
            p = log_dir / str(comp["log_relpath"])
            sz = p.stat().st_size if p.is_file() else 0
            print(f"{cid:<33} {str(comp.get('domain', '-')):<10} {str(comp.get('kind', '-')):<10} {sz:<10} {p}")
        return 0

    chosen_label = (target or "supervisor").strip()
    files: list[tuple[str, Path]] = []
    if chosen_label == "supervisor":
        files.append(("supervisor", log_dir / "supervisor.log"))
    elif chosen_label in ("motion", "cameras"):
        for cid, comp in components.items():
            if comp.get("domain") == chosen_label and comp.get("enabled", True):
                files.append((cid, log_dir / str(comp["log_relpath"])))
    elif chosen_label == "all":
        files.append(("supervisor", log_dir / "supervisor.log"))
        for cid, comp in components.items():
            if comp.get("enabled", True):
                files.append((cid, log_dir / str(comp["log_relpath"])))
    elif chosen_label in components:
        files.append((chosen_label, log_dir / str(components[chosen_label]["log_relpath"])))
    else:
        valid = ", ".join(["supervisor", "motion", "cameras", "all", *components.keys()])
        print(f"[{_cli_tag()} ERR] 未知日志目标 {chosen_label!r}；可选: {valid}", file=sys.stderr)
        return 2

    existing = [(name, p) for name, p in files if p.is_file()] or files
    if follow:
        for _name, p in existing:
            p.parent.mkdir(parents=True, exist_ok=True)
            if not p.exists():
                p.write_bytes(b"")
        os.execvp("tail", ["tail", "-n", str(lines), "-f", *(str(p) for _, p in existing)])

    multi = len(existing) > 1
    for idx, (name, path) in enumerate(existing):
        if multi:
            if idx > 0:
                print("")
            print(f"==> {name} ({path}) <==")
        if not path.is_file():
            print("(日志文件尚未生成)")
            continue
        for line in path.read_text(encoding="utf-8", errors="replace").splitlines()[-lines:]:
            print(line)
    return 0


def build_run_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="hc_x1.supervisor run")
    p.add_argument("--mode", choices=("foreground", "daemon", "_daemon_worker"), default="foreground")
    p.add_argument("--launcher-pid", type=int, default=None)
    p.add_argument("--user-arg", action="append", default=[])
    p.add_argument("--lock-fd", type=int, default=None)
    p.add_argument("--ready-fd", type=int, default=None)
    p.add_argument("--lock-file", type=Path, default=DEFAULT_LOCK_FILE)
    p.add_argument("--project-root", type=Path, required=True)
    p.add_argument("--log-dir", type=Path, required=True)
    p.add_argument("--session-id", type=str, default=None)
    p.add_argument("--startup-timeout", type=float, default=None)
    p.add_argument("--hardware-config", type=Path, default=Path("hardware.yaml"))
    p.add_argument("--smoother-script", type=Path, default=None)
    p.add_argument("--config", dest="python_smoother_config", type=str, default="")
    p.add_argument("--relay-script", type=Path, default=None)
    p.add_argument("--upper-body-script", type=Path, default=None)
    p.add_argument("--upper-body-arg", action="append", default=[])
    p.add_argument("--enable-chassis", type=parse_bool, default=True)
    p.add_argument("--chassis-control", type=parse_bool, default=True)
    p.add_argument("--enable-hands", type=parse_bool, default=True)
    p.add_argument("--hands-control", type=parse_bool, default=True)
    p.add_argument("--enable-camera", type=parse_bool, default=True)
    p.add_argument("--enable-head-camera", type=parse_bool, default=True)
    p.add_argument("--enable-wrist-cameras", type=parse_bool, default=True)
    p.add_argument("--robot-profile", choices=("x1", "x1l"), default=None)
    p.add_argument("--enable-d405", type=parse_bool, default=False)
    p.add_argument("--d405-left", type=parse_bool, default=True)
    p.add_argument("--d405-right", type=parse_bool, default=True)
    p.add_argument("--enable-gpio-estop", type=parse_bool, default=False)
    p.add_argument("--custom-plan-json", type=Path, default=None)
    return p


def _snapshot_env_metadata(
    project_root: Path,
    env: dict[str, str],
    *,
    default_cyclone: bool,
    robot_profile: Literal["x1", "x1l"] = "x1",
) -> tuple[RosEnvSnapshot, CpuTopologySnapshot]:
    if robot_profile == "x1":
        ctrl_domain = int(env.get("ROS_DOMAIN_ID", "13"))
        ctrl_rmw = env.get("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
        cam_domain = ctrl_domain
        cam_rmw = ctrl_rmw
        cyclone = None
    else:
        ctrl_domain = int(env.get("ROS_DOMAIN_ID", "0"))
        ctrl_rmw = env.get("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
        cam_domain = int(env.get("HC_X1L_CAMERA_DOMAIN_ID", "21"))
        cam_rmw = "rmw_cyclonedds_cpp"
        cyclone = env.get("HC_X1L_CYCLONEDDS_URI") or (
            f"file://{project_root}/src/hc_tj/hc_tj_camera_bridge/config/cyclonedds_domain21.xml"
            if default_cyclone
            else None
        )
    ros_env = RosEnvSnapshot(
        control_domain_id=ctrl_domain,
        control_rmw=ctrl_rmw,
        camera_domain_id=cam_domain,
        camera_rmw=cam_rmw,
        fastrtps_profiles_file=env.get("FASTRTPS_DEFAULT_PROFILES_FILE") or None,
        cyclonedds_uri=cyclone,
    )
    cpu_topology = CpuTopologySnapshot(
        active=env.get("HC_TOPOLOGY_ACTIVE", "0") == "1",
        source=env.get("HC_CPU_TOPOLOGY_RESOLVED", "builtin"),
        marvin_rt_cpu=env.get("HC_MARVIN_RT_CPU", "4"),
        support_cpus=env.get("HC_X1_SUPPORT_CPUS", "5-6"),
        media_cpus=env.get("HC_X1_MEDIA_CPUS", "8-11"),
        marvin_nice=int(env.get("HC_MARVIN_NICE", "-15")),
        camera_nice=int(env.get("HC_X1_CAMERA_NICE", "-3")),
    )
    return ros_env, cpu_topology


def plan_from_run_args(args: argparse.Namespace, env: dict[str, str]) -> LaunchPlan:
    project_root = args.project_root.resolve()
    log_dir = args.log_dir.resolve()
    raw_session = args.session_id or (
        log_dir.name if log_dir.name.startswith("session_") else f"session_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    )
    session_id = SessionId(raw_session)
    effective_mode: Literal["foreground", "daemon"] = "foreground" if args.mode == "foreground" else "daemon"
    launcher_ident = read_proc_identity(args.launcher_pid) if args.launcher_pid is not None else None
    timeout_sec = (
        args.startup_timeout
        if args.startup_timeout is not None
        else float(env.get("HC_X1_STARTUP_TIMEOUT_SEC", "60"))
    )

    if args.custom_plan_json is not None:
        custom = json.loads(args.custom_plan_json.read_text(encoding="utf-8"))
        specs = {
            ComponentId(str(item["component_id"])): ComponentSpec.from_dict(item)
            for item in custom["specs"]
        }
        custom_chk = (
            tuple(str(x) for x in custom["startup_check_argv"])
            if "startup_check_argv" in custom and custom["startup_check_argv"] is not None
            else ()
        )
        ros_env, cpu_topology = _snapshot_env_metadata(project_root, env, default_cyclone=False)
        return LaunchPlan(
            mode=effective_mode,
            project_root=project_root,
            session_id=session_id,
            log_dir=log_dir,
            lock_file=args.lock_file,
            control_socket=make_control_socket_path(session_id),
            startup_timeout_sec=timeout_sec,
            hardware_config=args.hardware_config,
            python_smoother_config=Path(args.python_smoother_config) if args.python_smoother_config else None,
            normalized_upper_args=tuple(args.upper_body_arg),
            launch_flags=dict(custom.get("launch_flags", {})),
            ros_env=ros_env,
            cpu_topology=cpu_topology,
            specs=specs,
            custom_startup_check_argv=custom_chk,
            clean_cam_shm_offsets=bool(custom.get("clean_cam_shm_offsets", False)),
            launcher=launcher_ident,
        )

    resolved_profile = resolve_robot_profile(args.hardware_config, env, getattr(args, "robot_profile", None))
    ros_env, cpu_topology = _snapshot_env_metadata(
        project_root, env, default_cyclone=(resolved_profile == "x1l"), robot_profile=resolved_profile
    )
    normalized_upper = tuple(
        a for a in args.upper_body_arg if not a.lower().startswith("hardware_config:=")
    )
    py_smoother = Path(args.python_smoother_config).resolve() if args.python_smoother_config else None
    smoother_script = (args.smoother_script or (project_root / "hc_x1" / "joint_command_smoother.py")).resolve()
    relay_script = (args.relay_script or (project_root / "hc_x1" / "camera_domain_relay.py")).resolve()
    upper_script = (args.upper_body_script or (project_root / "src" / "hc_tj" / "run_hc_tj.sh")).resolve()

    upper_kv = dict(a.split(":=", 1) for a in normalized_upper if ":=" in a)
    launch_flags = {
        "profile": resolved_profile,
        "arms": parse_bool(upper_kv.get("arms", "true")),
        "arms_control": parse_bool(upper_kv.get("arms_control", "true")),
        "left_arm_control": parse_bool(upper_kv.get("left_arm_control", "true")),
        "right_arm_control": parse_bool(upper_kv.get("right_arm_control", "true")),
        "waist": parse_bool(upper_kv.get("waist", "true")),
        "waist_control": parse_bool(upper_kv.get("waist_control", "true")),
        "chassis": args.enable_chassis,
        "chassis_control": args.chassis_control,
        "hands": args.enable_hands,
        "hands_control": args.hands_control,
        "camera": args.enable_camera,
        "head_camera": args.enable_head_camera,
        "wrist_cameras": args.enable_wrist_cameras,
        "d405": args.enable_d405,
        "gpio_estop": args.enable_gpio_estop,
        "python_smoother": py_smoother is not None,
    }

    specs = build_hc_x1_specs(
        project_root=project_root,
        hardware_config=args.hardware_config.resolve(),
        python_smoother_config=py_smoother,
        smoother_script=smoother_script,
        relay_script=relay_script,
        upper_body_script=upper_script,
        normalized_upper_args=normalized_upper,
        enable_chassis=args.enable_chassis,
        chassis_control=args.chassis_control,
        enable_hands=args.enable_hands,
        hands_control=args.hands_control,
        enable_camera=args.enable_camera,
        enable_head_camera=args.enable_head_camera,
        enable_wrist_cameras=args.enable_wrist_cameras,
        enable_gpio_estop=args.enable_gpio_estop,
        ros_env=ros_env,
        cpu_topology=cpu_topology,
        env=env,
        robot_profile=resolved_profile,
        enable_d405=args.enable_d405,
        d405_left=args.d405_left,
        d405_right=args.d405_right,
    )

    return LaunchPlan(
        mode=effective_mode,
        project_root=project_root,
        session_id=session_id,
        log_dir=log_dir,
        lock_file=args.lock_file,
        control_socket=make_control_socket_path(session_id),
        startup_timeout_sec=timeout_sec,
        hardware_config=args.hardware_config.resolve(),
        python_smoother_config=py_smoother,
        normalized_upper_args=normalized_upper,
        launch_flags=launch_flags,
        ros_env=ros_env,
        cpu_topology=cpu_topology,
        specs=specs,
        launcher=launcher_ident,
    )
