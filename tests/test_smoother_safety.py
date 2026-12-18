"""Drive the subscribed callbacks and timer with a fake clock and no ROS context."""

from array import array
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from hc_x1.command_smoothing import JointTrajectorySmoother, SmoothingLimits


@pytest.mark.parametrize("feedback", [{}, {"b": float("nan")}, {"b": float("inf")}])
def test_no_target_fallback_when_an_axis_lacks_feedback(feedback):
    smoother = JointTrajectorySmoother(SmoothingLimits())
    with pytest.raises(ValueError):
        smoother.reset(["b"], [1.0], feedback=feedback)
    smoother.reset(["a"], [0.0])
    with pytest.raises(ValueError):
        smoother.step(["a", "b"], [1.0, 1.0], 0.01, feedback={"a": 0.0, **feedback})
    assert "b" not in smoother.positions
    with pytest.raises(ValueError):
        smoother.step(["a"], [1.0], 0.01, feedback={})
    assert smoother.positions == {"a": 0.0}


@pytest.fixture()
def unarmed(monkeypatch):
    pytest.importorskip("rclpy")
    from builtin_interfaces.msg import Time
    from hc_x1 import joint_command_smoother as module

    callbacks = {}
    sent = []
    clock = SimpleNamespace(t=0.0)
    monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=lambda: clock.t))
    # Replace ROS operations before running the production constructor. No
    # rclpy.init(), executor, DDS participant, device or real timer is involved.
    monkeypatch.setattr(module.Node, "__init__", lambda *args: None)
    monkeypatch.setattr(module.Node, "create_publisher", lambda *args: SimpleNamespace(publish=sent.append))
    monkeypatch.setattr(module.Node, "create_subscription",
                        lambda _, kind, topic, cb, qos: callbacks.update({topic: cb}))
    monkeypatch.setattr(module.Node, "create_timer", lambda _, period, cb: cb)
    monkeypatch.setattr(module.Node, "get_logger", lambda _: Mock())
    monkeypatch.setattr(module.Node, "get_clock", lambda _: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=Time, nanoseconds=int((100 + clock.t) * 1e9))))
    monkeypatch.setattr(module.JointCommandSmootherNode, "_foreign_output_publishers", lambda _: [])

    node = module.JointCommandSmootherNode(module.default_config())

    def receive(topic, positions, names, stamp=0):
        if isinstance(positions, (float, int)):
            positions = [positions]
        msg = module.JointState(name=list(names), position=array("d", positions))
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(int(stamp * 1e9), 10**9)
        callbacks[topic](msg)

    def tick(t):
        clock.t = t
        node.timer()

    def ready(enabled):
        callbacks[node.hardware_ready_topic](module.Bool(data=enabled))

    def action(q=1.0, names=("Joint1_R",), stamp=0):
        receive(node.input_topic, q, names, stamp)

    def feedback(q=0.0, names=("Joint1_R",), stamp=0):
        receive(node.feedback_topic, q, names, stamp)

    ready(True)
    return SimpleNamespace(
        clock=clock, tick=tick, sent=sent, node=node, ready=ready, action=action, feedback=feedback,
        stop=lambda value: callbacks[node.emergency_stop_topic](module.Bool(data=value)),
        enable=lambda value: callbacks["/control/hardware/enabled"](module.Bool(data=value)),
    )


@pytest.fixture()
def rig(unarmed):
    unarmed.enable(True)
    return unarmed


def test_explicit_enable_required_on_startup_and_after_disable(unarmed):
    rig = unarmed
    rig.feedback()
    rig.action()
    rig.tick(0.01)
    assert not rig.sent
    rig.enable(True)
    rig.action()
    rig.feedback()
    rig.tick(0.02)
    assert not rig.sent
    rig.action()
    rig.tick(0.03)
    assert len(rig.sent) == 1
    rig.enable(False)
    rig.feedback()
    rig.action()
    rig.tick(0.04)
    rig.enable(True)
    rig.tick(0.05)
    assert len(rig.sent) == 1


def test_feedback_after_unarmed_target_cannot_replay_it(rig):
    rig.action()
    rig.feedback(0.25)
    rig.tick(0.01)
    assert not rig.sent
    rig.action()
    rig.tick(0.02)
    assert rig.sent[-1].position[0] == pytest.approx(0.2512)


def test_no_motion_during_short_gap_stop_requires_fresh_feedback_then_target(rig):
    rig.feedback()
    rig.action()
    for tick in range(1, 36):
        rig.tick(tick / 100)
    assert len(rig.sent) == 35
    assert rig.sent[14].position[0] == pytest.approx(0.144)
    assert all(m.position == rig.sent[14].position for m in rig.sent[15:])
    assert rig.node.smoother.velocities == {"Joint1_R": 0.0}
    rig.tick(0.36)
    assert not rig.node.active and not rig.node.target_names and not rig.node.smoother.positions
    rig.action()
    rig.tick(0.37)
    rig.feedback(-0.3)
    rig.tick(0.38)
    assert len(rig.sent) == 35
    rig.action()
    rig.tick(0.39)
    assert rig.sent[-1].position[0] == pytest.approx(-0.2988)


@pytest.mark.parametrize("tick_before_new_feedback", [False, True])
def test_expired_feedback_invalidates_active_commands_even_between_ticks(rig, tick_before_new_feedback):
    rig.feedback()
    rig.action()
    rig.tick(0.01)
    for ms in (100, 200, 300, 400, 490):
        rig.clock.t = ms / 1000
        rig.action()
        rig.tick(rig.clock.t)
    count = len(rig.sent)
    rig.clock.t = 0.51
    if tick_before_new_feedback:
        rig.tick(0.51)
    rig.feedback(-0.4)
    rig.tick(0.52)
    assert len(rig.sent) == count
    rig.action()
    rig.tick(0.53)
    assert rig.sent[-1].position[0] == pytest.approx(-0.3988)


def test_long_scheduler_stall_cannot_be_hidden_by_new_target(rig):
    rig.feedback()
    rig.action()
    rig.tick(0.01)
    rig.clock.t = 1.0
    rig.action()
    rig.tick(1.01)
    rig.feedback(-0.2)
    rig.tick(1.02)
    assert len(rig.sent) == 1
    rig.action()
    rig.tick(1.03)
    assert rig.sent[-1].position[0] == pytest.approx(-0.1988)


@pytest.mark.parametrize("names,values", [
    (["Joint1_L"], [0.0]),
    (["Joint1_R"], [float("nan")]),
    (["Joint1_R", "Joint1_R"], [0.0, 0.1]),
    (["Joint1_R"], []),
    ([], []),
])
def test_invalid_or_missing_active_feedback_drops_command_immediately(rig, names, values):
    rig.feedback()
    rig.action()
    rig.tick(0.01)
    rig.feedback(values, names)
    rig.tick(0.02)
    rig.action()
    rig.feedback()
    rig.tick(0.03)
    assert len(rig.sent) == 1


def test_new_axis_must_have_its_own_feedback(rig):
    rig.feedback()
    rig.action([0.2, 0.3], ["Joint1_R", "Joint1_L"])
    rig.tick(0.01)
    assert not rig.sent
    rig.feedback([0.1, -0.1], ["Joint1_R", "Joint1_L"])
    rig.tick(0.02)
    assert not rig.sent


@pytest.mark.parametrize("enable_first", [True, False])
def test_emergency_stop_is_latched_across_ready_edges(rig, enable_first):
    rig.feedback()
    rig.action()
    rig.tick(0.01)
    rig.stop(True)
    rig.ready(False)
    rig.ready(True)
    rig.feedback()
    rig.action()
    rig.tick(0.02)
    if enable_first:
        rig.enable(True)
    else:
        rig.stop(False)
    rig.feedback()
    rig.action()
    rig.tick(0.025)
    if enable_first:
        rig.stop(False)
    else:
        rig.enable(True)
    rig.action()
    rig.feedback(-0.2)
    rig.tick(0.03)
    assert len(rig.sent) == 1
    rig.action()
    rig.tick(0.04)
    assert rig.sent[-1].position[0] == pytest.approx(-0.1988)


@pytest.mark.parametrize("stamp", [99.0, 101.0])
def test_republished_stale_or_future_feedback_is_not_fresh(rig, stamp):
    rig.feedback(stamp=stamp)
    rig.action()
    rig.tick(0.01)
    assert not rig.sent


def test_feedback_sample_latency_counts_towards_timeout(rig):
    rig.clock.t = 0.49
    rig.feedback(stamp=100.01)
    rig.action()
    rig.tick(0.50)
    rig.tick(0.52)
    assert len(rig.sent) == 1


def test_stamped_frames_queued_before_rearm_cannot_start_motion(rig):
    rig.clock.t = 0.05
    rig.enable(False)
    rig.enable(True)
    rig.feedback(stamp=100.04)
    rig.action(stamp=100.05)
    rig.tick(0.06)
    rig.feedback(stamp=100.06)
    rig.action(stamp=100.04)
    rig.tick(0.07)
    assert not rig.sent
    rig.action(stamp=100.07)
    rig.tick(0.08)
    assert len(rig.sent) == 1


def test_delayed_command_does_not_renew_motion(rig):
    rig.feedback()
    rig.clock.t = 0.2
    rig.action(stamp=100.01)
    rig.tick(0.21)
    assert not rig.sent


def test_delayed_command_cannot_undo_a_newer_mask(rig):
    rig.feedback()
    rig.tick(0.04)
    rig.action(float("nan"), stamp=100.04)
    rig.action(stamp=100.03)
    rig.tick(0.05)
    assert not rig.sent


def test_delayed_command_cannot_use_feedback_from_a_later_added_joint(rig):
    rig.feedback()
    rig.tick(0.04)
    names = ["Joint1_R", "Joint1_L"]
    rig.feedback([0.0, 0.0], names)
    rig.action([0.2, 0.2], names, stamp=100.03)
    rig.tick(0.05)
    assert not rig.sent
    rig.action([0.2, 0.2], names, stamp=100.05)
    rig.tick(0.06)
    assert rig.sent[-1].name == names


def test_resume_after_hold_starts_at_zero_speed(rig):
    rig.feedback()
    rig.action()
    for tick in range(1, 19):
        rig.tick(tick / 100)
    held = rig.sent[-1].position[0]
    rig.action()
    rig.tick(0.19)
    assert rig.sent[-1].position[0] == pytest.approx(held + 0.0012)


def test_homing_requires_post_ready_feedback_and_new_command(rig):
    rig.feedback()
    rig.action()
    rig.ready(False)
    rig.feedback()
    rig.ready(True)
    rig.action()
    rig.feedback(-0.2)
    rig.tick(0.01)
    assert not rig.sent
    rig.action()
    rig.ready(True)  # periodic status must not reset an already armed stream
    rig.tick(0.02)
    assert rig.sent[-1].position[0] == pytest.approx(-0.1988)


def test_competing_publisher_release_cannot_replay_goals(rig):
    rig.feedback()
    rig.action()
    rig.node.foreign_output_publishers = ["other"]
    rig.tick(0.01)
    rig.feedback()
    rig.action()
    rig.node.foreign_output_publishers = []
    rig.tick(0.02)
    assert not rig.sent
    rig.feedback()
    rig.action()
    rig.tick(0.03)
    assert len(rig.sent) == 1


@pytest.mark.parametrize("waist", [
    ["leg_1", "leg_2", "zhi"],
    ["JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"],
])
def test_arm_only_and_waist_reentry_use_live_axes_only(rig, waist):
    arms = [f"Joint{i}_{side}" for side in "RL" for i in range(1, 8)]
    names = arms + waist
    rig.feedback([0.0] * len(arms), arms)
    arm_only = [0.5] * len(arms) + [float("nan")] * len(waist)
    rig.action(arm_only, names)
    rig.tick(0.01)
    assert rig.sent[-1].name == arms
    rig.feedback([0.0] * len(names), names)
    rig.action([0.5] * len(names), names)
    rig.tick(0.02)
    assert rig.sent[-1].name == names
    # Multiple targets may arrive before the next smoothing timer callback.
    rig.action(arm_only, names)
    rig.feedback([0.0] * len(arms) + [-0.2] * len(waist), names)
    rig.action([0.5] * len(names), names)
    rig.tick(0.03)
    assert list(rig.sent[-1].position[-len(waist):]) == pytest.approx([-0.1988] * len(waist))
    rig.action([float("nan")] * len(arms) + [0.2] * len(waist), names)
    rig.tick(0.04)
    assert rig.sent[-1].name == waist


def test_masked_virtual_and_read_only_joints_never_resume_old_output(rig):
    rig.node.disabled_joint_names.add("Joint1_L")
    rig.feedback()
    names = ["Joint1_R", "Joint1_L", "R_ban", "L_ban", "head_1", "head_2"]
    rig.action([0.5, 0.6, 0.7, 0.8, float("nan"), float("nan")], names)
    rig.tick(0.01)
    assert rig.sent[-1].name == ["Joint1_R"]
    rig.action([float("nan")] * len(names), names)
    rig.tick(0.02)
    assert not rig.node.active and not rig.node.smoother.positions
    rig.feedback(-0.4)
    rig.action()
    rig.tick(0.03)
    assert rig.sent[-1].position[0] == pytest.approx(-0.3988)
