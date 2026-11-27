import math
import unittest

from hc_x1.command_smoothing import (
    JointTrajectorySmoother,
    SmoothingLimits,
    command_stream_state,
    disabled_joints_for_launch,
)


def test_command_stream_gap_holds_before_hard_stop():
    assert command_stream_state(0.10, 0.15, 0.35) == "fresh"
    assert command_stream_state(0.20, 0.15, 0.35) == "hold"
    assert command_stream_state(0.35, 0.15, 0.35) == "hold"
    assert command_stream_state(0.36, 0.15, 0.35) == "stop"


def test_read_only_launch_groups_are_excluded_from_smoothing():
    groups = {
        "left_arm": ["L1", "L2"],
        "right_arm": ["R1", "R2"],
        "waist": ["W1"],
    }
    assert disabled_joints_for_launch(
        ["left_arm_control:=false", "waist_control:=false"], groups
    ) == {"L1", "L2", "W1"}
    assert disabled_joints_for_launch(
        ["arms_control:=false", "left_arm_control:=true"], groups
    ) == {"L1", "L2", "R1", "R2"}
    assert disabled_joints_for_launch(
        ["left_arm_control:=false", "left_arm_control:=true"], groups
    ) == set()


class JointTrajectorySmootherTests(unittest.TestCase):
    def setUp(self):
        self.limits = SmoothingLimits()
        self.smoother = JointTrajectorySmoother(self.limits)

    def test_low_latency_defaults_remain_acceleration_bounded(self):
        defaults = SmoothingLimits()
        self.assertEqual(defaults.time_constant, 0.04)
        self.assertEqual(defaults.max_acceleration, 12.0)

    def test_reset_starts_from_feedback_without_command_jump(self):
        self.assertEqual(
            self.smoother.reset(["joint"], [1.0], feedback={"joint": 0.25}),
            [0.25],
        )
        positions, velocities = self.smoother.step(["joint"], [1.0], 0.01)
        self.assertAlmostEqual(velocities[0], 0.12)
        self.assertAlmostEqual(positions[0], 0.2512)

    def test_velocity_and_acceleration_are_bounded(self):
        self.smoother.reset(["joint"], [2.0], feedback={"joint": 0.0})
        last_velocity = 0.0
        for _ in range(500):
            positions, velocities = self.smoother.step(["joint"], [2.0], 0.01)
            self.assertLessEqual(abs(velocities[0]), self.limits.max_velocity + 1e-12)
            self.assertLessEqual(
                abs(velocities[0] - last_velocity),
                self.limits.max_acceleration * 0.01 + 1e-12,
            )
            last_velocity = velocities[0]
        # The active robot holds within the stationary deadband without a final snap.
        self.assertLessEqual(abs(positions[0] - 2.0), self.limits.deadband)

    def test_deadband_holds_stationary_output(self):
        self.smoother.reset(["joint"], [0.0], feedback={"joint": 0.0})
        positions, velocities = self.smoother.step(["joint"], [0.0001], 0.01)
        self.assertEqual(positions, [0.0])
        self.assertEqual(velocities, [0.0])

    def test_reinitialize_from_feedback_discards_old_trajectory(self):
        # Move smoother towards an old target
        self.smoother.reset(['j1', 'j2'], [1.0, 1.0], feedback={'j1': 0.0, 'j2': 0.0})
        self.smoother.step(['j1', 'j2'], [1.0, 1.0], 0.02)
        self.assertGreater(self.smoother.positions['j1'], 0.0)

        # Reinitialize with fresh post-homing feedback
        new_feedback = {'j1': -0.5, 'j2': 0.3}
        output = self.smoother.reset(['j1', 'j2'], [-0.5, 0.3], feedback=new_feedback)
        self.assertEqual(output, [-0.5, 0.3])
        self.assertEqual(self.smoother.positions, {'j1': -0.5, 'j2': 0.3})
        self.assertEqual(self.smoother.velocities, {'j1': 0.0, 'j2': 0.0})

        # Next step towards a new target starts smoothly from new feedback without jump
        pos, vel = self.smoother.step(['j1', 'j2'], [-0.4, 0.4], 0.01)
        self.assertAlmostEqual(pos[0], -0.5 + vel[0] * 0.01)
        self.assertAlmostEqual(pos[1], 0.3 + vel[1] * 0.01)

    def test_feedback_divergence_detection_does_not_reset_active_trajectory(self):
        self.smoother.reset(
            ["stable", "lagging"],
            [1.0, 1.0],
            feedback={"stable": 0.0, "lagging": 0.0},
        )
        self.smoother.step(["stable", "lagging"], [1.0, 1.0], 0.02)
        stable_position = self.smoother.positions["stable"]
        stable_velocity = self.smoother.velocities["stable"]

        changed = self.smoother.divergent_joints(
            ["stable", "lagging"],
            {"stable": stable_position, "lagging": -1.0},
            0.5,
        )

        self.assertEqual(changed, ["lagging"])
        self.assertEqual(self.smoother.positions["stable"], stable_position)
        self.assertEqual(self.smoother.velocities["stable"], stable_velocity)
        self.assertEqual(self.smoother.positions["lagging"], stable_position)
        self.assertEqual(self.smoother.velocities["lagging"], stable_velocity)

    def test_invalid_inputs_are_rejected(self):
        with self.assertRaisesRegex(ValueError, "equal length"):
            self.smoother.step(["a"], [], 0.01)
        with self.assertRaisesRegex(ValueError, "finite"):
            self.smoother.step(["a"], [math.nan], 0.01)


if __name__ == "__main__":
    unittest.main()
