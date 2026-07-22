import time
import unittest

from robot_pipeline import (
    CMD_VEL_TIMEOUT,
    FRESH_MODE_INTERPOLATION,
    FRESH_MODE_LATEST,
    RobotConnection,
    RobotPipeline,
)


class FakeRobot:
    def __init__(self):
        self.fresh_modes = []
        self.coords_commands = []
        self.angle_commands = []
        self.stop_count = 0

    def set_fresh_mode(self, mode):
        self.fresh_modes.append(mode)
        return 1

    def send_coords(self, coords, speed, model):
        self.coords_commands.append((list(coords), speed, model))
        return 1

    def send_angles(self, angles, speed):
        self.angle_commands.append((list(angles), speed))
        return 1

    def get_angles(self):
        return [1, 2, 3, 4, 5, 6]

    def get_coords(self):
        return [100, 110, 120, 10, 20, 30]

    def stop(self):
        self.stop_count += 1
        return 1


class RobotPipelineTests(unittest.TestCase):
    def setUp(self):
        self.pipeline = RobotPipeline(RobotConnection(port="COM6"))
        self.robot = FakeRobot()

    def test_realtime_mailbox_keeps_only_latest_target(self):
        self.pipeline.send_coords([100, 0, 120, 0, 0, 0], realtime=True)
        self.pipeline.send_coords([110, 0, 120, 0, 0, 0], realtime=True)

        self.assertTrue(self.pipeline._execute_latest_motion(self.robot))

        self.assertEqual(self.robot.fresh_modes, [FRESH_MODE_LATEST])
        self.assertEqual(len(self.robot.coords_commands), 1)
        self.assertEqual(self.robot.coords_commands[0][0][0], 110)
        state = self.pipeline.snapshot()
        self.assertEqual(state["target_coords"][0], 110)
        self.assertIsNone(state["coords"])
        self.assertEqual(state["dropped_motion_commands"], 1)

    def test_one_shot_linear_uses_interpolation_fresh_mode(self):
        self.pipeline.send_coords(
            [100, 0, 120, 0, 0, 0],
            model=1,
            realtime=False,
        )

        self.pipeline._execute_latest_motion(self.robot)

        self.assertEqual(self.robot.fresh_modes, [FRESH_MODE_INTERPOLATION])
        self.assertEqual(self.robot.coords_commands[0][2], 1)

    def test_feedback_updates_measured_state(self):
        self.pipeline._poll_robot(self.robot)

        state = self.pipeline.snapshot()
        self.assertEqual(state["angles"], [1, 2, 3, 4, 5, 6])
        self.assertEqual(state["coords"], [100, 110, 120, 10, 20, 30])

    def test_stop_has_priority_and_clears_motion(self):
        self.pipeline.send_angles([0, 0, 0, 0, 0, 0], realtime=True)
        self.pipeline.enqueue_action("stop", wait=False)

        self.pipeline._drain_actions(self.robot)

        self.assertEqual(self.robot.stop_count, 1)
        self.assertFalse(self.pipeline._has_pending_motion())

    def test_feedback_rate_is_reduced_while_control_is_active(self):
        self.pipeline.send_angles([0, 0, 0, 0, 0, 0], realtime=True)
        self.assertEqual(
            self.pipeline._effective_poll_hz(self.pipeline._is_control_active()),
            5.0,
        )
        with self.pipeline._motion_lock:
            self.pipeline._last_motion_received = time.monotonic() - 1.0
        self.assertEqual(
            self.pipeline._effective_poll_hz(self.pipeline._is_control_active()),
            20.0,
        )

    def test_joint_targets_are_clamped_to_official_limits(self):
        self.pipeline.send_angles([999, 999, 999, 999, 999, 999])
        self.pipeline._execute_latest_motion(self.robot)
        self.assertEqual(
            self.robot.angle_commands[0][0],
            [168.0, 135.0, 150.0, 145.0, 160.0, 180.0],
        )

    def test_cmd_vel_requires_measured_cartesian_pose(self):
        result = self.pipeline.set_cmd_vel([10, 0, 0], [0, 0, 0])
        self.assertFalse(result["accepted"])

    def test_cmd_vel_integrates_velocity_in_pipeline(self):
        self.pipeline._poll_robot(self.robot)
        result = self.pipeline.set_cmd_vel([50, 0, 0], [0, 0, 0])
        self.assertTrue(result["accepted"])
        start_x = self.pipeline.snapshot()["coords"][0]
        with self.pipeline._cmd_vel_lock:
            step_time = self.pipeline._cmd_vel_last_received + 0.02

        sent = self.pipeline._execute_cmd_vel_step(self.robot, step_time, 0.02)

        self.assertTrue(sent)
        self.assertEqual(self.robot.fresh_modes[-1], FRESH_MODE_LATEST)
        self.assertGreater(self.robot.coords_commands[-1][0][0], start_x)
        state = self.pipeline.snapshot()
        self.assertTrue(state["cmd_vel_active"])
        self.assertGreater(state["cmd_vel_actual"][0], 0)

    def test_cmd_vel_watchdog_hard_stops_once(self):
        self.pipeline._poll_robot(self.robot)
        self.pipeline.set_cmd_vel([20, 0, 0], [0, 0, 0])
        with self.pipeline._cmd_vel_lock:
            received = self.pipeline._cmd_vel_last_received
        self.pipeline._execute_cmd_vel_step(self.robot, received + 0.02, 0.02)

        self.pipeline._execute_cmd_vel_step(
            self.robot,
            received + CMD_VEL_TIMEOUT + 0.08,
            0.02,
        )

        state = self.pipeline.snapshot()
        self.assertFalse(state["cmd_vel_active"])
        self.assertTrue(state["cmd_vel_timed_out"])
        self.assertEqual(state["cmd_vel_actual"], [0.0] * 6)
        self.assertEqual(self.robot.stop_count, 1)

        self.assertFalse(
            self.pipeline._execute_cmd_vel_step(
                self.robot,
                received + CMD_VEL_TIMEOUT + 0.1,
                0.02,
            )
        )
        self.assertEqual(self.robot.stop_count, 1)

    def test_explicit_zero_decelerates_then_stops(self):
        self.pipeline._poll_robot(self.robot)
        self.pipeline.set_cmd_vel([20, 0, 0], [0, 0, 0])
        with self.pipeline._cmd_vel_lock:
            received = self.pipeline._cmd_vel_last_received
        self.pipeline._execute_cmd_vel_step(self.robot, received + 0.02, 0.02)

        self.pipeline.set_cmd_vel([0, 0, 0], [0, 0, 0])
        self.pipeline._execute_cmd_vel_step(self.robot, received + 0.04, 0.02)

        state = self.pipeline.snapshot()
        self.assertFalse(state["cmd_vel_active"])
        self.assertFalse(state["cmd_vel_timed_out"])
        self.assertEqual(self.robot.stop_count, 1)

    def test_position_command_cancels_cmd_vel(self):
        self.pipeline._poll_robot(self.robot)
        self.pipeline.set_cmd_vel([10, 0, 0], [0, 0, 0])
        self.pipeline.send_coords([110, 0, 120, 0, 0, 0])
        self.assertFalse(self.pipeline.snapshot()["cmd_vel_active"])

    def test_delayed_zero_does_not_erase_position_mailbox(self):
        self.pipeline._poll_robot(self.robot)
        self.pipeline.set_cmd_vel([10, 0, 0], [0, 0, 0])
        self.pipeline.send_coords([110, 0, 120, 0, 0, 0])

        self.pipeline.set_cmd_vel([0, 0, 0], [0, 0, 0])

        self.assertTrue(self.pipeline._has_pending_motion())
        self.pipeline._execute_latest_motion(self.robot)
        self.assertEqual(self.robot.coords_commands[-1][0], [110.0, 0.0, 120.0, 0.0, 0.0, 0.0])

    def test_cmd_vel_reactivation_requires_new_pose_feedback(self):
        self.pipeline._poll_robot(self.robot)
        self.pipeline.set_cmd_vel([10, 0, 0], [0, 0, 0])
        with self.pipeline._cmd_vel_lock:
            received = self.pipeline._cmd_vel_last_received
        self.pipeline._execute_cmd_vel_step(
            self.robot,
            received + CMD_VEL_TIMEOUT + 0.01,
            0.02,
        )

        stale = self.pipeline.set_cmd_vel([10, 0, 0], [0, 0, 0])
        self.assertFalse(stale["accepted"])
        self.pipeline._poll_robot(self.robot, force_coords=True)
        fresh = self.pipeline.set_cmd_vel([10, 0, 0], [0, 0, 0])
        self.assertTrue(fresh["accepted"])

    def test_cmd_vel_rejects_unsupported_frame_and_non_finite_values(self):
        self.pipeline._poll_robot(self.robot)
        with self.assertRaises(ValueError):
            self.pipeline.set_cmd_vel([10, 0, 0], [0, 0, 0], frame="tool")
        with self.assertRaises(ValueError):
            self.pipeline.set_cmd_vel([float("nan"), 0, 0], [0, 0, 0])

    def test_cmd_vel_drops_outward_velocity_at_workspace_boundary(self):
        pose, velocity = self.pipeline._integrate_cmd_vel_pose(
            [281.4, 0, 120, 0, 0, 0],
            [20, 0, 0, 0, 0, 0],
            0.02,
        )
        self.assertLessEqual(pose[0], 281.45)
        self.assertEqual(velocity[0], 0.0)


if __name__ == "__main__":
    unittest.main()
