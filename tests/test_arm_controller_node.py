"""Exercise the ROS service contract without requiring a running ROS master."""

import importlib.util
import pathlib
import sys
import types
import unittest
from unittest.mock import patch


class Clock:
    def __init__(self):
        self.wall = 0.0
        self.sim = 0.0
        self.on_sleep = None

    def monotonic(self):
        return self.wall

    def sleep(self, seconds):
        self.wall += seconds
        if self.on_sleep is not None:
            self.on_sleep()


class Stamp:
    def __init__(self, value):
        self.value = value

    def __sub__(self, other):
        return Stamp(self.value - other.value)

    def to_sec(self):
        return self.value


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class Float64:
    def __init__(self, data=0.0):
        self.data = data


class ArmStatus:
    def __init__(self):
        self.j1 = self.j2 = self.j3 = 0.0
        self.state = ""


class MoveToPoseResponse:
    def __init__(self, success, message):
        self.success = success
        self.message = message


class FakeRospy(types.ModuleType):
    def __init__(self):
        super().__init__("rospy")
        self.clock = Clock()
        self.params = {}
        self.publishers = {}
        self.subscribers = {}
        self.services = {}
        self.Time = types.SimpleNamespace(now=lambda: Stamp(self.clock.sim))
        self.Duration = lambda seconds: seconds

    def get_param(self, name, default=None):
        return self.params.get(name, default)

    def Publisher(self, topic, _type, queue_size):
        publisher = Publisher()
        self.publishers[topic] = publisher
        return publisher

    def Subscriber(self, topic, _type, callback):
        self.subscribers[topic] = callback

    def Service(self, name, _type, callback):
        self.services[name] = callback

    def Timer(self, _duration, callback):
        self.timer_callback = callback

    def is_shutdown(self):
        return False


def load_node():
    rospy = FakeRospy()
    sensor = types.ModuleType("sensor_msgs")
    sensor_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msg.JointState = type("JointState", (), {})
    standard = types.ModuleType("std_msgs")
    standard_msg = types.ModuleType("std_msgs.msg")
    standard_msg.Float64 = Float64
    package = types.ModuleType("robotics_3dof_arm")
    package_msg = types.ModuleType("robotics_3dof_arm.msg")
    package_msg.ArmStatus = ArmStatus
    package_srv = types.ModuleType("robotics_3dof_arm.srv")
    package_srv.MoveToPose = type("MoveToPose", (), {})
    package_srv.MoveToPoseResponse = MoveToPoseResponse
    modules = {
        "rospy": rospy,
        "sensor_msgs": sensor,
        "sensor_msgs.msg": sensor_msg,
        "std_msgs": standard,
        "std_msgs.msg": standard_msg,
        "robotics_3dof_arm": package,
        "robotics_3dof_arm.msg": package_msg,
        "robotics_3dof_arm.srv": package_srv,
    }
    path = pathlib.Path(__file__).resolve().parents[1] / "scripts" / "arm_controller_node.py"
    spec = importlib.util.spec_from_file_location("role3_arm_controller", path)
    node = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(node)
    node.time = rospy.clock
    for joint in node.JOINTS:
        for section in ("error", "error_rate", "output"):
            rospy.params["/fuzzy/%s/%s/real_max" % (joint, section)] = 1.0
            rospy.params["/fuzzy/%s/%s/scaled_max" % (joint, section)] = 1.0
    return node, rospy


def joint_state(angles, velocities=(0.0, 0.0, 0.0)):
    return types.SimpleNamespace(
        name=["joint3", "joint1", "joint2"],
        position=[angles[2], angles[0], angles[1]],
        velocity=[velocities[2], velocities[0], velocities[1]],
    )


class ArmControllerTests(unittest.TestCase):
    def setUp(self):
        self.node, self.rospy = load_node()
        self.controller = self.node.ArmController()

    def request(self, pose_name):
        return types.SimpleNamespace(pose_name=pose_name)

    def test_status_uses_real_joint_positions(self):
        self.controller._publish_status(None)
        self.assertEqual(self.rospy.publishers["/arm_status"].messages, [])
        self.controller._on_joint_states(joint_state((0.4, -0.2, 0.7)))
        self.controller._publish_status(None)
        status = self.rospy.publishers["/arm_status"].messages[-1]
        self.assertEqual((status.j1, status.j2, status.j3, status.state),
                         (0.4, -0.2, 0.7, "idle"))

    def test_unknown_and_invalid_poses_do_not_move(self):
        self.rospy.params["/poses"] = {
            "bad_count": [0.0, 1.0],
            "bad_number": [0.0, "oops", 0.0],
            "bad_limit": [0.0, 3.0, 0.0],
            "bad_finite": [0.0, float("nan"), 0.0],
        }
        for name in ("missing", "bad_count", "bad_number", "bad_limit", "bad_finite"):
            response = self.controller._on_move_to_pose(self.request(name))
            self.assertFalse(response.success, name)
        self.assertEqual(self.controller.state, "idle")
        self.assertEqual(self.rospy.publishers["/joint1_effort_controller/command"].messages, [])

    def test_success_requires_feedback_after_request(self):
        self.rospy.params["/poses"] = {"home": [0.0, 0.0, 0.0]}
        self.controller._on_joint_states(joint_state((0.0, 0.0, 0.0)))
        self.rospy.clock.on_sleep = lambda: self.controller._on_joint_states(
            joint_state((0.0, 0.0, 0.0))
        )
        response = self.controller._on_move_to_pose(self.request("home"))
        self.assertTrue(response.success)
        states = [m.state for m in self.rospy.publishers["/arm_status"].messages]
        self.assertEqual(states, ["moving", "idle"])
        self.assertGreaterEqual(self.rospy.clock.wall, 0.02)

    def test_no_feedback_times_out_even_if_sim_time_is_frozen(self):
        self.rospy.params["/poses"] = {"pick": [0.6, 0.8, -1.2]}
        self.controller.timeout = 0.06
        response = self.controller._on_move_to_pose(self.request("pick"))
        self.assertFalse(response.success)
        self.assertIn("timeout", response.message)
        self.assertEqual(self.controller.state, "idle")

    def test_stale_feedback_fails_before_motion_timeout(self):
        self.rospy.params["/poses"] = {"pick": [0.6, 0.8, -1.2]}
        self.controller.timeout = 8.0
        self.controller._on_joint_states(joint_state((0.0, 0.0, 0.0)))
        response = self.controller._on_move_to_pose(self.request("pick"))
        self.assertFalse(response.success)
        self.assertIn("lost /joint_states", response.message)
        self.assertLess(self.rospy.clock.wall, self.controller.timeout)
        self.assertEqual(
            self.rospy.publishers["/joint1_effort_controller/command"].messages[-1].data,
            0.0,
        )

    def test_measured_velocity_brakes_motion_toward_target(self):
        self.controller._on_joint_states(
            joint_state((0.0, 0.0, 0.0), velocities=(1.0, 0.0, 0.0))
        )
        targets = {joint: 0.6 for joint in self.node.JOINTS}
        efforts, _ = self.node.joint_efforts(
            targets,
            self.controller.currents,
            self.controller.velocities,
            self.controller.config,
        )
        self.assertLess(efforts["joint1"], 0.0)

    def test_gravity_compensation_holds_a_tilted_arm(self):
        self.controller.config["gravity"] = {
            "acceleration": 9.81,
            "link2_mass": 0.6,
            "link3_mass": 0.3,
            "link2_length": 0.25,
            "link3_length": 0.20,
        }
        positions = {"joint1": 0.6, "joint2": 0.8, "joint3": -1.2}
        zero_velocity = {joint: 0.0 for joint in self.node.JOINTS}
        efforts, _ = self.node.joint_efforts(
            positions, positions, zero_velocity, self.controller.config
        )
        self.assertEqual(efforts["joint1"], 0.0)
        self.assertLess(efforts["joint2"], 0.0)
        self.assertGreater(efforts["joint3"], 0.0)

    def test_success_keeps_compensating_effort_active(self):
        self.rospy.params["/poses"] = {"pick": [0.6, 0.8, -1.2]}
        self.controller.config["gravity"] = {
            "acceleration": 9.81,
            "link2_mass": 0.6,
            "link3_mass": 0.3,
            "link2_length": 0.25,
            "link3_length": 0.20,
        }
        target_state = joint_state((0.6, 0.8, -1.2))
        self.controller._on_joint_states(target_state)
        self.rospy.clock.on_sleep = lambda: self.controller._on_joint_states(
            target_state
        )
        response = self.controller._on_move_to_pose(self.request("pick"))
        self.assertTrue(response.success)
        self.assertEqual(self.controller.hold_target["joint2"], 0.8)
        self.assertLess(
            self.rospy.publishers["/joint2_effort_controller/command"].messages[-1].data,
            0.0,
        )


if __name__ == "__main__":
    unittest.main()
