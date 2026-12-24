#!/usr/bin/env python3
"""Arm controller node.

Role 1 part: fuzzy math. joint_efforts() turns target/current joint
angles into one effort command per joint using fuzzy_core and the
/fuzzy parameters. The node serves /move_to_pose, publishes effort
commands to the joint effort controllers, follows measured position and
velocity on /joint_states, and publishes /arm_status. It compensates for
gravity and continues holding a successful pose after the service returns.
Success requires every joint inside /fuzzy/tolerance_rad of its target.
"""
import math
import os
import sys
import threading
import time

import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fuzzy_core import compute_effort

from robotics_3dof_arm.msg import ArmStatus
from robotics_3dof_arm.srv import MoveToPose, MoveToPoseResponse

JOINTS = ["joint1", "joint2", "joint3"]
JOINT_LIMITS = {"joint1": 3.14, "joint2": 2.35, "joint3": 2.35}
JOINT_EFFORT_LIMITS = {"joint1": 20.0, "joint2": 20.0, "joint3": 10.0}
FEEDBACK_TIMEOUT_SEC = 5.0
COMMAND_TOPICS = {
    joint: "/" + joint + "_effort_controller/command" for joint in JOINTS
}


def load_fuzzy_config():
    config = {
        "tolerance_rad": rospy.get_param("/fuzzy/tolerance_rad", 0.02),
        "gravity": rospy.get_param("/fuzzy/gravity", {}),
    }
    for joint in JOINTS:
        config[joint] = {}
        for section in ("error", "error_rate", "output"):
            config[joint][section] = {
                "real_max": rospy.get_param(
                    "/fuzzy/%s/%s/real_max" % (joint, section)
                ),
                "scaled_max": rospy.get_param(
                    "/fuzzy/%s/%s/scaled_max" % (joint, section)
                ),
            }
        config[joint]["velocity_damping"] = rospy.get_param(
            "/fuzzy/%s/velocity_damping" % joint, 0.0
        )
        config[joint]["effort_limit"] = rospy.get_param(
            "/fuzzy/%s/effort_limit" % joint, JOINT_EFFORT_LIMITS[joint]
        )
    return config


def joint_efforts(targets, currents, velocities, config):
    efforts = {}
    errors = {}
    gravity = config.get("gravity", {})
    gravity_efforts = {joint: 0.0 for joint in JOINTS}
    if gravity:
        q2 = currents["joint2"]
        q3 = currents["joint3"]
        g = gravity["acceleration"]
        m2 = gravity["link2_mass"]
        m3 = gravity["link3_mass"]
        l2 = gravity["link2_length"]
        l3 = gravity["link3_length"]
        gravity_efforts["joint2"] = -g * (
            (m2 * l2 / 2.0 + m3 * l2) * math.sin(q2)
            + m3 * l3 / 2.0 * math.sin(q2 + q3)
        )
        gravity_efforts["joint3"] = -g * m3 * l3 / 2.0 * math.sin(q2 + q3)
    for joint in JOINTS:
        error = targets[joint] - currents[joint]
        errors[joint] = error
        # The measured velocity stays valid between feedback messages.
        # Differentiating error on each service-loop tick instead gave
        # a spike on one tick and zero on the next, which made the effort
        # controllers alternate between braking and acceleration.
        error_rate = -velocities[joint]
        fuzzy_effort = compute_effort(error, error_rate, config[joint])
        effort = (
            fuzzy_effort
            + gravity_efforts[joint]
            - config[joint]["velocity_damping"] * velocities[joint]
        )
        limit = config[joint]["effort_limit"]
        efforts[joint] = max(-limit, min(limit, effort))
    return efforts, errors


class ArmController(object):
    def __init__(self):
        self.config = load_fuzzy_config()
        self.timeout = rospy.get_param("/fuzzy/timeout_sec", 15.0)
        self.currents = {}
        self.velocities = {joint: 0.0 for joint in JOINTS}
        self.have_state = False
        self.feedback_seq = 0
        self.last_feedback_time = None
        self.state = "idle"
        self.hold_target = None
        self.lock = threading.Lock()
        self.command_pubs = {
            joint: rospy.Publisher(COMMAND_TOPICS[joint], Float64, queue_size=10)
            for joint in JOINTS
        }
        self.status_pub = rospy.Publisher("/arm_status", ArmStatus, queue_size=10)
        rospy.Subscriber("/joint_states", JointState, self._on_joint_states)
        rospy.Service("/move_to_pose", MoveToPose, self._on_move_to_pose)
        rospy.Timer(rospy.Duration(0.1), self._publish_status)
        rospy.Timer(rospy.Duration(0.02), self._hold_position)

    def _on_joint_states(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if not all(joint in positions for joint in JOINTS):
            return
        if not all(math.isfinite(positions[joint]) for joint in JOINTS):
            return
        velocities = dict(zip(msg.name, getattr(msg, "velocity", [])))
        if not all(math.isfinite(velocities.get(joint, 0.0)) for joint in JOINTS):
            return
        with self.lock:
            for joint in JOINTS:
                self.currents[joint] = positions[joint]
                self.velocities[joint] = velocities.get(joint, 0.0)
            self.have_state = True
            self.feedback_seq += 1
            self.last_feedback_time = time.monotonic()

    def _publish_status(self, _event):
        with self.lock:
            if not self.have_state:
                return
            currents = dict(self.currents)
            state = self.state
        status = ArmStatus()
        status.j1 = currents["joint1"]
        status.j2 = currents["joint2"]
        status.j3 = currents["joint3"]
        status.state = state
        self.status_pub.publish(status)

    def _hold_position(self, _event):
        with self.lock:
            if self.state != "idle" or self.hold_target is None or not self.have_state:
                return
            if time.monotonic() - self.last_feedback_time > FEEDBACK_TIMEOUT_SEC:
                return
            targets = dict(self.hold_target)
            currents = dict(self.currents)
            velocities = dict(self.velocities)
        efforts, _ = joint_efforts(targets, currents, velocities, self.config)
        for joint in JOINTS:
            self.command_pubs[joint].publish(Float64(efforts[joint]))

    def _on_move_to_pose(self, request):
        poses = rospy.get_param("/poses", {})
        if not isinstance(poses, dict) or request.pose_name not in poses:
            return MoveToPoseResponse(
                False, "unknown pose: %s" % request.pose_name
            )
        values = poses[request.pose_name]
        if not isinstance(values, (list, tuple)) or len(values) != len(JOINTS):
            return MoveToPoseResponse(
                False, "pose %s must have %d values" % (request.pose_name, len(JOINTS))
            )
        try:
            targets = dict(zip(JOINTS, [float(v) for v in values]))
        except (TypeError, ValueError, OverflowError):
            return MoveToPoseResponse(
                False, "pose %s has nonnumeric angles" % request.pose_name
            )
        if any(not math.isfinite(targets[joint]) for joint in JOINTS):
            return MoveToPoseResponse(
                False, "pose %s has nonfinite angles" % request.pose_name
            )
        if any(abs(targets[joint]) > JOINT_LIMITS[joint] for joint in JOINTS):
            return MoveToPoseResponse(
                False, "pose %s exceeds joint limits" % request.pose_name
            )
        with self.lock:
            if self.state == "moving":
                return MoveToPoseResponse(False, "already moving")
            self.state = "moving"
            self.hold_target = None
        self._publish_status(None)
        response = None
        try:
            response = self._drive_to(targets, request.pose_name)
            return response
        finally:
            with self.lock:
                self.state = "idle"
                self.hold_target = dict(targets) if response and response.success else None
            if response and response.success:
                self._hold_position(None)
            else:
                for joint in JOINTS:
                    self.command_pubs[joint].publish(Float64(0.0))
            self._publish_status(None)

    def _drive_to(self, targets, pose_name):
        deadline = time.monotonic() + self.timeout
        with self.lock:
            start_feedback_seq = self.feedback_seq
        while not rospy.is_shutdown():
            with self.lock:
                currents = dict(self.currents)
                velocities = dict(self.velocities)
                have_state = self.have_state
                feedback_seq = self.feedback_seq
                last_feedback_time = self.last_feedback_time
            if have_state and time.monotonic() - last_feedback_time > FEEDBACK_TIMEOUT_SEC:
                return MoveToPoseResponse(False, "lost /joint_states feedback")
            if have_state:
                efforts, errors = joint_efforts(
                    targets, currents, velocities, self.config
                )
                if feedback_seq > start_feedback_seq and all(
                    abs(errors[joint]) <= self.config["tolerance_rad"]
                    for joint in JOINTS
                ):
                    return MoveToPoseResponse(
                        True, "reached pose %s" % pose_name
                    )
                for joint in JOINTS:
                    self.command_pubs[joint].publish(Float64(efforts[joint]))
            if time.monotonic() > deadline:
                return MoveToPoseResponse(
                    False, "timeout waiting for /joint_states or moving to pose %s" % pose_name
                )
            time.sleep(0.02)
        return MoveToPoseResponse(False, "node shutting down")


def main():
    rospy.init_node("arm_controller_node")
    ArmController()
    rospy.loginfo("arm_controller_node started")
    rospy.spin()


if __name__ == "__main__":
    main()
