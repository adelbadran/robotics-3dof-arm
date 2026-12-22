#!/usr/bin/env python3
"""Arm controller node.

Role 1 part: fuzzy math. joint_efforts() turns target/current joint
angles into one effort command per joint using fuzzy_core and the
/fuzzy parameters. The node serves /move_to_pose, publishes effort
commands to the joint effort controllers, follows the real joint
positions on /joint_states, publishes /arm_status, and only reports
success after every joint is inside /fuzzy/tolerance_rad of its target.
"""
import os
import sys
import threading

import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fuzzy_core import compute_effort

from robotics_3dof_arm.msg import ArmStatus
from robotics_3dof_arm.srv import MoveToPose, MoveToPoseResponse

JOINTS = ["joint1", "joint2", "joint3"]
COMMAND_TOPICS = {
    joint: "/" + joint + "_effort_controller/command" for joint in JOINTS
}


def load_fuzzy_config():
    config = {"tolerance_rad": rospy.get_param("/fuzzy/tolerance_rad", 0.02)}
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
    return config


def joint_efforts(targets, currents, prev_errors, dt, config):
    efforts = {}
    errors = {}
    for joint in JOINTS:
        error = targets[joint] - currents[joint]
        errors[joint] = error
        if abs(error) <= config["tolerance_rad"]:
            efforts[joint] = 0.0
        else:
            if dt > 0:
                error_rate = (error - prev_errors[joint]) / dt
            else:
                error_rate = 0.0
            efforts[joint] = compute_effort(error, error_rate, config[joint])
    return efforts, errors


class ArmController(object):
    def __init__(self):
        self.config = load_fuzzy_config()
        self.timeout = rospy.get_param("/fuzzy/timeout_sec", 15.0)
        self.currents = {joint: 0.0 for joint in JOINTS}
        self.have_state = False
        self.state = "idle"
        self.lock = threading.Lock()
        self.command_pubs = {
            joint: rospy.Publisher(COMMAND_TOPICS[joint], Float64, queue_size=10)
            for joint in JOINTS
        }
        self.status_pub = rospy.Publisher("/arm_status", ArmStatus, queue_size=10)
        rospy.Subscriber("/joint_states", JointState, self._on_joint_states)
        rospy.Service("/move_to_pose", MoveToPose, self._on_move_to_pose)
        rospy.Timer(rospy.Duration(0.1), self._publish_status)

    def _on_joint_states(self, msg):
        positions = dict(zip(msg.name, msg.position))
        with self.lock:
            for joint in JOINTS:
                if joint in positions:
                    self.currents[joint] = positions[joint]
            self.have_state = all(joint in positions for joint in JOINTS)

    def _publish_status(self, _event):
        with self.lock:
            currents = dict(self.currents)
            state = self.state
        status = ArmStatus()
        status.j1 = currents["joint1"]
        status.j2 = currents["joint2"]
        status.j3 = currents["joint3"]
        status.state = state
        self.status_pub.publish(status)

    def _on_move_to_pose(self, request):
        poses = rospy.get_param("/poses", {})
        if request.pose_name not in poses:
            return MoveToPoseResponse(
                False, "unknown pose: %s" % request.pose_name
            )
        values = poses[request.pose_name]
        if len(values) != len(JOINTS):
            return MoveToPoseResponse(
                False, "pose %s must have %d values" % (request.pose_name, len(JOINTS))
            )
        targets = dict(zip(JOINTS, [float(v) for v in values]))
        with self.lock:
            if self.state == "moving":
                return MoveToPoseResponse(False, "already moving")
            self.state = "moving"
        try:
            return self._drive_to(targets, request.pose_name)
        finally:
            with self.lock:
                self.state = "idle"
            for joint in JOINTS:
                self.command_pubs[joint].publish(Float64(0.0))

    def _drive_to(self, targets, pose_name):
        rate = rospy.Rate(50)
        prev_errors = {joint: 0.0 for joint in JOINTS}
        last_time = rospy.Time.now()
        deadline = last_time + rospy.Duration(self.timeout)
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            dt = (now - last_time).to_sec()
            last_time = now
            with self.lock:
                currents = dict(self.currents)
                have_state = self.have_state
            if have_state:
                efforts, errors = joint_efforts(
                    targets, currents, prev_errors, dt, self.config
                )
                prev_errors = errors
                if all(
                    abs(errors[joint]) <= self.config["tolerance_rad"]
                    for joint in JOINTS
                ):
                    return MoveToPoseResponse(
                        True, "reached pose %s" % pose_name
                    )
                for joint in JOINTS:
                    self.command_pubs[joint].publish(Float64(efforts[joint]))
            if now > deadline:
                return MoveToPoseResponse(
                    False, "timeout moving to pose %s" % pose_name
                )
            rate.sleep()
        return MoveToPoseResponse(False, "node shutting down")


def main():
    rospy.init_node("arm_controller_node")
    ArmController()
    rospy.loginfo("arm_controller_node started")
    rospy.spin()


if __name__ == "__main__":
    main()
