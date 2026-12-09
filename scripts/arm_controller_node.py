#!/usr/bin/env python3
"""Arm controller node: drives the joints and publishes ArmStatus."""
import rospy


def main():
    rospy.init_node("arm_controller_node")
    rospy.loginfo("arm_controller_node started")
    rospy.spin()


if __name__ == "__main__":
    main()
