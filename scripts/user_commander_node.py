#!/usr/bin/env python3
"""User commander node: sends MoveToPose goals and reads ArmStatus."""
import rospy


def main():
    rospy.init_node("user_commander_node")
    rospy.loginfo("user_commander_node started")
    rospy.spin()


if __name__ == "__main__":
    main()
