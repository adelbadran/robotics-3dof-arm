#!/usr/bin/env python3
"""User commander node — STARTER SKELETON.

TODO (commander owner):
1. Prompt the user in the terminal for a target pose name
   (home, pick, place, ...).
2. Call the /move_to_pose service.
3. Print the response and handle service exceptions gracefully.
"""
import rospy


def main():
    rospy.init_node("user_commander_node")
    rospy.loginfo("user_commander_node started (skeleton — implement me)")
    rospy.spin()


if __name__ == "__main__":
    main()
