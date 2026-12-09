#!/usr/bin/env python3
"""User commander node: terminal prompt -> /move_to_pose service calls."""
import rospy
from robotics_3dof_arm.srv import MoveToPose


def main():
    rospy.init_node("user_commander_node")
    rospy.wait_for_service("/move_to_pose")
    move_to_pose = rospy.ServiceProxy("/move_to_pose", MoveToPose)
    poses = sorted(rospy.get_param("/poses", {}).keys())
    print(f"Available poses: {poses}  (type 'quit' to exit)")
    while not rospy.is_shutdown():
        try:
            name = input("Enter target pose name: ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if name.lower() in ("quit", "exit"):
            break
        if not name:
            continue
        try:
            resp = move_to_pose(name)
            print(f"success={resp.success}  message={resp.message}")
        except rospy.ServiceException as exc:
            print(f"Service call failed: {exc}")


if __name__ == "__main__":
    main()
