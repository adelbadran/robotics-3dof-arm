#!/usr/bin/env python3
"""User commander node (Role 4: Commander & Poses).

This is the user's window to the arm. It runs alone in its own terminal
(rosrun, not inside the launch file) because it reads keyboard input:

1. It shows the available pose names, read from the /poses parameter
   (loaded from config/poses.yaml by the launch file).
2. The user types a pose name, e.g. "pick".
3. It calls the /move_to_pose service with that name and prints the
   reply (success + message) that the arm_controller sends back.
4. It keeps accepting new pose names until the user types "quit".

A wrong pose name or a service that is not running yet prints a clear
message and asks again; the node never crashes on bad input.
"""
import rospy

from robotics_3dof_arm.srv import MoveToPose

SERVICE_NAME = "/move_to_pose"
# Used only if /poses was not loaded onto the Parameter Server yet,
# so the commander still shows the three poses from the interface.
DEFAULT_POSES = ["home", "pick", "place"]
QUIT_WORDS = ("quit", "exit", "q")


def available_poses():
    """Return the pose names loaded on the Parameter Server (/poses)."""
    poses = rospy.get_param("/poses", {})
    if isinstance(poses, dict) and poses:
        return sorted(poses.keys())
    return list(DEFAULT_POSES)


def wait_for_service():
    """Wait until /move_to_pose is ready.

    Returns True when the service is up. If it does not appear in time,
    print a clear message instead of crashing and return False, so the
    caller can ask the user whether to try again.
    """
    print("Waiting for the %s service..." % SERVICE_NAME)
    try:
        rospy.wait_for_service(SERVICE_NAME, timeout=10.0)
        return True
    except rospy.ROSException:
        print(
            "The %s service is not available yet. "
            "Is the simulation (roslaunch) running?" % SERVICE_NAME
        )
        return False
    except rospy.ROSInterruptException:
        return False


def main():
    rospy.init_node("user_commander")
    move_to_pose = rospy.ServiceProxy(SERVICE_NAME, MoveToPose)

    print("=== 3-DOF Arm Commander ===")
    if not wait_for_service():
        print("Start the simulation first, then run this commander again.")
        return

    while not rospy.is_shutdown():
        poses = available_poses()
        print("\nAvailable poses: %s" % ", ".join(poses))
        try:
            choice = input("Enter a pose name (or 'quit'): ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print("\nCommander closed.")
            break

        if choice in QUIT_WORDS:
            print("Commander closed.")
            break
        if not choice:
            continue
        if choice not in poses:
            print(
                "Unknown pose '%s'. Please choose one of: %s"
                % (choice, ", ".join(poses))
            )
            continue

        try:
            response = move_to_pose(choice)
        except rospy.ServiceException as error:
            print("Could not call %s: %s" % (SERVICE_NAME, error))
            print("The arm did not move. Check that the simulation is still running.")
            continue
        except rospy.ROSInterruptException:
            break

        if response.success:
            print("Success: %s" % response.message)
        else:
            print("Failed: %s" % response.message)


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
