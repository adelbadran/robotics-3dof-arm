#!/usr/bin/env python3
"""Arm controller node.

- Serves /move_to_pose (MoveToPose.srv): looks up the requested pose on the
  Parameter Server and drives the joints there with a fuzzy logic controller.
- The fuzzy controller computes control action from joint error and error
  rate using membership functions, a rule base, and defuzzification.
  Parameters come from config/fuzzy_config.yaml.
- Publishes /arm_status (ArmStatus.msg) continuously.
- Additional feature (Option B): subscribes to /joint_states and reads the
  real joint positions from Gazebo for the fuzzy feedback loop; success is
  returned only after the arm actually reaches the target angles.
"""
import rospy
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState
from robotics_3dof_arm.msg import ArmStatus
from robotics_3dof_arm.srv import MoveToPose, MoveToPoseResponse

JOINTS = ["joint1", "joint2", "joint3"]


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def tri(x, a, b, c):
    """Triangular membership value."""
    if x <= a or x >= c:
        return 0.0
    if x == b:
        return 1.0
    return (x - a) / (b - a) if x < b else (c - x) / (c - b)


def trap(x, a, b, c, d):
    """Trapezoidal membership value."""
    if x <= a or x >= d:
        return 0.0
    if b <= x <= c:
        return 1.0
    return (x - a) / (b - a) if x < b else (d - x) / (d - c)


class FuzzyController:
    """Mamdani-style fuzzy controller: error + error rate -> effort.

    The fuzzy owner tunes membership bounds and rules in fuzzy_config.yaml.
    """

    def __init__(self, params):
        self.p = params
        # Rule base: rows = error (NB NS ZE PS PB), cols = error rate (N Z P)
        # Values are output singleton centers (effort).
        self.rules = {
            ("NB", "N"): -10.0, ("NB", "Z"): -8.0, ("NB", "P"): -5.0,
            ("NS", "N"): -6.0, ("NS", "Z"): -4.0, ("NS", "P"): -2.0,
            ("ZE", "N"): -2.0, ("ZE", "Z"): 0.0, ("ZE", "P"): 2.0,
            ("PS", "N"): 2.0, ("PS", "Z"): 4.0, ("PS", "P"): 6.0,
            ("PB", "N"): 5.0, ("PB", "Z"): 8.0, ("PB", "P"): 10.0,
        }

    def _error_degrees(self, e):
        m = self.p["error"]["membership"]
        return {
            "NB": trap(e, *m["NB"]), "NS": tri(e, *m["NS"]),
            "ZE": tri(e, *m["ZE"]), "PS": tri(e, *m["PS"]),
            "PB": trap(e, *m["PB"]),
        }

    def _rate_degrees(self, de):
        m = self.p["error_rate"]["membership"]
        return {"N": trap(de, *m["N"]), "Z": tri(de, *m["Z"]), "P": trap(de, *m["P"])}

    def compute(self, error, error_rate):
        s = self.p["scaling"]
        e = clamp(error * s["error_gain"],
                  self.p["error"]["universe_min"], self.p["error"]["universe_max"])
        de = clamp(error_rate * s["error_rate_gain"],
                   self.p["error_rate"]["universe_min"], self.p["error_rate"]["universe_max"])
        ed, rd = self._error_degrees(e), self._rate_degrees(de)
        num = den = 0.0
        for (el, rl), out in self.rules.items():
            w = min(ed[el], rd[rl])
            num += w * out
            den += w
        effort = (num / den) if den > 0 else 0.0
        return clamp(effort * s["output_gain"],
                     self.p["output"]["universe_min"], self.p["output"]["universe_max"])


class ArmController:
    def __init__(self):
        rospy.init_node("arm_controller_node")
        self.fuzzy = FuzzyController(rospy.get_param("~fuzzy", rospy.get_param("/fuzzy")))
        self.positions = {j: 0.0 for j in JOINTS}
        self.prev_errors = {j: 0.0 for j in JOINTS}
        self.state = "Ready"
        self.cmd_pubs = {
            j: rospy.Publisher(f"/{j}_controller/command", Float64, queue_size=10)
            for j in JOINTS
        }
        self.status_pub = rospy.Publisher("/arm_status", ArmStatus, queue_size=10)
        rospy.Subscriber("/joint_states", JointState, self._on_joint_states)
        rospy.Service("/move_to_pose", MoveToPose, self._on_move_to_pose)
        rospy.Timer(rospy.Duration(0.1), self._publish_status)
        rospy.loginfo("arm_controller_node ready")

    def _on_joint_states(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name in self.positions:
                self.positions[name] = pos

    def _publish_status(self, _event):
        msg = ArmStatus()
        msg.j1, msg.j2, msg.j3 = (self.positions[j] for j in JOINTS)
        msg.state = self.state
        self.status_pub.publish(msg)

    def _on_move_to_pose(self, req):
        poses = rospy.get_param("/poses", {})
        if req.pose_name not in poses:
            return MoveToPoseResponse(
                success=False,
                message=f"Unknown pose '{req.pose_name}'. Available: {sorted(poses)}",
            )
        target = dict(zip(JOINTS, poses[req.pose_name]))
        self.state = "Moving"
        tol = self.fuzzy.p.get("tolerance_rad", 0.03)
        deadline = rospy.Time.now() + rospy.Duration(self.fuzzy.p.get("timeout_sec", 15.0))
        rate = rospy.Rate(50)
        last_t = rospy.Time.now()
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            now = rospy.Time.now()
            dt = max((now - last_t).to_sec(), 1e-3)
            last_t = now
            done = True
            for j in JOINTS:
                error = target[j] - self.positions[j]
                error_rate = (error - self.prev_errors[j]) / dt
                self.prev_errors[j] = error
                if abs(error) > tol:
                    done = False
                effort = self.fuzzy.compute(error, error_rate)
                # EffortJointInterface position controllers take a position
                # setpoint; nudge the setpoint by the fuzzy effort.
                setpoint = self.positions[j] + clamp(effort * 0.01, -0.05, 0.05)
                self.cmd_pubs[j].publish(Float64(setpoint))
            if done:
                self.state = "Ready"
                return MoveToPoseResponse(
                    success=True, message=f"Reached pose '{req.pose_name}'")
            rate.sleep()
        self.state = "Ready"
        return MoveToPoseResponse(
            success=False, message=f"Timeout before reaching '{req.pose_name}'")


if __name__ == "__main__":
    ArmController()
    rospy.spin()
