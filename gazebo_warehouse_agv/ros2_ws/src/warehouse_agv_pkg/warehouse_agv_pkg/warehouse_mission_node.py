#!/usr/bin/env python3
"""
ROS 2 Jazzy Autonomous Source <-> Destination Transit Node for AGV-EB300.

Drives smoothly from Source (HOME 0.0, -6.8) -> Destination (10.50, 0.00) -> Source
in a repeating loop with the EB300 6-DOF arm stowed low (no product pickup).
"""
import math
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

# Verified exact EB300 poses (deg: j1, j2, j3, j5; j4=j6=0; FK error <= 0.0006 mm)
# Use +195.380/+194.417 deg so j1 swings smoothly ~83 deg instead of 277 deg!
ARM_POSES_DEG = {
    "drive_stow":   (112.411, -3.501,  89.146,  94.355),
    "pickup_hover": ( 14.123, 35.973,  25.910, 118.117),
    "pickup_grasp": ( 14.123, 29.016,  67.270,  83.714),
    "cargo_hover":  (107.758, 13.967,  55.066, 110.967),
    "cargo_carry":  (107.758, 12.610,  93.850,  73.540),
    "deliv_hover":  ( 14.417, 36.479,  20.846, 122.675),
    "deliv_place":  ( 14.417, 27.205,  70.022,  82.773),
}
ARM_JOINTS = (
    "j1_base_yaw",
    "j2_shoulder_pitch",
    "j3_elbow_pitch",
    "j4_wrist1_roll",
    "j5_wrist2_pitch",
    "j6_wrist3_roll",
)
MODEL = "agv_eb300"
GRIP_OPEN_M = 0.000
GRIP_CLOSED_M = 0.022


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def wrap_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class WarehouseMissionNode(Node):
    def __init__(self):
        super().__init__('warehouse_mission_node')
        self.declare_parameter('use_nav2', False)
        self.use_nav2 = self.get_parameter('use_nav2').value

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/warehouse/status', 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)

        self.x = 0.0
        self.y = -6.8
        self.yaw = math.pi / 2.0
        self.odom_ok = False
        self.estop = False
        self.deliveries = 0

        self.worker = threading.Thread(target=self._run_mission, daemon=True)
        self.worker.start()

    def _on_odom(self, msg: Odometry):
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        oyaw = yaw_from_quat(msg.pose.pose.orientation)
        # Transform DiffDrive local odom (spawned at 0.0, -6.8, yaw=+pi/2) to world frame
        self.x = 0.0 - oy
        self.y = -6.8 + ox
        self.yaw = wrap_angle((math.pi / 2.0) + oyaw)
        self.odom_ok = True

    def _pub_status(self, step: int, text: str):
        self.get_logger().info(f"[STEP {step:02d}/12] {text}")
        m = String()
        m.data = f"STEP {step}/12: {text}"
        self.status_pub.publish(m)

    def _gz_pub(self, topic: str, msg_type: str, payload: str):
        subprocess.run(
            ["gz", "topic", "-t", topic, "-m", msg_type, "-p", payload],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )

    def _set_arm_pose(self, pose_name: str, grip_m: float, settle_s: float = 2.0):
        j1, j2, j3, j5 = ARM_POSES_DEG[pose_name]
        vals = (j1, j2, j3, 0.0, j5, 0.0)
        for name, deg in zip(ARM_JOINTS, vals):
            self._gz_pub(f"/model/{MODEL}/joint/{name}/0/cmd_pos", "gz.msgs.Double", f"data: {math.radians(deg):.6f}")
        self._gz_pub(f"/model/{MODEL}/joint/gripper_left_joint/0/cmd_pos", "gz.msgs.Double", f"data: {grip_m:.5f}")
        self._gz_pub(f"/model/{MODEL}/joint/gripper_right_joint/0/cmd_pos", "gz.msgs.Double", f"data: {grip_m:.5f}")
        time.sleep(settle_s)

    def _stop_base(self):
        self.cmd_pub.publish(Twist())

    def _goto_odom(self, tx: float, ty: float, final_yaw: float, tol: float = 0.08):
        while rclpy.ok() and not self.estop:
            dx = tx - self.x
            dy = ty - self.y
            dist = math.hypot(dx, dy)
            tw = Twist()
            if dist > tol:
                desired_yaw = math.atan2(dy, dx)
                herr = wrap_angle(desired_yaw - self.yaw)
                if abs(herr) > 0.25:
                    tw.angular.z = max(-0.85, min(0.85, 1.4 * herr))
                else:
                    tw.linear.x = max(0.08, min(0.55, 0.7 * dist))
                    tw.angular.z = max(-0.6, min(0.6, 1.6 * herr))
                self.cmd_pub.publish(tw)
                time.sleep(0.08)
                continue
            yerr = wrap_angle(final_yaw - self.yaw)
            if abs(yerr) > 0.05:
                tw.angular.z = max(-0.6, min(0.6, 1.3 * yerr))
                self.cmd_pub.publish(tw)
                time.sleep(0.08)
                continue
            self._stop_base()
            return True
        self._stop_base()
        return False

    def _run_mission(self):
        while rclpy.ok() and not self.odom_ok:
            time.sleep(0.2)

        trip = 0
        while rclpy.ok() and not self.estop:
            trip += 1
            self._pub_status(1, f"Trip #{trip}: arm stowed low at Source (0.0, -6.8).")
            self._set_arm_pose("drive_stow", 0.022, 1.8)

            self._pub_status(2, f"Trip #{trip}: moving from Source to Destination (10.50, 0.00).")
            self._goto_odom(0.0, 0.0, 0.0, tol=0.14)
            self._goto_odom(10.50, 0.0, 0.0, tol=0.12)

            self.deliveries += 1
            self._pub_status(7, f"Arrived at Destination (10.50, 0.00) - trip #{self.deliveries}.")
            time.sleep(1.5)

            self._pub_status(8, "Returning from Destination back to Source (0.0, -6.8).")
            self._goto_odom(0.0, 0.0, -math.pi / 2.0, tol=0.14)
            self._goto_odom(0.0, -6.8, math.pi / 2.0, tol=0.08)
            self._pub_status(12, f"Trip #{trip} complete - back at Source!")
            time.sleep(1.5)

def main(args=None):
    rclpy.init(args=args)
    node = WarehouseMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_base()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
