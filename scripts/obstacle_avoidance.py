#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Imu
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool
import numpy as np
import time
NAVIGATE    = 0
AVOID_TURN  = 1
AVOID_MOVE  = 2
AVOID_CHECK = 3
RETURN_TURN = 4
AVOID_WAIT  = 5                                             # ← NEW

ANGULAR_FAST   = 0.5
ANGULAR_SLOW   = 0.1
SLOW_DOWN_DEG  = 10.0
LINEAR_SPEED   = 0.6
TURN_DEGREES   = 90.0
SIDE_DURATION  = 2.4
SAFE_DISTANCE  = 0.5
WAIT_DURATION  = 7.0                                        # ← NEW: 3 ثواني انتظار

TURN_RADIANS      = np.deg2rad(TURN_DEGREES)
SLOW_DOWN_RADIANS = np.deg2rad(SLOW_DOWN_DEG)

STATE_NAMES = {
    0: "NAVIGATE", 1: "AVOID_TURN", 2: "AVOID_MOVE",
    3: "AVOID_CHECK", 4: "RETURN_TURN", 5: "AVOID_WAIT"    # ← NEW
}


def quat_to_yaw(x, y, z, w):
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return np.arctan2(siny, cosy)


def angle_diff(current, start):
    diff = current - start
    while diff >  np.pi: diff -= 2 * np.pi
    while diff < -np.pi: diff += 2 * np.pi
    return abs(diff)


class ObstacleAvoider(Node):
    def __init__(self):
        super().__init__("obstacle_avoidance_node")

        self.cmd_pub = self.create_publisher(
            TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.active_pub = self.create_publisher(
            Bool, '/obstacle_active', 10)

        self.create_subscription(LaserScan, '/scan1', self.scan1_callback, 10)
        self.create_subscription(LaserScan, '/scan2', self.scan2_callback, 10)
        self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.create_subscription(Bool, '/robot_active', self.robot_active_cb, 10)

        self.create_timer(0.1, self.control_loop)

        self.state            = NAVIGATE
        self.state_start_time = None
        self.ranges1          = None
        self.ranges2          = None
        self.current_yaw      = None
        self.turn_start_yaw   = None
        self.robot_active     = False
        self.locked_dir       = 1.0
        self.wait_start_time  = None                        # ← NEW

        self.get_logger().info("=== Obstacle Avoidance Node Started ===")

    def imu_callback(self, msg):
        o = msg.orientation
        self.current_yaw = quat_to_yaw(o.x, o.y, o.z, o.w)

    def scan1_callback(self, msg):
        raw = np.array(msg.ranges)
        rm  = msg.range_max if msg.range_max > 0 else 1.0
        self.ranges1 = np.where(np.isfinite(raw), raw, rm)

    def scan2_callback(self, msg):
        raw = np.array(msg.ranges)
        rm  = msg.range_max if msg.range_max > 0 else 1.0
        self.ranges2 = np.where(np.isfinite(raw), raw, rm)

    def robot_active_cb(self, msg):
        self.robot_active = msg.data

    def get_front_distance(self):
        distances = []
        if self.ranges1 is not None:
            v = self.ranges1[self.ranges1 > 0.01]
            if len(v) > 0: distances.append(float(np.min(v)))
        if self.ranges2 is not None:
            v = self.ranges2[self.ranges2 > 0.01]
            if len(v) > 0: distances.append(float(np.min(v)))
        return min(distances) if distances else 10.0

    def send_cmd(self, linear=0.0, angular=0.0):
        cmd = TwistStamped()
        cmd.header.stamp    = self.get_clock().now().to_msg()
        cmd.header.frame_id = "Robot_Body"
        cmd.twist.linear.x  = linear
        cmd.twist.angular.z = angular
        self.cmd_pub.publish(cmd)

    def set_obstacle_active(self, val):
        msg = Bool()
        msg.data = val
        self.active_pub.publish(msg)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def ang_speed(self, remaining):
        return ANGULAR_SLOW if remaining <= SLOW_DOWN_RADIANS else ANGULAR_FAST

    def control_loop(self):
        if self.current_yaw is None:
            return
        if not self.robot_active:
            return

        dist = self.get_front_distance()

        self.get_logger().info(
            f"[{STATE_NAMES[self.state]}] dist={dist:.2f}m "
            f"yaw={np.rad2deg(self.current_yaw):.1f}°",
            throttle_duration_sec=0.5)

        # ========== NAVIGATE ==========
        if self.state == NAVIGATE:
            if dist < SAFE_DISTANCE:
                self.get_logger().warn(
                    f"🚧 Obstacle at {dist:.2f}m! Waiting {WAIT_DURATION:.0f}s...")
                self.set_obstacle_active(True)
                self.send_cmd(0.0, 0.0)                     # وقّف الروبوت
                self.wait_start_time = self.now()            # ← NEW
                self.state = AVOID_WAIT                      # ← NEW: روح الانتظار

        # ========== AVOID_WAIT (NEW) ==========
        elif self.state == AVOID_WAIT:
            elapsed = self.now() - self.wait_start_time
            remaining = WAIT_DURATION - elapsed

            self.send_cmd(0.0, 0.0)                         # فضل واقف

            # لو العائق مشي خلال الـ 3 ثواني → ارجع NAVIGATE
            if dist >= SAFE_DISTANCE:
                self.get_logger().info(
                    f"✅ Obstacle cleared after {elapsed:.1f}s! Resuming.")
                self.state = NAVIGATE
                self.set_obstacle_active(False)
                return

            self.get_logger().info(
                f"  ⏳ waiting: {elapsed:.1f}s/{WAIT_DURATION:.0f}s "
                f"(remaining {remaining:.1f}s)",
                throttle_duration_sec=0.3)

            # لو الـ 3 ثواني خلصوا والعائق لسه موجود → ابدأ التفادي
            if elapsed >= WAIT_DURATION:
                self.get_logger().info(
                    "  ⏰ Wait done, obstacle still there → avoiding!")
                self.send_cmd(0.0, 0.0)
                self.locked_dir     = 1.0
                self.turn_start_yaw = self.current_yaw
                self.state          = AVOID_TURN

        # ========== AVOID_TURN ==========
        elif self.state == AVOID_TURN:

            turned    = angle_diff(self.current_yaw, self.turn_start_yaw)
            remaining = TURN_RADIANS - turned
            self.get_logger().info(
                f"  turn: {np.rad2deg(turned):.0f}°/{TURN_DEGREES:.0f}°",
                throttle_duration_sec=0.3)
            if remaining <= 0:
                self.send_cmd(0.0, 0.0)
                self.state            = AVOID_MOVE
                self.state_start_time = self.now()
            else:
                self.send_cmd(0.0, self.locked_dir * self.ang_speed(remaining))

        # ========== AVOID_MOVE ==========
        elif self.state == AVOID_MOVE:
            elapsed = self.now() - self.state_start_time
            self.get_logger().info(
                f"  move: {elapsed:.1f}s/{SIDE_DURATION:.1f}s",
                throttle_duration_sec=0.3)
            if elapsed < SIDE_DURATION:
                self.send_cmd(LINEAR_SPEED, 0.0)
            else:
                self.send_cmd(0.0, 0.0)
                time.sleep(2)
                self.state          = AVOID_CHECK
                self.turn_start_yaw = self.current_yaw

        # ========== AVOID_CHECK ==========
        elif self.state == AVOID_CHECK:
            if dist >= SAFE_DISTANCE:
                self.send_cmd(0.0, 0.0)
                self.turn_start_yaw = self.current_yaw
                self.state          = RETURN_TURN
                self.get_logger().info("  → clear! returning")
            else:
                self.send_cmd(0.0, 0.0)
                self.turn_start_yaw = self.current_yaw
                self.state          = AVOID_TURN
                self.get_logger().info("  → still blocked! turning again")

        # ========== RETURN_TURN ==========
        elif self.state == RETURN_TURN:
            turned    = angle_diff(self.current_yaw, self.turn_start_yaw)
            remaining = TURN_RADIANS - turned
            self.get_logger().info(
                f"  return: {np.rad2deg(turned):.0f}°/{TURN_DEGREES:.0f}°",
                throttle_duration_sec=0.3)
            if remaining <= 0:
                self.send_cmd(0.0, 0.0)
                self.state = NAVIGATE
                self.set_obstacle_active(False)
                self.send_cmd(0.0, 0.0) 
                self.get_logger().info("✅ Avoidance done!")
            else:
                self.send_cmd(0.0, -self.locked_dir * self.ang_speed(remaining))


def main():
    rclpy.init()
    node = ObstacleAvoider()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
