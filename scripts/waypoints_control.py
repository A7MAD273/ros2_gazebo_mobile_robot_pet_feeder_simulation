#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64MultiArray          # ← CHANGED: ضفنا Float64MultiArray
import math
import tf_transformations
import time

WAYPOINTS = [
    (3.381,  -0.07,   0.0),
    (5.4,     2.37,   90.0),
    (0.8,   2.33,   180.0),
    (0.0,     0.0,     0.0),
]

LINEAR_SPEED  = 0.4
ANGULAR_SPEED = 0.3
ANGLE_TOL     = math.radians(3)
DIST_TOL      = 0.15

SETTLE_DURATION    = 2.0
WP_ARRIVE_STOP     = 6.0
AFTER_ANGLE_STOP   = 0.5
REVERSE_DISTANCE   = 0.3
REVERSE_SPEED      = 0.2

SCREW_SPEED        = 5.0                                    # ← NEW سرعة دوران السكرو (rad/s)

STATE_CALC             = 0
STATE_ROTATE           = 1
STATE_DRIVE            = 2
STATE_SETTLE           = 3
STATE_STOP_AT_WP       = 4
STATE_ROTATE_TO_ANGLE  = 5
STATE_STOP_AFTER_ANGLE = 6
STATE_REVERSE          = 7


class WaypointFollower(Node):
    def __init__(self):
        super().__init__('square_follower')

        self.cmd_pub = self.create_publisher(
            TwistStamped, '/diff_drive_controller/cmd_vel', 10)

        # ========== NEW: Publisher للسكرو ==========
        self.screw_pub = self.create_publisher(
            Float64MultiArray,
            '/screw_controller/commands',
            10
        )
        # ===========================================

        self.create_subscription(
            Odometry, '/diff_drive_controller/odom', self.cb_odom, 10)
        self.create_subscription(
            Imu, '/imu', self.cb_imu, 10)
        self.create_subscription(
            Bool, '/robot_active', self.cb_active, 10)
        self.create_subscription(
            Bool, '/obstacle_active', self.cb_obstacle, 10)

        self.create_timer(0.05, self.loop)

        self.pos_x         = 0.0
        self.pos_y         = 0.0
        self.last_odom_time = None
        self.current_yaw   = 0.0
        self.target_angle  = 0.0

        self.state         = STATE_CALC
        self.wp_index      = 0
        self.saved_wp      = 0
        self.active        = False
        self.obstacle      = False
        self.odom_ok       = False
        self.imu_ok        = False

        self.settle_start           = None
        self.stop_at_wp_start       = None
        self.stop_after_angle_start = None
        self.wp_target_angle        = 0.0

        self.reverse_start_x = 0.0
        self.reverse_start_y = 0.0

        self.screw_running = False                           # ← NEW: حالة السكرو

        self.get_logger().info("Waypoint follower ready")

    # ========== NEW: دوال التحكم في السكرو ==========
    def start_screw(self):
        """شغّل السكرو"""
        if not self.screw_running:
            msg = Float64MultiArray()
            msg.data = [SCREW_SPEED]
            self.screw_pub.publish(msg)
            self.screw_running = True
            self.get_logger().info(
                f"🔩 Screw STARTED (speed={SCREW_SPEED})")

    def stop_screw(self):
        """وقّف السكرو"""
        if self.screw_running:
            msg = Float64MultiArray()
            msg.data = [0.0]
            self.screw_pub.publish(msg)
            self.screw_running = False
            self.get_logger().info("🔩 Screw STOPPED")

    def publish_screw(self):
        """ابعت أمر السكرو الحالي (للتأكيد المستمر)"""
        msg = Float64MultiArray()
        if self.screw_running:
            msg.data = [SCREW_SPEED]
        else:
            msg.data = [0.0]
        self.screw_pub.publish(msg)
    # ================================================

    def cb_odom(self, msg):
        stamp = msg.header.stamp
        now   = stamp.sec + stamp.nanosec * 1e-9

        linear_vel  = msg.twist.twist.linear.x
        angular_vel = msg.twist.twist.angular.z

        if self.last_odom_time is not None:
            dt = now - self.last_odom_time
            if 0.0 < dt < 0.5:
                is_forward  = abs(linear_vel) > 0.05
                is_straight = abs(angular_vel) < 0.05
                if is_forward and is_straight:
                    displacement = linear_vel * dt
                    self.pos_x += displacement * math.cos(self.current_yaw)
                    self.pos_y += displacement * math.sin(self.current_yaw)

        self.last_odom_time = now
        self.odom_ok = True

    def cb_imu(self, msg):
        q = msg.orientation
        _, _, self.current_yaw = tf_transformations.euler_from_quaternion(
            (q.x, q.y, q.z, q.w))
        self.imu_ok = True

    def cb_active(self, msg):
        self.active = msg.data

    def cb_obstacle(self, msg):
        if msg.data and not self.obstacle:
            self.saved_wp = self.wp_index
            self.stop_screw()                                # ← NEW: وقف السكرو لو فيه عائق
            self.get_logger().info(
                f"🚧 عائق! wp={self.wp_index} "
                f"pos=({self.pos_x:.2f},{self.pos_y:.2f})")

        if not msg.data and self.obstacle:
            self.wp_index = self.saved_wp
            self.state = STATE_SETTLE
            self.settle_start = (
                self.get_clock().now().nanoseconds / 1e9)
            self.get_logger().info(
                f"🟢 العائق اتشال! wp={self.wp_index} "
                f"pos=({self.pos_x:.2f},{self.pos_y:.2f}) "
                f"yaw={math.degrees(self.current_yaw):.1f}° "
                f"— settling {SETTLE_DURATION:.0f}s...")

        self.obstacle = msg.data

    def dist_to_target(self):
        tx, ty, *_ = WAYPOINTS[self.wp_index]
        dx = tx - self.pos_x
        dy = ty - self.pos_y
        return math.sqrt(dx * dx + dy * dy)

    def loop(self):
        if not self.odom_ok or not self.imu_ok:
            return

        if not self.active or self.obstacle:
            self.stop_screw()                                # ← NEW: وقف السكرو لو مش active
            return

        twist = TwistStamped()
        twist.header.stamp    = self.get_clock().now().to_msg()
        twist.header.frame_id = "Robot_Body"

        tx, ty, wp_angle_deg = WAYPOINTS[self.wp_index]

        # ========== SETTLE ==========
        if self.state == STATE_SETTLE:
            elapsed = (self.get_clock().now().nanoseconds / 1e9
                       - self.settle_start)
            self.get_logger().info(
                f"[SETTLE] ⏳ {elapsed:.1f}s/{SETTLE_DURATION:.0f}s",
                throttle_duration_sec=0.3)

            self.stop_screw()                                # ← NEW: السكرو واقف وقت الـ settle
            self.publish_screw()                             # ← NEW
            self.cmd_pub.publish(twist)

            if elapsed >= SETTLE_DURATION:
                self.get_logger().info("✅ Settled → CALC")
                self.state = STATE_CALC
            return

        # ========== ROTATE_TO_ANGLE ==========
        if self.state == STATE_ROTATE_TO_ANGLE:
            diff = self.wp_target_angle - self.current_yaw
            while diff > math.pi:
                diff -= 2.0 * math.pi
            while diff < -math.pi:
                diff += 2.0 * math.pi

            self.get_logger().info(
                f"[ROTATE_TO_ANGLE] target={math.degrees(self.wp_target_angle):.1f}° "
                f"now={math.degrees(self.current_yaw):.1f}° "
                f"diff={math.degrees(diff):.1f}°",
                throttle_duration_sec=0.3)

            self.stop_screw()                                # ← NEW: السكرو واقف وقت اللف
            self.publish_screw()                             # ← NEW

            if abs(diff) < ANGLE_TOL:
                self.get_logger().info(
                    f"✅ Angle OK → STOP_AT_WP ({WP_ARRIVE_STOP:.0f}s)")
                self.state = STATE_STOP_AT_WP
                self.stop_at_wp_start = (
                    self.get_clock().now().nanoseconds / 1e9)

                # ======== NEW: شغّل السكرو هنا! ========
                self.start_screw()
                # ========================================

                self.cmd_pub.publish(twist)
                return

            if diff > 0:
                twist.twist.angular.z = ANGULAR_SPEED
            else:
                twist.twist.angular.z = -ANGULAR_SPEED

            self.cmd_pub.publish(twist)
            return

        # ========== STOP_AT_WP (السكرو شغال هنا!) ==========
        if self.state == STATE_STOP_AT_WP:
            elapsed = (self.get_clock().now().nanoseconds / 1e9
                       - self.stop_at_wp_start)

            self.get_logger().info(
                f"[STOP_AT_WP] ⏳ {elapsed:.1f}s/{WP_ARRIVE_STOP:.1f}s 🔩 Screw ON",
                throttle_duration_sec=0.3)

            # ======== NEW: ابعت أمر السكرو باستمرار ========
            self.publish_screw()
            # ================================================

            self.cmd_pub.publish(twist)

            if elapsed >= WP_ARRIVE_STOP:
                # ======== NEW: وقّف السكرو أول ما نمشي ========
                self.stop_screw()
                self.publish_screw()
                # ==============================================

                self.reverse_start_x = self.pos_x
                self.reverse_start_y = self.pos_y
                self.get_logger().info(
                    f"✅ Stop done → REVERSE {REVERSE_DISTANCE:.1f}m 🔩 Screw OFF")
                self.state = STATE_REVERSE
            return

        # ========== REVERSE ==========
        if self.state == STATE_REVERSE:
            dx = self.pos_x - self.reverse_start_x
            dy = self.pos_y - self.reverse_start_y
            dist_reversed = math.sqrt(dx * dx + dy * dy)

            self.get_logger().info(
                f"[REVERSE] 🔙 {dist_reversed:.2f}m / {REVERSE_DISTANCE:.1f}m "
                f"pos=({self.pos_x:.2f},{self.pos_y:.2f})",
                throttle_duration_sec=0.3)

            self.stop_screw()                                # ← NEW: تأكيد السكرو واقف
            self.publish_screw()                             # ← NEW

            if dist_reversed >= REVERSE_DISTANCE:
                self.get_logger().info(
                    f"✅ Reverse done → STOP_AFTER_REVERSE ({AFTER_ANGLE_STOP:.1f}s)")
                self.state = STATE_STOP_AFTER_ANGLE
                self.stop_after_angle_start = (
                    self.get_clock().now().nanoseconds / 1e9)
                self.cmd_pub.publish(twist)
                return

            twist.twist.linear.x = -REVERSE_SPEED
            self.cmd_pub.publish(twist)
            return

        # ========== STOP_AFTER_ANGLE ==========
        if self.state == STATE_STOP_AFTER_ANGLE:
            elapsed = (self.get_clock().now().nanoseconds / 1e9
                       - self.stop_after_angle_start)

            self.get_logger().info(
                f"[STOP_AFTER_REVERSE] ⏳ {elapsed:.1f}s/{AFTER_ANGLE_STOP:.1f}s",
                throttle_duration_sec=0.3)

            self.publish_screw()                             # ← NEW: تأكيد السكرو واقف
            self.cmd_pub.publish(twist)

            if elapsed >= AFTER_ANGLE_STOP:
                self.get_logger().info("✅ Done → next waypoint CALC")
                self.wp_index = (self.wp_index + 1) % len(WAYPOINTS)
                self.state = STATE_CALC
            return

        # ========== CALC ==========
        if self.state == STATE_CALC:
            self.stop_screw()                                # ← NEW
            self.publish_screw()                             # ← NEW

            dx = tx - self.pos_x
            dy = ty - self.pos_y
            dist = math.sqrt(dx * dx + dy * dy)
            self.target_angle = math.atan2(dy, dx)

            if dist < DIST_TOL:
                self.pos_x = tx
                self.pos_y = ty
                self.get_logger().info(
                    f"✅ wp {self.wp_index} done! "
                    f"snapped to ({tx:.2f},{ty:.2f})")
                self.wp_target_angle = math.radians(wp_angle_deg)
                self.cmd_pub.publish(twist)
                self.state = STATE_ROTATE_TO_ANGLE
                self.cmd_pub.publish(twist)
                return

            self.get_logger().info(
                f"wp={self.wp_index} "
                f"pos=({self.pos_x:.2f},{self.pos_y:.2f}) "
                f"target=({tx:.2f},{ty:.2f}) "
                f"dist={dist:.2f}m "
                f"need={math.degrees(self.target_angle):.1f}° "
                f"yaw={math.degrees(self.current_yaw):.1f}°")

            self.state = STATE_ROTATE
            self.cmd_pub.publish(twist)
            
        # ========== ROTATE ==========
        elif self.state == STATE_ROTATE:
            self.stop_screw()                                # ← NEW
            self.publish_screw()                             # ← NEW

            twist.twist.angular.z = 0.0
            twist.twist.linear.x = 0.0
            self.cmd_pub.publish(twist)
            diff = self.target_angle - self.current_yaw
            while diff > math.pi:
                diff -= 2.0 * math.pi
            while diff < -math.pi:
                diff += 2.0 * math.pi

            self.get_logger().info(
                f"[ROTATE] need={math.degrees(self.target_angle):.1f}° "
                f"now={math.degrees(self.current_yaw):.1f}° "
                f"diff={math.degrees(diff):.1f}°",
                throttle_duration_sec=0.3)

            if abs(diff) < ANGLE_TOL:
                self.get_logger().info("✅ angle OK — driving")
                self.cmd_pub.publish(twist)
                self.state = STATE_DRIVE
                self.cmd_pub.publish(twist)
                return

            if diff > 0:
                twist.twist.angular.z = ANGULAR_SPEED
            else:
                twist.twist.angular.z = -ANGULAR_SPEED

        # ========== DRIVE ==========
        elif self.state == STATE_DRIVE:
            self.stop_screw()                                # ← NEW
            self.publish_screw()                             # ← NEW

            dist = self.dist_to_target()

            self.get_logger().info(
                f"[DRIVE] pos=({self.pos_x:.2f},{self.pos_y:.2f}) "
                f"target=({tx:.2f},{ty:.2f}) "
                f"dist={dist:.2f}m "
                f"yaw={math.degrees(self.current_yaw):.1f}°",
                throttle_duration_sec=0.3)

            if dist < DIST_TOL:
                self.pos_x = tx
                self.pos_y = ty
                self.get_logger().info(
                    f"✅ wp {self.wp_index} done! "
                    f"snapped to ({tx:.2f},{ty:.2f})")
                self.wp_target_angle = math.radians(wp_angle_deg)
                self.state = STATE_ROTATE_TO_ANGLE
                self.cmd_pub.publish(twist)
                return

            twist.twist.linear.x = LINEAR_SPEED

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(WaypointFollower())
    rclpy.shutdown()

if __name__ == "__main__":
    main()
