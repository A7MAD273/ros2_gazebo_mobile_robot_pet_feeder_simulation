#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from geometry_msgs.msg import TwistStamped
import threading
import tkinter as tk


class StartStopNode(Node):
    def __init__(self):
        super().__init__('start_stop_node')
        self.pub = self.create_publisher(Bool, '/robot_active', 10)
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.active = False
        self.create_timer(0.1, self.publish_state)
        self.get_logger().info("=== Start/Stop GUI Ready ===")

    def publish_state(self):
        msg = Bool()
        msg.data = self.active
        self.pub.publish(msg)

        # لو واقف → ابعت فرملة
        if not self.active:
            brake = TwistStamped()
            brake.header.stamp = self.get_clock().now().to_msg()
            brake.header.frame_id = "Robot_Body"
            self.cmd_pub.publish(brake)


def main():
    rclpy.init()
    node = StartStopNode()

    ros_thread = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    ros_thread.start()

    root = tk.Tk()
    root.title("Sonic Robot Control ASU")
    root.geometry("300x150")

    label = tk.Label(root, text="🔴 STOPPED", font=("Arial", 20))
    label.pack(pady=10)

    def start():
        node.active = True
        label.config(text="🟢 RUNNING")
        node.get_logger().info("🟢 START!")

    def stop():
        node.active = False
        label.config(text="🔴 STOPPED")
        node.get_logger().info("🔴 STOP!")

    btn_frame = tk.Frame(root)
    btn_frame.pack(pady=10)

    tk.Button(btn_frame, text="START", bg="green", fg="white",
              font=("Arial", 14), width=8, command=start).pack(side=tk.LEFT, padx=10)

    tk.Button(btn_frame, text="STOP", bg="red", fg="white",
              font=("Arial", 14), width=8, command=stop).pack(side=tk.LEFT, padx=10)

    root.mainloop()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
