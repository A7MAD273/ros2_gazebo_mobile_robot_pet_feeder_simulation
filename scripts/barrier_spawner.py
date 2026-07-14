#!/usr/bin/env python3
import math, subprocess, threading, time, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

busy = False

def go():
    global busy
    subprocess.run(
      'ros2 run ros_gz_sim create -world my_world -name b -x 1.5 -y 0.5 -z 0 -string '
      '\'<sdf version="1.7"><model name="b"><static>true</static>'

      # ── Ghost body (white-blue cylinder) ──
      '<link name="body"><pose>0 0 0.4 0 0 0</pose>'
      '<collision name="c"><geometry><cylinder><radius>0.2</radius><length>0.6</length></cylinder></geometry></collision>'
      '<visual name="v"><geometry><cylinder><radius>0.2</radius><length>0.6</length></cylinder></geometry>'
      '<material><ambient>0.9 0.9 1 1</ambient><diffuse>0.85 0.85 0.95 0.9</diffuse>'
      '<emissive>0.15 0.15 0.25 1</emissive></material></visual></link>'

      # ── Rounded head (sphere) ──
      '<link name="head"><pose>0 0 0.75 0 0 0</pose>'
      '<collision name="c"><geometry><sphere><radius>0.2</radius></sphere></geometry></collision>'
      '<visual name="v"><geometry><sphere><radius>0.2</radius></sphere></geometry>'
      '<material><ambient>0.9 0.9 1 1</ambient><diffuse>0.85 0.85 0.95 0.9</diffuse>'
      '<emissive>0.15 0.15 0.25 1</emissive></material></visual></link>'

      # ── Left eye (white sphere, facing -X) ──
      '<link name="le"><pose>-0.16 -0.07 0.78 0 0 0</pose>'
      '<visual name="v"><geometry><sphere><radius>0.045</radius></sphere></geometry>'
      '<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual></link>'

      # ── Right eye (white sphere, facing -X) ──
      '<link name="re"><pose>-0.16 0.07 0.78 0 0 0</pose>'
      '<visual name="v"><geometry><sphere><radius>0.045</radius></sphere></geometry>'
      '<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual></link>'

      # ── Left pupil (dark, pushed further -X) ──
      '<link name="lp"><pose>-0.2 -0.07 0.78 0 0 0</pose>'
      '<visual name="v"><geometry><sphere><radius>0.025</radius></sphere></geometry>'
      '<material><ambient>0.05 0.05 0.2 1</ambient><diffuse>0.05 0.05 0.2 1</diffuse></material></visual></link>'

      # ── Right pupil ──
      '<link name="rp"><pose>-0.2 0.07 0.78 0 0 0</pose>'
      '<visual name="v"><geometry><sphere><radius>0.025</radius></sphere></geometry>'
      '<material><ambient>0.05 0.05 0.2 1</ambient><diffuse>0.05 0.05 0.2 1</diffuse></material></visual></link>'

      # ── Open mouth (dark cylinder, rotated around Y to face -X) ──
      '<link name="mo"><pose>-0.18 0 0.65 0 1.5708 0</pose>'
      '<visual name="v"><geometry><cylinder><radius>0.03</radius><length>0.04</length></cylinder></geometry>'
      '<material><ambient>0.05 0.05 0.2 1</ambient><diffuse>0.05 0.05 0.2 1</diffuse></material></visual></link>'

      # ── Wavy bottom tails (5 spheres, rotated positions) ──
      '<link name="t1"><pose>-0.08 -0.12 0.08 0 0 0</pose>'
      '<visual name="v"><geometry><sphere><radius>0.08</radius></sphere></geometry>'
      '<material><ambient>0.9 0.9 1 1</ambient><diffuse>0.85 0.85 0.95 0.9</diffuse>'
      '<emissive>0.15 0.15 0.25 1</emissive></material></visual></link>'

      '<link name="t2"><pose>-0.08 0.12 0.05 0 0 0</pose>'
      '<visual name="v"><geometry><sphere><radius>0.08</radius></sphere></geometry>'
      '<material><ambient>0.9 0.9 1 1</ambient><diffuse>0.85 0.85 0.95 0.9</diffuse>'
      '<emissive>0.15 0.15 0.25 1</emissive></material></visual></link>'

      '<link name="t3"><pose>0 0 0.04 0 0 0</pose>'
      '<visual name="v"><geometry><sphere><radius>0.08</radius></sphere></geometry>'
      '<material><ambient>0.9 0.9 1 1</ambient><diffuse>0.85 0.85 0.95 0.9</diffuse>'
      '<emissive>0.15 0.15 0.25 1</emissive></material></visual></link>'

      '<link name="t4"><pose>0.08 -0.12 0.06 0 0 0</pose>'
      '<visual name="v"><geometry><sphere><radius>0.08</radius></sphere></geometry>'
      '<material><ambient>0.9 0.9 1 1</ambient><diffuse>0.85 0.85 0.95 0.9</diffuse>'
      '<emissive>0.15 0.15 0.25 1</emissive></material></visual></link>'

      '<link name="t5"><pose>0.08 0.12 0.08 0 0 0</pose>'
      '<visual name="v"><geometry><sphere><radius>0.08</radius></sphere></geometry>'
      '<material><ambient>0.9 0.9 1 1</ambient><diffuse>0.85 0.85 0.95 0.9</diffuse>'
      '<emissive>0.15 0.15 0.25 1</emissive></material></visual></link>'

      # ── Left arm (extends -Y, angled toward -X) ──
      '<link name="la"><pose>0 -0.28 0.5 0 0 1.87</pose>'
      '<visual name="v"><geometry><box><size>0.15 0.07 0.07</size></box></geometry>'
      '<material><ambient>0.9 0.9 1 1</ambient><diffuse>0.85 0.85 0.95 0.9</diffuse>'
      '<emissive>0.15 0.15 0.25 1</emissive></material></visual></link>'

      # ── Right arm (extends +Y, angled toward -X) ──
      '<link name="ra"><pose>0 0.28 0.5 0 0 1.27</pose>'
      '<visual name="v"><geometry><box><size>0.15 0.07 0.07</size></box></geometry>'
      '<material><ambient>0.9 0.9 1 1</ambient><diffuse>0.85 0.85 0.95 0.9</diffuse>'
      '<emissive>0.15 0.15 0.25 1</emissive></material></visual></link>'

      '</model></sdf>\'',
      shell=True
    )
    time.sleep(5); subprocess.run("gz service -s /world/my_world/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 --req 'name: \"b\" type: 2'", shell=True)
    time.sleep(20); busy = False

def cb(msg):
    global busy
    if not busy and math.hypot(msg.pose.pose.position.x-1.5, msg.pose.pose.position.y-0.5) <= 1.2:
        busy = True; threading.Thread(target=go, daemon=True).start()

rclpy.init(); n = Node("b"); n.create_subscription(Odometry, "/diff_drive_controller/odom", cb, 10)
rclpy.spin(n)
