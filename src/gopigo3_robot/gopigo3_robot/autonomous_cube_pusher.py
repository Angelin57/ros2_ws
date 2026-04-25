#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import json
import os
import requests

class AutonomousCubePusher(Node):
    def __init__(self):
        super().__init__('autonomous_cube_pusher')
        self.get_logger().info("Démarrage du nœud autonome")

        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)

        self.robot_ip = self.declare_parameter('robot_ip', 'localhost').value
        self.robot_port = self.declare_parameter('robot_port', 5000).value
        self.controller_url = f"http://{self.robot_ip}:{self.robot_port}"

        color_file = os.path.join(os.path.dirname(__file__), '..', 'colors_hsv.json')
        with open(color_file, 'r') as f:
            self.color_ranges = json.load(f)

        self.state = "IDLE"
        self.target_color = None
        self.target_cx = None
        self.target_area = 0
        self.search_timer = None
        self.search_angle = 0
        self.consecutive_no_detection = 0

        self.CENTER_TOLERANCE = 20
        self.APPROACH_AREA = 15000
        self.PUSH_DISTANCE = 0.15
        self.BACKUP_DISTANCE = 0.20

        self.cubes = {"red": 0, "green": 0, "blue": 0, "yellow": 0}
        self.total_cubes = 0

        self.state_check_timer = self.create_timer(1.0, self.check_controller_state)
        self.get_logger().info("AutonomousCubePusher prêt")

    def check_controller_state(self):
        try:
            resp = requests.get(f"{self.controller_url}/api/state", timeout=1)
            data = resp.json()
            ctrl_state = data['state']['state']
            ctrl_target = data['state']['target']
            if ctrl_state == "IDLE" and self.state != "IDLE":
                self.stop_autonomous()
            elif ctrl_state == "CHERCHER" and ctrl_target and ctrl_target != self.target_color:
                self.start_autonomous_mode(ctrl_target)
        except Exception:
            pass

    def start_autonomous_mode(self, color_name):
        if self.state != "IDLE":
            return
        if color_name not in self.color_ranges:
            self.get_logger().error(f"Couleur {color_name} inconnue")
            return
        self.target_color = color_name
        self.state = "CHERCHER"
        self.consecutive_no_detection = 0
        self.get_logger().info(f"=== Mode autonome pour {color_name} ===")
        self.start_searching()

    def stop_autonomous(self):
        if self.state != "IDLE":
            self.stop_searching()
            self.state = "IDLE"
            self.target_color = None
            self.send_command("stop")
            self.get_logger().info("Mode autonome arrêté")

    def start_searching(self):
        if self.search_timer:
            return
        self.search_angle = 0
        self.search_timer = self.create_timer(0.8, self.search_rotate_step)

    def search_rotate_step(self):
        if self.state != "CHERCHER":
            self.stop_searching()
            return
        self.send_command("rotate", angle=15)
        self.search_angle += 15
        if self.search_angle >= 360:
            self.stop_searching()
            self.state = "IDLE"
            self.target_color = None
            self.get_logger().warn("Tour complet sans trouver le cube")

    def stop_searching(self):
        if self.search_timer:
            self.search_timer.cancel()
            self.search_timer = None
        self.send_command("stop")

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            if self.state != "IDLE":
                self.detect_and_act(cv_image)
        except Exception as e:
            self.get_logger().error(f"Erreur image: {e}")

    def detect_and_act(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        ranges = self.color_ranges[self.target_color]
        if 'lower1' in ranges:
            mask1 = cv2.inRange(hsv, np.array(ranges['lower1']), np.array(ranges['upper1']))
            mask2 = cv2.inRange(hsv, np.array(ranges['lower2']), np.array(ranges['upper2']))
            mask = cv2.bitwise_or(mask1, mask2)
        else:
            mask = cv2.inRange(hsv, np.array(ranges['lower']), np.array(ranges['upper']))

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            largest = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest)
            if area > 1000:
                M = cv2.moments(largest)
                if M["m00"] != 0:
                    cx = int(M["m10"] / M["m00"])
                    self.target_cx = cx
                    self.target_area = area
                    self.consecutive_no_detection = 0
                    self.execute_state_action()
                    return
        self.consecutive_no_detection += 1
        if self.consecutive_no_detection > 3 and self.state != "CHERCHER":
            self.state = "CHERCHER"
            self.start_searching()

    def execute_state_action(self):
        if self.state == "CHERCHER":
            self.stop_searching()
            self.state = "ALIGNER"
        elif self.state == "ALIGNER":
            self.align_to_cube()
        elif self.state == "APPROCHER":
            self.approach_cube()
        elif self.state == "POUSSER":
            self.push_cube()
        elif self.state == "RETOUR":
            self.backup_and_finish()

    def align_to_cube(self):
        error = 320 - self.target_cx
        if abs(error) > self.CENTER_TOLERANCE:
            angle_deg = max(-30, min(30, error * 0.3))
            self.send_command("rotate", angle=angle_deg)
        else:
            self.state = "APPROCHER"

    def approach_cube(self):
        if self.target_area < self.APPROACH_AREA:
            self.send_command("forward", distance=0.10)
        else:
            self.state = "POUSSER"

    def push_cube(self):
        self.send_command("forward", distance=self.PUSH_DISTANCE)
        import time
        time.sleep(0.5)
        self.send_command("backward", distance=self.BACKUP_DISTANCE)
        self.update_cube_counter()
        self.state = "RETOUR"

    def backup_and_finish(self):
        self.state = "IDLE"
        self.target_color = None

    def update_cube_counter(self):
        if self.target_color in self.cubes:
            self.cubes[self.target_color] += 1
            self.total_cubes = sum(self.cubes.values())
            self.send_command("set_cubes", cubes=self.cubes)
            self.get_logger().info(f"Cube {self.target_color} compté (total {self.total_cubes})")

    def send_command(self, cmd_type, **kwargs):
        payload = {"type": cmd_type}
        payload.update(kwargs)
        try:
            requests.post(f"{self.controller_url}/api/command", json=payload, timeout=2)
        except Exception:
            pass

def main(args=None):
    rclpy.init(args=args)
    node = AutonomousCubePusher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()