#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import tf2_ros
import math
import time
import threading
import json
import os
import sys
from flask import Flask, request, jsonify, Response

try:
    import cv2
    CV2_AVAILABLE = True
except ImportError:
    CV2_AVAILABLE = False

from gopigo3 import GoPiGo3

class GoPiGo3Controller(Node):
    def __init__(self):
        super().__init__('gopigo3_controller')
        self.load_calibration_constants()
        self.gpg = GoPiGo3()
        self.gpg.reset_motor_encoder(self.gpg.MOTOR_LEFT)
        self.gpg.reset_motor_encoder(self.gpg.MOTOR_RIGHT)

        # Odométrie
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_left_ticks = 0
        self.last_right_ticks = 0

        self.odom_timer = self.create_timer(0.05, self.odometry_update)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Mouvement
        self.move_target = None
        self.move_start_x = 0.0
        self.move_start_y = 0.0
        self.move_start_theta = 0.0
        self.move_done = True
        self.move_tolerance = 0.02
        self.angle_accumulated = 0.0

        # Paramètres moteurs (ajuster signe si nécessaire)
        self.forward_speed = -200
        self.backward_speed = 200
        self.rotate_speed = 150

        # Arène (optionnelle)
        self.arena_enabled = False

        # Interface web
        self.state = "IDLE"
        self.target_color = None
        self.last_area = 0.0
        self.cubes = {"red": 0, "green": 0, "blue": 0, "yellow": 0}
        self.total_cubes = 0

        # Caméra
        self.cap = None
        if CV2_AVAILABLE:
            try:
                self.cap = cv2.VideoCapture(0)
                if not self.cap.isOpened():
                    self.get_logger().warn("Caméra introuvable")
                    self.cap = None
            except:
                pass

        # Flask
        self.flask_app = Flask(__name__, static_folder=None)
        self.setup_flask_routes()
        self.flask_thread = threading.Thread(target=self.run_flask, daemon=True)
        self.flask_thread.start()
        time.sleep(0.5)
        self.get_logger().info("GoPiGo3 Controller démarré – interface sur port 5000")

    def load_calibration_constants(self):
        try:
            with open('/tmp/gopigo3_calibration.txt', 'r') as f:
                for line in f:
                    if 'TICKS_PER_METER' in line:
                        self.ticks_per_meter = float(line.split('=')[1].strip())
                    elif 'TICKS_PER_360' in line:
                        self.ticks_per_360 = float(line.split('=')[1].strip())
                    elif 'WHEEL_BASE' in line:
                        self.wheel_base = float(line.split('=')[1].strip())
        except FileNotFoundError:
            self.get_logger().error("Fichier calibration introuvable. Lancez calibration.py d'abord.")
            sys.exit(1)
        self.distance_per_tick = 1.0 / self.ticks_per_meter

    def odometry_update(self):
        left_ticks = self.gpg.get_motor_encoder(self.gpg.MOTOR_LEFT)
        right_ticks = self.gpg.get_motor_encoder(self.gpg.MOTOR_RIGHT)
        dl = (left_ticks - self.last_left_ticks) * self.distance_per_tick
        dr = (right_ticks - self.last_right_ticks) * self.distance_per_tick
        self.last_left_ticks = left_ticks
        self.last_right_ticks = right_ticks

        d = (dl + dr) / 2.0
        dth = (dr - dl) / self.wheel_base

        self.x += d * math.cos(self.theta + dth/2.0)
        self.y += d * math.sin(self.theta + dth/2.0)
        self.theta += dth
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        # Publication Odometry
        odom_msg = Odometry()
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'
        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.orientation.z = math.sin(self.theta/2.0)
        odom_msg.pose.pose.orientation.w = math.cos(self.theta/2.0)
        self.odom_pub.publish(odom_msg)

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = math.sin(self.theta/2.0)
        t.transform.rotation.w = math.cos(self.theta/2.0)
        self.tf_broadcaster.sendTransform(t)

        # Contrôle en boucle fermée
        if not self.move_done and self.move_target:
            if self.move_target[0] == 'forward':
                dist_done = math.hypot(self.x - self.move_start_x, self.y - self.move_start_y)
                remaining = self.move_target[1] - dist_done
                if remaining <= self.move_tolerance:
                    self.stop_motors()
                    self.move_done = True
                else:
                    self.set_motor_speed(self.forward_speed, self.forward_speed)
            elif self.move_target[0] == 'backward':
                dist_done = math.hypot(self.x - self.move_start_x, self.y - self.move_start_y)
                remaining = self.move_target[1] - dist_done
                if remaining <= self.move_tolerance:
                    self.stop_motors()
                    self.move_done = True
                else:
                    self.set_motor_speed(self.backward_speed, self.backward_speed)
            elif self.move_target[0] == 'rotate':
                self.angle_accumulated += dth
                angle_done = abs(self.angle_accumulated)
                angle_target = abs(self.move_target[1])
                remaining = angle_target - angle_done
                if remaining <= self.move_tolerance:
                    self.stop_motors()
                    self.move_done = True
                else:
                    if self.move_target[1] > 0:
                        self.set_motor_speed(-self.rotate_speed, self.rotate_speed)
                    else:
                        self.set_motor_speed(self.rotate_speed, -self.rotate_speed)

    def move_forward(self, distance_m):
        if not self.move_done:
            self.stop_motors()
            time.sleep(0.05)
        self.move_target = ('forward', distance_m)
        self.move_start_x = self.x
        self.move_start_y = self.y
        self.move_done = False
        return True

    def move_backward(self, distance_m):
        if not self.move_done:
            self.stop_motors()
            time.sleep(0.05)
        self.move_target = ('backward', distance_m)
        self.move_start_x = self.x
        self.move_start_y = self.y
        self.move_done = False
        return True

    def rotate(self, angle_rad):
        if not self.move_done:
            self.stop_motors()
            time.sleep(0.05)
        self.move_target = ('rotate', angle_rad)
        self.move_start_theta = self.theta
        self.angle_accumulated = 0.0
        self.move_done = False
        return True

    def stop_motors(self):
        self.gpg.set_motor_dps(self.gpg.MOTOR_LEFT, 0)
        self.gpg.set_motor_dps(self.gpg.MOTOR_RIGHT, 0)
        self.move_target = None
        self.move_done = True

    def set_motor_speed(self, left_dps, right_dps):
        self.gpg.set_motor_dps(self.gpg.MOTOR_LEFT, left_dps)
        self.gpg.set_motor_dps(self.gpg.MOTOR_RIGHT, right_dps)

    def setup_flask_routes(self):
        @self.flask_app.route('/')
        def index():
            html_path = os.path.join(os.path.dirname(__file__), 'web', 'dashboard.html')
            with open(html_path, 'r') as f:
                return f.read()

        @self.flask_app.route('/api/state')
        def api_state():
            return jsonify({
                "state": {
                    "state": self.state,
                    "target": self.target_color,
                    "last_area": self.last_area,
                    "total": self.total_cubes
                },
                "imu": math.degrees(self.theta),
                "sorted": self.cubes
            })

        @self.flask_app.route('/api/frame')
        def api_frame():
            if CV2_AVAILABLE and self.cap is not None:
                ret, frame = self.cap.read()
                if ret:
                    _, buffer = cv2.imencode('.jpg', frame)
                    return Response(buffer.tobytes(), mimetype='image/jpeg')
            return Response(status=204)

        @self.flask_app.route('/api/command', methods=['POST'])
        def api_command():
            cmd = request.json
            if not cmd:
                return jsonify({"error": "no command"}), 400
            typ = cmd.get('type')
            if typ == 'forward':
                dist = float(cmd.get('distance', 0.5))
                self.move_forward(dist)
                return jsonify({"status": "ok"}), 200
            elif typ == 'backward':
                dist = float(cmd.get('distance', 0.5))
                self.move_backward(dist)
                return jsonify({"status": "ok"}), 200
            elif typ == 'rotate':
                angle = float(cmd.get('angle', 90))
                self.rotate(math.radians(angle))
                return jsonify({"status": "ok"}), 200
            elif typ == 'stop':
                self.stop_motors()
                return jsonify({"status": "ok"}), 200
            elif typ == 'set_state':
                self.state = cmd.get('state', 'IDLE')
                self.target_color = cmd.get('target')
                return jsonify({"status": "ok"}), 200
            elif typ == 'set_cubes':
                self.cubes.update(cmd.get('cubes', {}))
                self.total_cubes = sum(self.cubes.values())
                return jsonify({"status": "ok"}), 200
            else:
                return jsonify({"error": "unknown command"}), 400

    def run_flask(self):
        self.flask_app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False, threaded=True)

    def destroy_node(self):
        if self.cap:
            self.cap.release()
        self.stop_motors()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = GoPiGo3Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()