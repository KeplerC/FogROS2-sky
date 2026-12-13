#!/usr/bin/env python3
"""Local closed-loop check of the FogROS2-Sky latency analyzer (`ros2 run fogros2 latency`).

The analyzer (fogros2/fogros2/latency_analyzer.py) is the node that FogROS2-Config runs next
to the application on each benchmark server: it subscribes to a request topic and a response
topic, derives a per-step latency with the "last_response" heuristic (Dex-Net style, the
default) and writes a SkyPilot-callback compatible summary.json into
~/sky_benchmark_dir/sky-callback-<date>/ that `sky bench show` reads.

This script stands in for the robot client and the cloud grasp planner on one machine:
  * client: publishes a sensor_msgs/Image on /gqcnn/image_compressed, waits for the answer,
    then sends the next one (closed loop, DEMO_STEPS requests);
  * planner: answers each image with a geometry_msgs/PoseStamped on /gqcnn/grasp_pose after
    a fixed DEMO_SERVICE_DELAY seconds (emulated compute time).
The analyzer itself must be started separately (see run_demo.sh). At the end, the per-step
latencies measured here are printed; run_demo.sh compares them with summary.json.
"""
import json
import os
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image

STEPS = int(os.environ.get("DEMO_STEPS", "20"))
DELAY = float(os.environ.get("DEMO_SERVICE_DELAY", "0.2"))
WARMUP = float(os.environ.get("DEMO_WARMUP", "3.0"))


class Planner(Node):
    def __init__(self):
        super().__init__("demo_grasp_planner")
        self.pub = self.create_publisher(PoseStamped, "/gqcnn/grasp_pose", 1)
        self.create_subscription(Image, "/gqcnn/image_compressed", self.on_image, 1)

    def on_image(self, msg):
        time.sleep(DELAY)  # emulated grasp-planning compute time
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose.orientation.w = 1.0
        self.pub.publish(pose)


class Client(Node):
    def __init__(self):
        super().__init__("demo_robot_client")
        self.pub = self.create_publisher(Image, "/gqcnn/image_compressed", 1)
        self.create_subscription(PoseStamped, "/gqcnn/grasp_pose", self.on_pose, 1)
        self.answered = threading.Event()
        self.latencies = []
        self.sent = 0.0

    def send(self):
        img = Image()
        img.height, img.width, img.encoding, img.step = 48, 64, "mono8", 64
        img.data = bytes(48 * 64)
        img.header.stamp = self.get_clock().now().to_msg()
        self.answered.clear()
        self.sent = time.time()
        self.pub.publish(img)

    def on_pose(self, _msg):
        self.latencies.append(time.time() - self.sent)
        self.answered.set()


def main():
    rclpy.init()
    planner, client = Planner(), Client()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(planner)
    executor.add_node(client)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    time.sleep(WARMUP)  # discovery with the analyzer node
    lost = 0
    for _ in range(STEPS):
        client.send()
        if not client.answered.wait(timeout=5.0):
            lost += 1
    executor.shutdown()
    rclpy.shutdown()
    lat = client.latencies
    report = {"steps": STEPS, "answered": len(lat), "lost": lost,
              "service_delay": DELAY,
              "mean_latency": sum(lat) / len(lat) if lat else None}
    print("[client] " + json.dumps(report))
    return 0 if lat else 1


if __name__ == "__main__":
    sys.exit(main())
