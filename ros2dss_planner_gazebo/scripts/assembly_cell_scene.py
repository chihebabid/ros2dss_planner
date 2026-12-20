#!/usr/bin/env python3
"""Shows the markings of the assembly cell in Gazebo: the boxes follow the tokens, and the arm follows the boxes.

It only illustrates the states published by the robot_nodes: nothing depends on it.
"""
import math
import queue
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.double_pb2 import Double
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros2dss_planner_msgs.msg import RobotState

# As in worlds/assembly_cell.sdf
WORLD = '/world/assembly_cell'
ARM_Y = 0.55
TABLE = (0.0, 0.0, 0.525)
BOXES = 3  # Of each kind; they are used again and again


def store(box):
    return (3.75, -1.95 + 0.35 * box, 0.53)


def depot(box):
    return (-3.75, 1.25 + 0.35 * box, 0.53)


class Scene(Node):

    def __init__(self):
        super().__init__('assembly_cell_scene')
        self.gz = GzNode()
        self.slew = self.gz.advertise('/arm/slew', Double)
        self.positions = {}
        self.gz.subscribe(Pose_V, WORLD + '/dynamic_pose/info', self.on_poses)
        self.places = {}
        self.changes = queue.Queue()
        self.parts = self.products = 0  # Used until now
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for robot in ('supplier', 'arm', 'shipper'):
            self.create_subscription(RobotState, f'/{robot}/state', lambda m, r=robot: self.on_state(r, set(m.places)), qos)

    def on_poses(self, message):
        for pose in message.pose:
            if pose.name in ('supplier', 'shipper'):
                self.positions[pose.name] = (pose.position.x, pose.position.y)

    def on_state(self, robot, places):
        if robot in self.places:
            for place in places - self.places[robot]:
                self.changes.put((robot, place))
        self.places[robot] = places

    def on_robot(self, robot):
        x, y = self.positions.get(robot, (0.0, 0.0))
        return (x, y, 0.575)

    def put(self, box, position):
        pose = Pose()
        pose.name = box
        pose.position.x, pose.position.y, pose.position.z = position
        pose.orientation.w = 1.0
        self.gz.request(WORLD + '/set_pose', pose, Pose, Boolean, 1000)

    def turn(self, angle):
        message = Double()
        message.data = angle
        self.slew.publish(message)

    def wait(self, duration):
        end = time.monotonic() + duration
        while (left := end - time.monotonic()) > 0:
            rclpy.spin_once(self, timeout_sec=left)

    def move(self, box, start, end, arm=False):
        """Start and end are functions, since the robots may move."""
        begin = time.monotonic()
        ratio = 0.0
        while ratio < 1:
            ratio = min(1.0, (time.monotonic() - begin) / 1.1)
            s = ratio * ratio * (3 - 2 * ratio)
            x, y, z = (a + (b - a) * s for a, b in zip(start(), end()))
            self.put(box, (x, y, z + 0.25 * math.sin(math.pi * s)))
            if arm:
                angle = math.atan2(y - ARM_Y, x)
                self.turn(angle if angle < math.pi / 2 else angle - 2 * math.pi)  # By the south
            self.wait(0.03)
        if arm:
            self.turn(-math.pi / 2)

    def show(self, robot, place):
        part, product = self.parts % BOXES, self.products % BOXES
        if (robot, place) == ('supplier', 'loaded'):
            self.move(f'part_{part}', lambda: store(part), lambda: self.on_robot('supplier'))
        elif (robot, place) == ('arm', 'has_part'):
            self.move(f'part_{part}', lambda: self.on_robot('supplier'), lambda: TABLE, True)
        elif (robot, place) == ('arm', 'has_product'):
            self.put(f'part_{part}', (20.0 + part, 22.0, 0.12))  # Out of sight
            self.put(f'product_{product}', TABLE)
            self.parts += 1
        elif (robot, place) == ('shipper', 'loaded'):
            self.move(f'product_{product}', lambda: TABLE, lambda: self.on_robot('shipper'), True)
        elif (robot, place) == ('shipper', 'empty'):
            self.move(f'product_{product}', lambda: self.on_robot('shipper'), lambda: depot(product))
            self.products += 1

    def run(self):
        while rclpy.ok():
            self.wait(0.1)
            while not self.changes.empty():
                self.show(*self.changes.get())
            working = 'has_part' in self.places.get('arm', ())
            self.turn(-math.pi / 2 + (0.22 * math.sin(5 * time.monotonic()) if working else 0.0))


def main():
    rclpy.init()
    try:
        Scene().run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
