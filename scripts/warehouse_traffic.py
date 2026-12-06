"""Drive the simulated pallet carriers and relay onboard lidar to the flight process."""
import math
import socket
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

from carrier_routes import CARRIERS

from inspection_link import send_message, SCAN
from lidar_scan import horizontal_ranges


def main():
    node = Node()
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    latest = None

    def on_scan(msg):
        nonlocal latest
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        latest = stamp
        ranges = horizontal_ranges(msg).round(3).tolist()
        send_message(sender, SCAN, {"stamp": stamp, "received": time.monotonic(),
                                    "start": msg.angle_min, "step": msg.angle_step,
                                    "ranges": ranges})

    node.subscribe(LaserScan, "/warehouse_inspection/lidar", on_scan)
    fleet = Pose_V()
    for route in CARRIERS:
        pose = fleet.pose.add(name=route.name)
        pose.orientation.w = math.cos(route.yaw/2)
        pose.orientation.z = math.sin(route.yaw/2)
    last_success = time.monotonic()
    previous = None
    while True:
        stamp = latest
        if stamp is not None and stamp != previous:
            for route, pose in zip(CARRIERS, fleet.pose):
                pose.position.x, pose.position.y = route.xy(stamp)
            ok, reply = node.request("/world/warehouse_inspection/set_pose_vector", fleet,
                                     Pose_V, Boolean, 300)
            if ok and reply.data:
                previous = stamp
                last_success = time.monotonic()
            elif time.monotonic() - last_success > 15:
                raise RuntimeError("Gazebo could not move the crossing carrier for 15 seconds")
        time.sleep(0.04)


if __name__ == "__main__":
    main()
