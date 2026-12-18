"""Show a capture's real robot in the live software stack as another robot id.

Relays a bag's raw SSL-Vision (`ros2 bag play ... --remap
/vision_messages:=/ghost/vision_messages`) into the live `/vision_messages`,
keeping only the captured robot, relabelled as an unused id and restamped with
the current time, so the live vision filter tracks it like any other robot and
the UI draws it next to the simulated robot. (Remapping the bag's filtered
`/blue_team/robot<R>` onto another id does not work: the live vision filter
publishes every id, unseen ones as not visible, and the two publishers
alternate.)

    python3 ghost_vision.py [--robot 2] [--as-id 8] [--team blue]
    ros2 bag play BAG --topics /robot_motion_commands/robot2 /vision_messages \\
        --remap /vision_messages:=/ghost/vision_messages
"""

from __future__ import annotations

import argparse

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from ssl_league_msgs.msg import VisionWrapper


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", type=int, default=2, help="captured robot id")
    ap.add_argument("--as-id", type=int, default=8, help="id to show it as (not used by the simulation)")
    ap.add_argument("--team", choices=["blue", "yellow"], default="blue")
    ap.add_argument("--input", default="/ghost/vision_messages")
    ap.add_argument("--output", default="/vision_messages")
    args = ap.parse_args()

    rclpy.init()
    node = Node("ghost_vision")
    pub = node.create_publisher(VisionWrapper, args.output,
                                QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    field = "robots_blue" if args.team == "blue" else "robots_yellow"
    count = [0]

    def on_vision(msg: VisionWrapper):
        out = VisionWrapper()
        now = node.get_clock().now().to_msg()
        for det in msg.detection:
            robots = [r for r in getattr(det, field) if r.robot_id == args.robot]
            if not robots:
                continue
            for r in robots:
                r.robot_id = args.as_id
            det.balls = []
            det.robots_blue = robots if args.team == "blue" else []
            det.robots_yellow = robots if args.team == "yellow" else []
            det.t_capture = now
            det.t_sent = now
            out.detection.append(det)
        if out.detection:
            pub.publish(out)
            count[0] += 1
            if count[0] % 300 == 1:
                node.get_logger().info(f"relayed {count[0]} frames")

    node.create_subscription(VisionWrapper, args.input, on_vision, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
