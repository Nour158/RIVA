"""Stand-in supervisor heartbeat on /riva/heartbeat (std_msgs/Header, 5 Hz).

The safety arbiter only allows AUTO commands while this heartbeat is alive.
On the robot the mission manager / ground-station link (Team B) owns the
heartbeat; this node exists so the simulation can run before that is ready.
Stop it (Ctrl-C) to test the "lost heartbeat" behaviour.

UNVERIFIED IN ROS (not executed here).
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Header


class HeartbeatNode(Node):
    def __init__(self) -> None:
        super().__init__("riva_supervisor_heartbeat")
        self.pub = self.create_publisher(Header, "/riva/heartbeat", 10)
        self.create_timer(0.2, self.tick)

    def tick(self) -> None:
        h = Header()
        h.stamp = self.get_clock().now().to_msg()
        h.frame_id = "supervisor_standin"
        self.pub.publish(h)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HeartbeatNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
