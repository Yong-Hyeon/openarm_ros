#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class TesolloDummyJointStatePublisher(Node):
    def __init__(self):
        super().__init__("tesollo_dummy_joint_state_publisher")
        self.pub = self.create_publisher(JointState, "/joint_states", 10)
        self.timer = self.create_timer(0.05, self.publish_joint_states)  # 20 Hz

        # 네 URDF 안의 Tesollo joint 이름에 맞춰서 수정해야 함
        self.joint_names = [
            "rj_dg_1_1",
            "rj_dg_1_2",
            "rj_dg_1_3",
            "rj_dg_1_4",
            "rj_dg_2_1",
            "rj_dg_2_2",
            "rj_dg_2_3",
            "rj_dg_2_4",
            "rj_dg_3_1",
            "rj_dg_3_2",
            "rj_dg_3_3",
            "rj_dg_3_4",
            "rj_dg_4_1",
            "rj_dg_4_2",
            "rj_dg_4_3",
            "rj_dg_4_4",
            "rj_dg_5_1",
            "rj_dg_5_2",
            "rj_dg_5_3",
            "rj_dg_5_4",
        ]

        self.positions = [0.1] * len(self.joint_names)

    def publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = self.positions
        msg.velocity = []
        msg.effort = []
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = TesolloDummyJointStatePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()