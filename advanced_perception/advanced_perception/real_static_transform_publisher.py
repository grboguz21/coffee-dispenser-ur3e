#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
import tf2_ros

class StaticTransformPublisher(Node):
    def __init__(self) -> None:
        # Node ismini belirledik
        super().__init__('static_transform_publisher_node')
        # Static broadcaster tanımladık
        self.broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        self.get_logger().info("Static Transform Publisher is started...")

    def publish_static_transform(self) -> None:
        static_transform_stamped = TransformStamped()
        
        # Zaman damgası ve Frame ID'ler
        static_transform_stamped.header.stamp = self.get_clock().now().to_msg()
        static_transform_stamped.header.frame_id = 'base_link'
        
        static_transform_stamped.child_frame_id = 'D415_link' 

        static_transform_stamped.transform.translation.x = -0.375
        static_transform_stamped.transform.translation.y = -0.450
        static_transform_stamped.transform.translation.z = 0.395

        static_transform_stamped.transform.rotation.x = -0.112
        static_transform_stamped.transform.rotation.y = 0.111
        static_transform_stamped.transform.rotation.z = 0.215
        static_transform_stamped.transform.rotation.w = 0.210

        # Dönüşümü yayınla
        self.broadcaster.sendTransform(static_transform_stamped)
        self.get_logger().info("---------------------------------------------------------")
        self.get_logger().info(f"TF: {static_transform_stamped.header.frame_id} -> {static_transform_stamped.child_frame_id}")
        self.get_logger().info(f"Location: x={static_transform_stamped.transform.translation.x}, y={static_transform_stamped.transform.translation.y}, z={static_transform_stamped.transform.translation.z}")
        self.get_logger().info("---------------------------------------------------------")

def main(args=None) -> None:
    rclpy.init(args=args)
    node = StaticTransformPublisher()
    node.publish_static_transform()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()