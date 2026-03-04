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
        self.get_logger().info("Alberto'nun verileriyle Static Transform Publisher başlatıldı...")

    def publish_static_transform(self) -> None:
        static_transform_stamped = TransformStamped()
        
        # Zaman damgası ve Frame ID'ler
        static_transform_stamped.header.stamp = self.get_clock().now().to_msg()
        static_transform_stamped.header.frame_id = 'base_link'
        
        # Alberto'nun verilerini senin servisinin beklediği frame ismine bağlıyoruz
        static_transform_stamped.child_frame_id = 'D415_link' 

        # Translation (Alberto'nun paylaştığı: X, Y, Z)
        # Daha uzak (-0.408) ve daha yüksek (0.395) bir konum
        # Translation (Düzeltilmiş Değerler)
        static_transform_stamped.transform.translation.x = -0.375
        # Markerlar y'de 7cm ilerideyse, y değerini -0.260'dan -0.190'a çekiyoruz
        static_transform_stamped.transform.translation.y = -0.450
        static_transform_stamped.transform.translation.z = 0.395

        # Rotation (Alberto'nun paylaştığı: Quaternion xyzw)
        # Bu değerler kameranın gerçek ortamdaki bakış açısını temsil eder
        static_transform_stamped.transform.rotation.x = -0.112
        static_transform_stamped.transform.rotation.y = 0.111
        static_transform_stamped.transform.rotation.z = 0.215
        static_transform_stamped.transform.rotation.w = 0.210

        # Dönüşümü yayınla
        self.broadcaster.sendTransform(static_transform_stamped)
        self.get_logger().info("---------------------------------------------------------")
        self.get_logger().info(f"Yayınlanan TF: {static_transform_stamped.header.frame_id} -> {static_transform_stamped.child_frame_id}")
        self.get_logger().info(f"Konum: x={static_transform_stamped.transform.translation.x}, y={static_transform_stamped.transform.translation.y}, z={static_transform_stamped.transform.translation.z}")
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