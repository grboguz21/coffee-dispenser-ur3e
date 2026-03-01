import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os

class ImageFrameSaver(Node):
    def __init__(self):
        super().__init__('image_frame_saver')

        # SABİT AYARLAR
        self.image_topic = '/D415/color/image_raw'
        self.save_dir = '/home/user/ros2_ws/src/surface_detector/frames'
        self.num_frames = 10

        os.makedirs(self.save_dir, exist_ok=True)

        self.bridge = CvBridge()
        self.frame_count = 0

        self.subscription = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            10
        )

        self.get_logger().info(
            f'{self.image_topic} topic’inden {self.num_frames} frame kaydedilecek.'
        )

    def image_callback(self, msg):
        if self.frame_count >= self.num_frames:
            self.get_logger().info('10 frame alındı. Node kapatılıyor.')
            rclpy.shutdown()
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8'
            )

            filename = os.path.join(
                self.save_dir,
                f'frame_12{self.frame_count:03d}.png'
            )

            cv2.imwrite(filename, cv_image)
            self.get_logger().info(f'Kaydedildi: {filename}')

            self.frame_count += 1

        except Exception as e:
            self.get_logger().error(f'Frame kaydetme hatası: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = ImageFrameSaver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
