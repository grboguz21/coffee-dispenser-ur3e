import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
import cv2
import numpy as np
from cv_bridge import CvBridge

class CirclePublisher(Node):
    def __init__(self) -> None:
        super().__init__('circle_detection')
        
        # Log: Düğümün başladığını bildir
        self.get_logger().info('Daire tespit düğümü başlatıldı. Görüntü bekleniyor...')
        
        self.subscription = self.create_subscription(
            Image,
            '/wrist_rgbd_depth_sensor/image_raw',  
            self.image_callback,
            10)
        
        self.image_publisher = self.create_publisher(Image, '/wrist_image_processed', 10)
        self.point_publisher = self.create_publisher(Point, '/detected_circle_center', 10)
        
        self.cv_bridge = CvBridge()
        self.circle_count_prev = 0 # Önceki karedeki daire sayısı

    def image_callback(self, msg: Image) -> None:
        try:            
            cv_image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            
            gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
            gray_blurred = cv2.medianBlur(gray, 5)

            circles = cv2.HoughCircles(
                gray_blurred, 
                cv2.HOUGH_GRADIENT, 
                dp=1.2,          
                minDist=20,      
                param1=75,      
                param2=20,       
                minRadius=5,    
                maxRadius=30     
            )

            if circles is not None:
                circles = np.uint16(np.around(circles))
                current_circle_count = len(circles[0, :])
                
                # Sadece daire sayısı değiştiğinde log yazdır (Terminali kirletmemek için)
                if current_circle_count != self.circle_count_prev:
                    self.get_logger().info(f'Tespit edilen daire sayısı: {current_circle_count}')
                    self.circle_count_prev = current_circle_count
                
                for i in circles[0, :]:
                    center_x, center_y, radius = int(i[0]), int(i[1]), int(i[2])

                    cv2.circle(cv_image, (center_x, center_y), radius, (0, 255, 0), 2)
                    cv2.circle(cv_image, (center_x, center_y), 2, (0, 0, 255), 3)

                    point_msg = Point()
                    point_msg.x = float(center_x)
                    point_msg.y = float(center_y)
                    self.point_publisher.publish(point_msg)
            else:
                if self.circle_count_prev != 0:
                    self.get_logger().warn('Hiç daire tespit edilemedi!')
                    self.circle_count_prev = 0

            processed_img_msg = self.cv_bridge.cv2_to_imgmsg(cv_image, encoding="bgr8")
            self.image_publisher.publish(processed_img_msg)

        except Exception as e:
            self.get_logger().error(f'Görüntü işleme sırasında hata: {str(e)}')

def main(args=None) -> None:
    rclpy.init(args=args)
    node = CirclePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Düğüm kullanıcı tarafından durduruldu.')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()