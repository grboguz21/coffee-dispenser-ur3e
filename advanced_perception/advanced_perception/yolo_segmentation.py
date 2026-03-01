#!/usr/bin/env python3
from ultralytics import YOLO
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from custom_msgs.msg import SegmentationResult, Yolov8Segmentation
import numpy as np
import cv2
import os
import ultralytics


bridge = CvBridge()

class YoloSegmentation(Node):
    """ This node publishes segmentation results of YOLOv8 on ROS2 """

    def __init__(self) -> None:
        super().__init__('segmentation')
        # Load pre-trained yolov8n-pose model for instance segmentation
        self.model = YOLO('/home/user/ros2_ws/src/advanced_perception/data/best.pt') 
        self.yolov8_segmentation = Yolov8Segmentation()

        self.subscription = self.create_subscription(
            Image,
            '/D415/color/image_raw',
            self.camera_callback,
            10)

        self.yolov8_pub = self.create_publisher(Yolov8Segmentation, "/Yolov8_segmentation", 1)
        self.img_pub = self.create_publisher(Image, "/segmentation_result", 1)

    def camera_callback(self, data: Image) -> None:
        """Kamera verisini alır, YOLO ile işler ve özel maskelenmiş görüntüyü yayınlar."""
        # 1. Görüntüyü OpenCV formatına çevir
        raw_img = bridge.imgmsg_to_cv2(data, "bgr8")
        self.img = raw_img 
        
        results = self.model(raw_img)
        result = results[0] 
        
        if result.masks is not None:
            masks_data = result.masks.data.cpu().numpy()
            
            processed_frame = self.combine_masks(masks_data, result)
            
            img_msg = bridge.cv2_to_imgmsg(processed_frame, "bgr8")
            self.img_pub.publish(img_msg)
        else:
            self.get_logger().info("Tespit edilen delik yok.")
            self.img_pub.publish(bridge.cv2_to_imgmsg(raw_img, "bgr8"))

        self.publish_segmentation_results(result)

    def combine_masks(self, masks: np.ndarray, results: ultralytics.engine.results) -> np.ndarray:
            """Bireysel maskeleri birleştirir, merkezleri hesaplar, SIRALAR ve frame üzerine yazar."""
            combined_mask = np.zeros((self.img.shape[0], self.img.shape[1], 3), dtype=np.uint8)
            
            raw_holes = [] # Geçici olarak tüm merkezleri ve maske verilerini burada tutacağız

            for i, mask in enumerate(masks):
                class_id = int(results.boxes[i].cls)
                class_name = self.model.names[class_id]

                if class_name != "hole":
                    continue

                mask_data = mask
                if mask_data.size != 0 and mask_data.ndim >= 2:
                    if mask_data.shape[0] == 1:
                        mask_data = np.squeeze(mask_data, axis=0)
                    
                    mask_data = (mask_data * 255).astype(np.uint8)
                    mask_data = cv2.resize(mask_data, (self.img.shape[1], self.img.shape[0]))
                    
                    # Merkez hesaplama
                    M = cv2.moments(mask_data)
                    if M["m00"] != 0:
                        cx = int(M["m10"] / M["m00"])
                        cy = int(M["m01"] / M["m00"])
                        # Sıralama yapabilmek için maske verisini ve merkezi sakla
                        raw_holes.append({'center': (cx, cy), 'mask': mask_data})

            # --- SIRALAMA MANTIĞI ---
            # Delikleri 'y' koordinatına göre (yukarıdan aşağıya) sıralıyoruz.
            # Soldan sağa istersen x[0] kullanabilirsin.
            sorted_holes = sorted(raw_holes, key=lambda x: x['center'][1]) 

            # Şimdi sıralı listeyi kullanarak çizim yapalım
            hole_centers = []
            for i, hole in enumerate(sorted_holes):
                idx = i + 1
                cx, cy = hole['center']
                mask_data = hole['mask']
                hole_centers.append((cx, cy))

                # Maskeyi boya
                combined_mask[mask_data > 0] = [0, 255, 255]
                
                # Deliğin üzerine sıralı ismini yaz (H1, H2...)
                cv2.putText(combined_mask, f"H{idx}", (cx, cy), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)


            y0, dy = 30, 30
            for i, (cx, cy) in enumerate(hole_centers):
                line_y = y0 + ((i + 1) * dy)
                text = f"H{i+1}: x={cx}, y={cy}"
                cv2.putText(combined_mask, text, (10, line_y), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

            return combined_mask


    def publish_segmentation_results(self, result):
        """Tespit edilen kutuları custom mesaj tipinde yayınlar."""
        self.yolov8_segmentation.yolov8_segmentation.clear()
        self.yolov8_segmentation.header.stamp = self.get_clock().now().to_msg()
        
        if result.boxes is not None:
            for box in result.boxes:
                res = SegmentationResult() # Custom mesaj tipinize göre ayarlayın
                b = box.xyxy[0].to('cpu').detach().numpy().copy()
                res.class_id = int(box.cls)
                res.class_name = self.model.names[int(box.cls)]
                res.x = float((b[0] + b[2]) / 2)
                res.y = float((b[1] + b[3]) / 2)
                res.width = float(b[2] - b[0])
                res.height = float(b[3] - b[1])
                self.yolov8_segmentation.yolov8_segmentation.append(res)
            
            self.yolov8_pub.publish(self.yolov8_segmentation)



def main(args=None) -> None:
    rclpy.init(args=args)
    segmentation = YoloSegmentation()
    rclpy.spin(segmentation)
    segmentation.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
