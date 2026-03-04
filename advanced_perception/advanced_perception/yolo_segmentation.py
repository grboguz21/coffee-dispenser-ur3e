#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from custom_msgs.msg import SegmentationResult, Yolov8Segmentation
from ultralytics import YOLO
import numpy as np
import cv2
import tf_transformations # sudo apt install ros-humble-tf-transformations
import ultralytics

bridge = CvBridge()

class YoloSegmentation(Node):
    def __init__(self) -> None:
        super().__init__('segmentation')
        # YOLO Model Yükleme
        self.model = YOLO('/home/user/ros2_ws/src/advanced_perception/data/best.pt') 
        self.yolov8_segmentation = Yolov8Segmentation()

        # --- Kamera Kalibrasyon Parametreleri (D415 için yaklaşık) ---
        # Daha kesin sonuç için kamera_info konusundan fx, fy, cx, cy değerlerini alabilirsin
        self.fx = 600.0  
        self.fy = 600.0  
        self.cx_camera = 320.0  
        self.cy_camera = 240.0  

        # --- Transform Tanımları ---
        # 1. Base_link -> D415_link (Senin verdiğin değerler)
        self.cam_pos = np.array([-0.238, -0.300, 0.200])
        self.cam_quat = [0.966, 0.000, -0.000, -0.259] # x, y, z, w
        self.T_base_link = tf_transformations.quaternion_matrix(self.cam_quat)
        self.T_base_link[0:3, 3] = self.cam_pos

        # 2. D415_link -> Optical_frame (Kamera optik eksen dönüşümü)
        # Optik frame'de Z ileri, X sağa, Y aşağı bakar. Bu matris onu link frame'e çevirir.
        self.T_link_optical = np.array([
            [ 0.0,  0.0,  1.0,  0.0],
            [-1.0,  0.0,  0.0,  0.0],
            [ 0.0, -1.0,  0.0,  0.0],
            [ 0.0,  0.0,  0.0,  1.0]
        ])

        # Toplam Transform: Base_link'ten Görüntü Dünyasına (Optical Frame)
        self.T_base_optical = np.dot(self.T_base_link, self.T_link_optical)

        # ROS İletişimi
        self.subscription = self.create_subscription(
            Image, '/D415/color/image_raw', self.camera_callback, 10)
        self.yolov8_pub = self.create_publisher(Yolov8Segmentation, "/Yolov8_segmentation", 1)
        self.img_pub = self.create_publisher(Image, "/segmentation_result", 1)

    def pixel_to_base_link(self, u, v, depth_m=0.2):
        """ Piksel koordinatını base_link 3D koordinatına çevirir """
        # Kamera optik merkezine göre 3D nokta (Z=ileri)
        z_c = depth_m
        x_c = (u - self.cx_camera) * z_c / self.fx
        y_c = (v - self.cy_camera) * z_c / self.fy
        
        point_optical = np.array([x_c, y_c, z_c, 1.0])
        
        # Base_link'e transform et
        point_base = np.dot(self.T_base_optical, point_optical)
        
        return point_base[0:3]

    def camera_callback(self, data: Image) -> None:
        raw_img = bridge.imgmsg_to_cv2(data, "bgr8")
        self.img = raw_img 
        
        results = self.model(raw_img)
        result = results[0] 
        
        if result.masks is not None:
            masks_data = result.masks.data.cpu().numpy()
            processed_frame = self.combine_masks(masks_data, result)
            self.img_pub.publish(bridge.cv2_to_imgmsg(processed_frame, "bgr8"))
        else:
            self.img_pub.publish(bridge.cv2_to_imgmsg(raw_img, "bgr8"))

        self.publish_segmentation_results(result)

    def combine_masks(self, masks: np.ndarray, results: ultralytics.engine.results) -> np.ndarray:
        output_frame = self.img.copy()
        raw_holes = [] 
        AREA_THRESHOLD = 300 

        for i, mask in enumerate(masks):
            if self.model.names[int(results.boxes[i].cls)] != "hole":
                continue

            mask_data = (mask * 255).astype(np.uint8)
            mask_data = cv2.resize(mask_data, (self.img.shape[1], self.img.shape[0]))
            
            if np.sum(mask_data > 0) < AREA_THRESHOLD:
                continue

            M = cv2.moments(mask_data)
            if M["m00"] != 0:
                cx = int(M["m10"] / M["m00"])
                cy = int(M["m01"] / M["m00"])
                raw_holes.append({'center': (cx, cy), 'mask': mask_data})

        # Y eksenine göre sırala (H1 en üstteki delik)
        sorted_holes = sorted(raw_holes, key=lambda x: x['center'][1]) 

        for i, hole in enumerate(sorted_holes):
            idx = i + 1
            u, v = hole['center']
            
            # --- 3D HESAPLAMA VE LOGLAMA ---
            # 'depth_m' parametresini kameranın delik yüzeyine olan metre cinsinden uzaklığına göre ayarla
            coords = self.pixel_to_base_link(u, v, depth_m=0.2)
            
            self.get_logger().info(
                f"Deliği Buldum H{idx} -> Base_Link: X:{coords[0]:.3f} Y:{coords[1]:.3f} Z:{coords[2]:.3f}"
            )

            # Görselleştirme (Sarı şeffaf maske)
            roi = output_frame[hole['mask'] > 0]
            color_layer = np.array([0, 255, 255], dtype=np.uint8)
            blended_roi = cv2.addWeighted(roi, 0.5, np.full_like(roi, color_layer), 0.5, 0)
            output_frame[hole['mask'] > 0] = blended_roi
            
            # Ekrana hem ismini hem de X,Y koordinatını yazdır
            text = f"H{idx} X:{coords[0]:.2f} Y:{coords[1]:.2f}"
            cv2.putText(output_frame, text, (u - 40, v - 10), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

        return output_frame

    def publish_segmentation_results(self, result):
        # ... (custom_msgs yayınlama kısmı aynı kalıyor) ...
        self.yolov8_segmentation.yolov8_segmentation.clear()
        self.yolov8_segmentation.header.stamp = self.get_clock().now().to_msg()
        if result.boxes is not None:
            for box in result.boxes:
                res = SegmentationResult() 
                b = box.xyxy[0].to('cpu').detach().numpy().copy()
                res.class_id = int(box.cls)
                res.class_name = self.model.names[int(box.cls)]
                res.x, res.y = float((b[0]+b[2])/2), float((b[1]+b[3])/2)
                res.width, res.height = float(b[2]-b[0]), float(b[3]-b[1])
                self.yolov8_segmentation.yolov8_segmentation.append(res)
            self.yolov8_pub.publish(self.yolov8_segmentation)

def main(args=None):
    rclpy.init(args=args)
    node = YoloSegmentation()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()