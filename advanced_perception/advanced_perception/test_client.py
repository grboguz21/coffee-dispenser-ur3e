#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from custom_msgs.srv import GetSurfaceCoords
from visualization_msgs.msg import Marker
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import random
from rclpy.duration import Duration

class YoloHoleClient(Node):
    def __init__(self):
        super().__init__('yolo_hole_test_client')
        
        # QoS Ayarı: Markerların kaybolmaması için RELIABLE yapıyoruz
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.client = self.create_client(GetSurfaceCoords, 'get_hole_coordinates')
        self.marker_pub = self.create_publisher(Marker, 'selected_target_marker', qos_profile)
        
        self.chosen_point = None
        self.timer = None

        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('YOLO Servisi bekleniyor...')
        
        self.get_logger().info('Servis hazır, delikler isteniyor...')


    def publish_callback(self):
        """Seçilen hedefi RViz'de yayınlar ve terminale log basar."""
        if self.chosen_point is not None:
            # # --- LOG YAZDIRMA ---
            # # Terminale anlık koordinatları tek satırda basar
            # self.get_logger().info(
            #     f"🎯 HEDEF YAYINLANIYOR -> X: {self.chosen_point.x:.4f} | "
            #     f"Y: {self.chosen_point.y:.4f} | Z: {self.chosen_point.z:.4f}"
            # )

            # --- MEVCUT MARKER YAYINLAMA ---
            marker = Marker()
            marker.header.frame_id = "base_link"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "selected_target"
            marker.id = 999
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            
            marker.pose.position.x = self.chosen_point.x
            marker.pose.position.y = self.chosen_point.y
            marker.pose.position.z = self.chosen_point.z
            marker.pose.orientation.w = 1.0
            
            marker.scale.x = 0.1
            marker.scale.y = 0.1
            marker.scale.z = 0.1
            
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 1.0
            marker.color.a = 1.0 
            
            marker.lifetime = Duration(seconds=1.5).to_msg()
            
            self.marker_pub.publish(marker)

    def send_request(self):
        req = GetSurfaceCoords.Request()
        return self.client.call_async(req)

def main():
    rclpy.init()
    node = YoloHoleClient()
    
    # Servis çağrısı
    future = node.send_request()
    
    # Yanıt gelene kadar bekle
    rclpy.spin_until_future_complete(node, future)
    response = future.result()

    if response and response.success:
        node.get_logger().info(f"Başarılı! Toplam {len(response.centers)} delik bulundu.")
        
        # Terminal Tablosu
        print("\n" + "═"*65)
        print(f"║ {'NO':<5} │ {'X (m)':<15} │ {'Y (m)':<15} │ {'Z (m)':<15} ║")
        print("╟" + "─"*63 + "╢")

        for i, p in enumerate(response.centers):
            print(f"║ #{i+1:<4} │ {p.x:13.4f} │ {p.y:13.4f} │ {p.z:13.4f} ║")
        
        print("═"*65)

        # Hedef Seçimi
        node.chosen_point = random.choice(response.centers)
        
        print(f"\n🎯 SEÇİLEN HEDEF:")
        print(f"   [X: {node.chosen_point.x:.4f}, Y: {node.chosen_point.y:.4f}, Z: {node.chosen_point.z:.4f}]")
        print("─"*35)

        # Timer Başlat: Artık rclpy.spin(node) markerları yayınlayacak
        node.timer = node.create_timer(1.0, node.publish_callback)
        node.get_logger().info("Mavi marker RViz'e gönderiliyor... (Durdurmak için Ctrl+C)")

        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            node.get_logger().info("Kapatılıyor...")
    else:
        node.get_logger().error("Servis başarısız oldu veya delik bulunamadı.")

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()