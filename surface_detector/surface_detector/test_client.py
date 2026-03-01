import rclpy
from rclpy.node import Node
from custom_msgs.srv import GetSurfaceCoords
import random

class SurfaceClient(Node):
    def __init__(self):
        super().__init__('surface_client_node')
        self.client = self.create_client(GetSurfaceCoords, 'get_surface_info')
        
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Servis bekleniyor...')
        
        self.get_logger().info('Servis hazır, delik verileri isteniyor...')

    def send_request(self):
        req = GetSurfaceCoords.Request()
        self.future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, self.future)
        return self.future.result()

def main():
    rclpy.init()
    client_node = SurfaceClient()
    response = client_node.send_request()

    if response is not None and response.success:
        client_node.get_logger().info(f"Toplam {len(response.centers)} delik analiz ediliyor...")
        
        bos_delikler = []
        
        # --- TÜM DELİKLERİN LİSTELENMESİ ---
        print("\n" + "="*70)
        print(f"{'NO':<5} | {'DURUM':<10} | {'KOORDİNATLAR (X, Y, Z)'}")
        print("-" * 70)

        for i, point in enumerate(response.centers):
            # Rastgele etiketleme simülasyonu
            durum = random.choice(["Dolu", "Boş"])
            
            coords = f"[{point.x:8.4f}, {point.y:8.4f}, {point.z:8.4f}]"
            print(f"#{i+1:<4} | {durum:<10} | {coords}")
            
            if durum == "Boş":
                # Sadece boş olanları seçim listesine ekle
                bos_delikler.append((i+1, point))
        
        print("="*70)

        # --- SEÇİLEN HEDEFİN YAZDIRILMASI ---
        if bos_delikler:
            # Boş olanlar arasından rastgele bir seçim yap
            secilen_no, secilen_nokta = random.choice(bos_delikler)
            
            print(f"\n🎯 HEDEF SEÇİLDİ (Gidilecek Boş Delik):")
            print(f"   Seçilen Delik No : {secilen_no}")
            print(f"   Hedef X          : {secilen_nokta.x:.4f}")
            print(f"   Hedef Y          : {secilen_nokta.y:.4f}")
            print(f"   Hedef Z          : {secilen_nokta.z:.4f}")
            print("-" * 40)
            client_node.get_logger().info(f"Hüküm verildi: #{secilen_no} nolu deliğe operasyon başlıyor.")
        else:
            client_node.get_logger().warn("⚠️ KRİTİK: Tüm delikler dolu, seçilecek boş yer kalmadı!")

    else:
        client_node.get_logger().error("Servis çağrısı başarısız oldu veya yanıt gelmedi.")

    client_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()