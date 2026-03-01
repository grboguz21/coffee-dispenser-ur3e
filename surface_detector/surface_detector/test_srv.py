import rclpy
from rclpy.node import Node
from custom_msgs.srv import GetSurfaceCoords 

class SurfaceService(Node):
    def __init__(self):
        super().__init__('surface_service_node')
        # Servisi tanımlıyoruz: (Tip, Servis Adı, Callback)
        self.srv = self.create_service(
            GetSurfaceCoords, 
            'get_surface_info', 
            self.get_coords_callback
        )
        self.get_logger().info("The Coordinate service has been started! waiting for clients...")

    def get_coords_callback(self, request, response):
        # Normalde burada PointCloud işleme sonuçların olacak.
        # Şimdilik test için sabit (dummy) koordinatlar gönderiyoruz:
        response.success = True
        response.x = 0.555
        response.y = -0.124
        response.z = -0.520
        response.message = "Coordinates calculated!"

        self.get_logger().info(f"Response: X={response.x}, Y={response.y}")
        
        return response

def main():
    rclpy.init()
    node = SurfaceService()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()

if __name__ == '__main__':
    main()