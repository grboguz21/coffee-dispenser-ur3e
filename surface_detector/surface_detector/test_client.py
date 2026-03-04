import rclpy
from rclpy.node import Node
from custom_msgs.srv import GetSurfaceCoords
import random

class SurfaceClient(Node):
    def __init__(self):
        super().__init__('surface_client_node')
        self.client = self.create_client(GetSurfaceCoords, 'get_surface_info')
        
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('waiting for services...')
        
        self.get_logger().info('Service is ready, requesting hole coordinates...')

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
        client_node.get_logger().info(f"{len(response.centers)} number of holes analyzing...")
        
        empty_holes = []
        
        print("\n" + "="*70)
        print(f"{'NO':<5} | {'Status':<10} | {'COORDINATES (X, Y, Z)'}")
        print("-" * 70)

        for i, point in enumerate(response.centers):
            # Random classify
            durum = random.choice(["Filled", "Empty"])
            
            coords = f"[{point.x:8.4f}, {point.y:8.4f}, {point.z:8.4f}]"
            print(f"#{i+1:<4} | {durum:<10} | {coords}")
            
            if durum == "Empty":
                # add empty holes to the list
                empty_holes.append((i+1, point))
        
        print("="*70)

        if empty_holes:
            # Random selection
            selected_no, selected_point = random.choice(empty_holes)
            
            print(f"\n🎯 TARGET DETECTED:")
            print(f"   Selected Hole Number : {selected_no}")
            print(f"   Target X              : {selected_point.x:.4f}")
            print(f"   Target Y              : {selected_point.y:.4f}")
            print(f"   Target Z              : {selected_point.z:.4f}")
            print("-" * 40)
            client_node.get_logger().info(f"Going to: #{selected_no} hole.")
        else:
            client_node.get_logger().warn("⚠️ WARN: All the holes are filled!")

    else:
        client_node.get_logger().error("Service requesting error!")

    client_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()