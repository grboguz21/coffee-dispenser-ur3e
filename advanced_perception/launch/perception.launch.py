import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    
    # 1. Statik Transform Yayıncısı (Kamera Bağlantısı)
    # Bu düğüm base_link ile kamera arasındaki TF'i kurar
    static_tf_node = Node(
        package='advanced_perception', # Paket adın farklıysa düzeltmeyi unutma
        executable='real_static_transform_publisher',
        name='real_static_transform_publisher',
        output='screen'
    )

    # 2. Depth to PointCloud Node
    depth_to_pcl_node = Node(
        package='advanced_perception',
        executable='frame_to_pcl',
        name='frame_to_pcl',
        output='screen'
    )

    # 3. YOLO Hole Service & Marker Node
    yolo_hole_node = Node(
        package='advanced_perception',
        executable='seg_marker',
        name='seg_marker',
        output='screen'
    )

    return LaunchDescription([
        static_tf_node,      # ÖNCE BU (Sistemin temeli: TF)
        depth_to_pcl_node,   # SONRA PCL
        yolo_hole_node       # SONRA YOLO
    ])