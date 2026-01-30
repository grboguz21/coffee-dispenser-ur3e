import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2 # Dönüşümler için gerekli
import pcl
import numpy as np
import tf2_ros
from tf2_ros import TransformException, ConnectivityException
from custom_msgs.msg import DetectedSurfaces
from typing import List, Tuple, Union


class SurfaceDetection(Node):
    def __init__(self) -> None:
        super().__init__('surface_detection_node')
        self.pc_sub = self.create_subscription(
            PointCloud2,
            '/wrist_rgbd_depth_sensor/points',
            self.callback,
            10)
        self.surface_pub = self.create_publisher(
            MarkerArray,
            'barista_markers',
            10)
        self.surface_detected_pub = self.create_publisher(
            DetectedSurfaces,
            'surface_detected',
            10)
        
        # Filtrelenmiş bulutu yayınlamak için yeni publisher
        self.filtered_pc_pub = self.create_publisher(
            PointCloud2,
            '/debug/filtered_cloud',
            10)

        self.marker_id = 0
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)


    def callback(self, msg: PointCloud2) -> None:
        # self.get_logger().info("Görüntü verisi alındı!") # Bunu ekleyin

        try:
            # Convert PointCloud2 msg to pcl point cloud
            cloud = self.from_ros_msg(msg)

            if cloud is None:
                return

            # # 2. ROI (Region of Interest) Filtreleme
            # # X: 0.2 ile 1.1 arası (Robotun önü)
            # # Y: -0.3 ile 0.3 arası (Robotun tam orta hattı)
            # # Z: -0.6 ile -0.1 arası (Masa yüksekliği)
            # filtered_cloud = self.filter_cloud(
            #     cloud,
            #     min_x=-0.75, max_x=-0.20,
            #     min_y=-0.35, max_y=0.35,
            #     min_z=-0.65, max_z=-0.10
            # )

            filtered_cloud = self.filter_cloud(
                cloud, 
                min_x=-0.75, max_x=-0.20,
                min_y=-0.25, max_y=0.25,
                min_z=-0.55, max_z=-0.50
            )

            if filtered_cloud is None or filtered_cloud.size == 0:
                return

            # 2. Filtrelenmiş bulutu PointCloud2 olarak yayınla
            self.publish_filtered_cloud(filtered_cloud)

            # Segmentation: Plane extraction
            plane_indices, plane_coefficients, plane_cloud = self.extract_plane(filtered_cloud)
            # Clustering: Identify clusters corresponding to benches
            bench_clusters, surface_centroids, cluster_dimensions = self.extract_clusters(plane_cloud)
            # Publish the detected bench clusters as markers

            self.pub_surface_marker(surface_centroids, cluster_dimensions, marker_type='cube')
            # self.pub_surface_marker(surface_centroids, cluster_dimensions, marker_type='cylinder')

            # Publish detected surface information
            self.pub_surface_detected(surface_centroids, cluster_dimensions)

        except (TransformException, ConnectivityException) as e:
            self.get_logger().error(f"Transform lookup failed: {e}")
        except Exception as e:
            self.get_logger().error(f"Error in callback: {e}")

    def publish_filtered_cloud(self, pcl_cloud):
        """PCL bulutunu PointCloud2 mesajına çevirip yayınlar"""
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'base_link'
        
        # PCL'den numpy array'e, oradan ROS mesajına
        points = np.asarray(pcl_cloud)
        ros_msg = point_cloud2.create_cloud_xyz32(header, points)
        self.filtered_pc_pub.publish(ros_msg)

    def from_ros_msg(self, msg: PointCloud2) -> Union[pcl.PointCloud, None]:
        """Converts a ROS PointCloud2 message to a PCL point cloud"""
        try:
            transform = self.tf_buffer.lookup_transform('base_link',
                                                        msg.header.frame_id,
                                                        rclpy.time.Time(),
                                                        timeout=rclpy.time.Duration(seconds=1.0))
            translation = np.array([transform.transform.translation.x,
                                    transform.transform.translation.y,
                                    transform.transform.translation.z])
            rotation_quaternion = np.array([transform.transform.rotation.x,
                                            transform.transform.rotation.y,
                                            transform.transform.rotation.z,
                                            transform.transform.rotation.w])

            rotation_matrix = self.quaternion_to_rotation_matrix(rotation_quaternion)

            # Noktaları hızlıca oku
            points = []
            for p in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
                rotated_point = np.dot(rotation_matrix, [p[0], p[1], p[2]])
                points.append(rotated_point + translation)

            data = np.array(points, dtype=np.float32)
            cloud = pcl.PointCloud()
            cloud.from_array(data)
            return cloud

        except Exception as e:
            self.get_logger().error(f"Error in from_ros_msg: {e}")
            return None

    def quaternion_to_rotation_matrix(self, q: np.ndarray) -> np.ndarray:
        """Converts a quaternion to a rotation matrix"""
        x, y, z, w = q
        rotation_matrix = np.array([[1 - 2*y**2 - 2*z**2, 2*x*y - 2*z*w, 2*x*z + 2*y*w],
                                    [2*x*y + 2*z*w, 1 - 2*x**2 - 2*z**2, 2*y*z - 2*x*w],
                                    [2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x**2 - 2*y**2]])
        return rotation_matrix

    def filter_cloud(self, cloud: pcl.PointCloud, 
                     min_x: float, max_x: float, 
                     min_y: float, max_y: float, 
                     min_z: float, max_z: float) -> Union[pcl.PointCloud, None]:
        """Geliştirilmiş 6 eksenli ROI filtresi"""
        try:
            # NumPy ile hızlı maskeleme
            pt_np = np.asarray(cloud)
            mask = (pt_np[:, 0] >= min_x) & (pt_np[:, 0] <= max_x) & \
                   (pt_np[:, 1] >= min_y) & (pt_np[:, 1] <= max_y) & \
                   (pt_np[:, 2] >= min_z) & (pt_np[:, 2] <= max_z)
            
            indices = np.where(mask)[0].astype(np.int32)
            filtered_cloud = cloud.extract(indices)
            return filtered_cloud

        except Exception as e:
            self.get_logger().error(f"Error in filter_cloud: {e}")
            return None

    def extract_plane(self, cloud: pcl.PointCloud) -> Tuple[List[int], List[float], pcl.PointCloud]:
        """Segmentation: Extracts a plane from the point cloud."""
        seg = cloud.make_segmenter()
        seg.set_model_type(pcl.SACMODEL_PLANE)
        seg.set_method_type(pcl.SAC_RANSAC)
        seg.set_distance_threshold(0.05)
        indices, coefficients = seg.segment()

        plane_cloud = cloud.extract(indices)
        self.get_logger().info(f"Number of inliers: {len(indices)}")
        return indices, coefficients, plane_cloud

    def extract_clusters(self, cloud: pcl.PointCloud) -> Tuple[List[pcl.PointCloud], List[List[float]], List[List[float]]]:
        """Extracts clusters corresponding to benches from the point cloud"""
        tree = cloud.make_kdtree()
        ec = cloud.make_EuclideanClusterExtraction()
        ec.set_ClusterTolerance(0.07)
        ec.set_MinClusterSize(100)
        ec.set_MaxClusterSize(80000)
        ec.set_SearchMethod(tree)

        cluster_indices = ec.Extract()
        bench_clusters = []
        cluster_centroids = []
        cluster_dimensions = []

        for idx, indices in enumerate(cluster_indices):
            cluster = cloud.extract(indices)
            centroid = np.mean(cluster, axis=0)
            min_coords = np.min(cluster, axis=0)
            max_coords = np.max(cluster, axis=0)
            dimensions = max_coords - min_coords

            bench_clusters.append(cluster)
            cluster_centroids.append(centroid.tolist())
            cluster_dimensions.append(dimensions.tolist())

        return bench_clusters, cluster_centroids, cluster_dimensions

    def pub_surface_marker(self, surface_centroids: List[List[float]], 
                        surface_dimensions: List[List[float]],
                        marker_type: str = 'cube') -> None:
        """
        Publishes the detected clusters as markers.
        marker_type: 'cube' or 'cylinder'
        """
        marker_array = MarkerArray()
        
        for idx, (centroid, dimensions) in enumerate(zip(surface_centroids, surface_dimensions)):
            marker = Marker()
            marker.header.frame_id = "base_link"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.id = idx
            marker.action = Marker.ADD
            
            # Marker tipi
            if marker_type.lower() == 'cylinder':
                marker.type = Marker.CYLINDER
                marker.scale.x = 0.02  # çap
                marker.scale.y = 0.02
                marker.scale.z = 0.05  # yükseklik
                marker.pose.position.z = centroid[2]  # silindirin merkezini koru
                marker.color.r = 1.0
                marker.color.g = 0.0
                marker.color.b = 0.0
                marker.color.a = 1.0
            else:  # cube
                marker.type = Marker.CUBE
                surface_thickness = 0.05
                marker.scale.x = float(dimensions[0])
                marker.scale.y = float(dimensions[1])
                marker.scale.z = surface_thickness
                marker.pose.position.z = centroid[2] - surface_thickness / 2
                marker.color.r = 0.0
                marker.color.g = 1.0
                marker.color.b = 0.0
                marker.color.a = 0.5

            # Marker pozisyon
            marker.pose.position.x = centroid[0]
            marker.pose.position.y = centroid[1]
            marker.pose.orientation.w = 1.0  # dik eksen varsayımı

            marker_array.markers.append(marker)

        self.surface_pub.publish(marker_array)

    def pub_surface_detected(self, centroids: List[List[float]], dimensions: List[List[float]]) -> None:
        """Publishes the detected surface information"""
        for idx, (centroid, dimension) in enumerate(zip(centroids, dimensions)):
            surface_msg = DetectedSurfaces()
            surface_msg.surface_id = idx
            surface_msg.position.x = centroid[0]
            surface_msg.position.y = centroid[1]
            surface_msg.position.z = centroid[2]
            surface_msg.height = dimension[0]
            surface_msg.width = dimension[1]
            self.surface_detected_pub.publish(surface_msg)

def main(args=None) -> None:
    rclpy.init(args=args)
    surface_detection = SurfaceDetection()
    rclpy.spin(surface_detection)
    rclpy.shutdown()

if __name__ == '__main__':
    main()