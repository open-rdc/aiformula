# トポロジカルマップを RViz 用に map 座標で配信する
# /rl/topomap/markers: ノードと辺（transient_local） / /rl/topomap/gnss: GNSS の位置
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus
from visualization_msgs.msg import Marker, MarkerArray

from rl.utitites.topomap import TopoMap, load_map_frame


class TopomapPublisherNode(Node):
    def __init__(self):
        super().__init__('topomap_publisher_node')
        default_path = os.path.join(get_package_share_directory('rl'), 'config', 'aiformula_topomap.osm')
        path = self.declare_parameter('topomap_path', default_path).value
        self.frame_id = self.declare_parameter('frame_id', 'map').value
        reverse = self.declare_parameter('reverse', False).value
        offset_x = self.declare_parameter('offset_x', 0.0).value
        offset_y = self.declare_parameter('offset_y', 0.0).value
        gnss_topic = self.declare_parameter('gnss_topic', '/navsat').value

        self.frame = load_map_frame(offset_x, offset_y)
        self.map = TopoMap(path, self.frame, reverse)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, '/rl/topomap/markers', latched)
        self.gnss_pub = self.create_publisher(PointStamped, '/rl/topomap/gnss', 10)
        self.create_subscription(NavSatFix, gnss_topic, self._gnss_callback, qos_profile_sensor_data)
        self.marker_pub.publish(self._markers())
        self.get_logger().info(
            f'{path}: ノード {len(self.map.nodes)} 個, 辺 {len(self.map.edges)} 本を {self.frame_id} 座標で配信 '
            f'(原点 {self.frame.origin_lat:.8f}, {self.frame.origin_lon:.8f}, yaw {self.frame.yaw_from_east:.4f} rad)')
        for i, n in self.map.nodes.items():
            self.get_logger().info(f'  node {self.map.index[i]} ({i}): x={n.x:.2f} y={n.y:.2f}')

    def _marker(self, ns: str, mid: int, mtype: int) -> Marker:
        m = Marker()
        m.header.frame_id = self.frame_id
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def _markers(self) -> MarkerArray:
        arr = MarkerArray()
        for i, n in self.map.nodes.items():
            k = self.map.index[i]
            s = self._marker('topomap_nodes', k, Marker.SPHERE)
            s.pose.position.x, s.pose.position.y = n.x, n.y
            s.scale.x = s.scale.y = s.scale.z = 1.0
            s.color.r, s.color.g, s.color.b, s.color.a = 1.0, 0.5, 0.0, 0.9
            t = self._marker('topomap_labels', k, Marker.TEXT_VIEW_FACING)
            t.pose.position.x, t.pose.position.y, t.pose.position.z = n.x, n.y, 1.5
            t.scale.z = 1.5
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = str(k)
            arr.markers += [s, t]
        for k, (a, b) in enumerate(self.map.edges):
            m = self._marker('topomap_edges', k, Marker.ARROW)
            na, nb = self.map.nodes[a], self.map.nodes[b]
            m.points = [Point(x=na.x, y=na.y, z=0.2), Point(x=nb.x, y=nb.y, z=0.2)]
            m.scale.x, m.scale.y, m.scale.z = 0.3, 1.0, 1.5  # 軸の太さ, 矢じりの幅, 矢じりの長さ
            m.color.r, m.color.g, m.color.b, m.color.a = 0.2, 0.8, 1.0, 0.8
            arr.markers.append(m)
        return arr

    def _gnss_callback(self, msg: NavSatFix):
        if msg.status.status < NavSatStatus.STATUS_FIX:
            return
        x, y = self.frame.to_map(msg.latitude, msg.longitude)
        p = PointStamped()
        p.header.stamp, p.header.frame_id = msg.header.stamp, self.frame_id
        p.point.x, p.point.y = x, y
        self.gnss_pub.publish(p)


def main():
    rclpy.init()
    node = TopomapPublisherNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
