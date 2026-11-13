
#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


class PalletAnnotations(Node):
    def __init__(self):
        super().__init__('pallet_annotations')

        self.publisher = self.create_publisher(
            MarkerArray, '/pallet_annotations', 10
        )

        self.timer = self.create_timer(1.0, self.publish_markers)

        self.get_logger().info(
            'Publishing provisional pallet annotations'
        )

    def create_marker(self, namespace, marker_id, marker_type,
                      x, y, z, sx, sy, sz, color, text=''):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD

        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = z
        marker.pose.orientation.w = 1.0

        marker.scale.x = sx
        marker.scale.y = sy
        marker.scale.z = sz

        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = 1.0
        marker.text = text

        return marker

    def publish_markers(self):
        markers = MarkerArray()

        # Provisional pallet centre from Gazebo layout
        markers.markers.append(self.create_marker(
            'pallet', 0, Marker.SPHERE,
            1.55, 0.0, 0.15,
            0.2, 0.2, 0.2,
            (1.0, 0.9, 0.0)
        ))

        # Proposed fork-entry direction: +X
        markers.markers.append(self.create_marker(
            'entry', 1, Marker.ARROW,
            0.85, 0.0, 0.2,
            0.5, 0.06, 0.1,
            (0.0, 1.0, 0.0)
        ))

        # Candidate A: (0.55, 0.00, yaw 0)
        markers.markers.append(self.create_marker(
            'predocking', 2, Marker.ARROW,
            0.55, 0.0, 0.12,
            0.3, 0.12, 0.12,
            (0.0, 0.3, 1.0)
        ))

        # Candidate B: (0.25, 0.00, yaw 0)
        markers.markers.append(self.create_marker(
            'predocking', 3, Marker.ARROW,
            0.25, 0.0, 0.12,
            0.3, 0.12, 0.12,
            (0.6, 0.0, 1.0)
        ))

        labels = [
            (4, 1.55, 0.30, 'PALLET (provisional)',
             (1.0, 1.0, 1.0)),
            (5, 0.85, 0.25, 'FORK ENTRY +X',
             (0.0, 1.0, 0.0)),
            (6, 0.55, -0.25, 'CANDIDATE A',
             (0.0, 0.5, 1.0)),
            (7, 0.25, -0.45, 'CANDIDATE B',
             (0.7, 0.2, 1.0))
        ]

        for marker_id, x, y, label, color in labels:
            markers.markers.append(self.create_marker(
                'labels', marker_id, Marker.TEXT_VIEW_FACING,
                x, y, 0.3,
                0.0, 0.0, 0.12,
                color, label
            ))

        self.publisher.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = PalletAnnotations()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
