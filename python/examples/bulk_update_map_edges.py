#!/usr/bin/env python3
"""
Bulk update one property on every edge in a map.

This example reads the map selected by MAP_ID and sets EDGE_PROPERTY to
PROPERTY_VALUE on every edge in that map. All other edge properties are kept
unchanged. It reports how many edges were updated and exits with an error if
the map cannot be read or the update is not confirmed.

Supported values for EDGE_PROPERTY:
    radius       The allowed deviation around each edge in meters. Must be greater than 0.
    speed_limit  The speed limit on each edge in m/s. Must be greater than 0.
    cost_factor  The planner cost multiplier for each edge. Must be greater than 0
                 and at most 100. Higher values make the planner less likely to use
                 the edge.

Map edges are directed, so a two-way path has one edge in each direction. This
example updates both directions because it updates every edge in the map.
"""
from clearpath_config.common.utils.yaml import read_yaml
from clearpath_outdoornav_api_lib.mission_manager_client import MissionManagerClient
import rclpy
from rclpy.node import Node

LOGGING_NAME = 'BulkUpdateMapEdges'

ROBOT_CONFIG_PATH = '/etc/clearpath/robot.yaml'

# TODO: Enter the map uuid, the edge property to update and its new value
MAP_ID = ''
EDGE_PROPERTY = 'speed_limit'  # radius, speed_limit or cost_factor
PROPERTY_VALUE = 0.5


class BulkUpdateMapEdges(Node):

    def __init__(self, namespace):
        if not MAP_ID:
            raise ValueError('Set MAP_ID before running the example')

        super().__init__('bulk_update_map_edges', namespace=namespace)

        self._mission_manager = MissionManagerClient(self)

    def update(self) -> bool:
        updated_edges = self._mission_manager.update_map_edge_property(MAP_ID, EDGE_PROPERTY, PROPERTY_VALUE)
        if updated_edges is None:
            return False

        self.get_logger().info(
            f'[{LOGGING_NAME}] Set {EDGE_PROPERTY} to {PROPERTY_VALUE} on {updated_edges} edge(s) in map {MAP_ID}')
        return True


def main(args=None):
    rclpy.init(args=args)
    robot_config = read_yaml(ROBOT_CONFIG_PATH)
    namespace = robot_config['system']['ros2']['namespace']

    bulk_update_map_edges = BulkUpdateMapEdges(namespace)
    success = bulk_update_map_edges.update()

    bulk_update_map_edges.destroy_node()
    rclpy.shutdown()
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
