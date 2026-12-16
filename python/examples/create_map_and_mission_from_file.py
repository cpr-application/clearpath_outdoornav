#!/usr/bin/env python3
"""
Create a map and a mission from a file using the mission manager API.

This example reads the map path and mission waypoints from MISSION_FILE. The
file type is detected from its extension. It creates a map that connects each
path point to the next point in both directions, checks that the map is
connected, creates the waypoints, and creates a mission that visits the
waypoints in file order. Place each waypoint on or near the map path so the
robot can plan a route to it.

To close a loop, repeat the first point at the end of the path; repeated
points are joined to the existing point instead of being added again. Every
edge uses DEFAULT_RADIUS and DEFAULT_SPEED_LIMIT.

All positions are latitude/longitude coordinates in WGS84 decimal degrees; x/y
positions are not supported. Waypoint names are optional; missing names are
generated as "Waypoint 1", "Waypoint 2", and so on.

Supported file formats:

CSV (.csv): use separate columns for map points and waypoints. Each row can
contain a map point, a waypoint, or both; the values on the same row are not
related. Map points and waypoints are each read from top to bottom, and blank
map point or waypoint cells are skipped.
    map_latitude,map_longitude,waypoint_name,waypoint_latitude,waypoint_longitude
    45.000000,-75.000000,Waypoint 1,45.000100,-75.000000
    45.000100,-75.000000,,,
    45.000200,-75.000100,,,

YAML or JSON (.yaml, .yml, .json): include map_points and waypoints lists.
    map_points:
      - {latitude: 45.000000, longitude: -75.000000}
      - {latitude: 45.000100, longitude: -75.000000}
    waypoints:
      - {name: Waypoint 1, latitude: 45.000100, longitude: -75.000000}

GeoJSON (.geojson): use one LineString feature for the map path and Point
features for waypoints. GeoJSON coordinates use [longitude, latitude] order;
waypoint names are read from properties.name.

KML (.kml): use one LineString for the map path and Point placemarks for
waypoints. KML coordinates use longitude,latitude[,altitude] order; waypoint
names are read from each placemark's name.

GPX (.gpx): use one track segment (trkseg) or route (rte) for the map path and
wpt elements for waypoints. Waypoint names are read from each wpt's name.

Sample CSV, YAML and JSON files that create a closed-loop map and a mission are
installed with this package in:
    ~/onav_ws/install/clearpath_outdoornav_python_api/share/clearpath_outdoornav_python_api/sample_files/

The example prints the map and mission UUIDs when it finishes, which can be used
with the mission endpoint or the other mission examples. If any step fails after
the map is created, it deletes the map and waypoints it created and exits with
an error.
"""
from clearpath_config.common.utils.yaml import read_yaml
from clearpath_outdoornav_api_lib.file_reader import read_path, read_points
from clearpath_outdoornav_api_lib.mission_manager_client import MissionManagerClient
import rclpy
from rclpy.node import Node

LOGGING_NAME = 'CreateMapAndMissionFromFile'

ROBOT_CONFIG_PATH = '/etc/clearpath/robot.yaml'

# TODO: Enter the map and mission names and the input file path
MAP_NAME = ''
MISSION_NAME = ''
MISSION_FILE = ''
DEFAULT_RADIUS = 1.25       # [m]
DEFAULT_SPEED_LIMIT = 0.75  # [m/s]


class CreateMapAndMissionFromFile(Node):

    def __init__(self, namespace):
        if not MAP_NAME or not MISSION_NAME:
            raise ValueError('Set MAP_NAME and MISSION_NAME before running the example')
        if not MISSION_FILE:
            raise ValueError('Set MISSION_FILE before running the example')
        if DEFAULT_RADIUS <= 0 or DEFAULT_SPEED_LIMIT <= 0:
            raise ValueError('DEFAULT_RADIUS and DEFAULT_SPEED_LIMIT must be greater than 0')

        self._map_points = read_path(MISSION_FILE, csv_prefix='map', key='map_points', label='map path')
        self._waypoints = read_points(
            MISSION_FILE, csv_prefix='waypoint', key='waypoints', default_name='Waypoint', label='waypoint')

        super().__init__('create_map_and_mission_from_file', namespace=namespace)

        self._mission_manager = MissionManagerClient(self)

    def create(self) -> bool:
        self.get_logger().info(
            f'[{LOGGING_NAME}] Read {len(self._map_points)} map points and '
            f'{len(self._waypoints)} waypoints from {MISSION_FILE}')

        result = self._mission_manager.create_map_and_mission(
            MAP_NAME, self._map_points, MISSION_NAME, self._waypoints, DEFAULT_RADIUS, DEFAULT_SPEED_LIMIT)
        if result is None:
            return False

        network_map, mission = result
        self.get_logger().info(f"""[{LOGGING_NAME}]
--- Created ---
Map ID: {network_map.uuid}
Mission ID: {mission.uuid}
""")
        return True


def main(args=None):
    rclpy.init(args=args)
    robot_config = read_yaml(ROBOT_CONFIG_PATH)
    namespace = robot_config['system']['ros2']['namespace']

    create_map_and_mission = CreateMapAndMissionFromFile(namespace)
    success = create_map_and_mission.create()

    create_map_and_mission.destroy_node()
    rclpy.shutdown()
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
