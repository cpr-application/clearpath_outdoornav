#!/usr/bin/env python3
"""
Create a map, a mission, or both from a file using the mission manager API.

Set MAP_NAME to create a map, MISSION_NAME to create a mission, or both to
create both. Leave a name empty to skip that item. The example only reads what
it needs from MISSION_FILE, so a file for a map only needs the map path and a
file for a mission only needs the waypoints. The file type is detected from its
extension.

Map: creates a map that connects each path point to the next point in both
directions, and checks that the map is connected.

Mission: creates the waypoints and a mission that visits them in file order.
Place each waypoint on or near a map path so the robot can plan a route to it.
When creating only a mission, use it with the map its waypoints are on.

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

The example prints the UUIDs of what it created, which can be used with the
mission endpoint or the other mission examples. If any step fails, it deletes
everything it created and exits with an error.
"""
from clearpath_config.common.utils.yaml import read_yaml
from clearpath_outdoornav_api_lib.file_reader import read_path, read_points
from clearpath_outdoornav_api_lib.mission_manager_client import MissionManagerClient
import rclpy
from rclpy.node import Node

LOGGING_NAME = 'CreateMapAndMissionFromFile'

ROBOT_CONFIG_PATH = '/etc/clearpath/robot.yaml'

# TODO: Enter the input file path, and the name of the map, the mission, or both to create.
#       Leave MAP_NAME or MISSION_NAME empty to skip creating that item.
MAP_NAME = ''
MISSION_NAME = ''
MISSION_FILE = ''
DEFAULT_RADIUS = 1.25       # [m]
DEFAULT_SPEED_LIMIT = 0.75  # [m/s]


class CreateMapAndMissionFromFile(Node):

    def __init__(self, namespace):
        if not MAP_NAME and not MISSION_NAME:
            raise ValueError('Set MAP_NAME, MISSION_NAME, or both before running the example')
        if not MISSION_FILE:
            raise ValueError('Set MISSION_FILE before running the example')

        self._map_points = []
        if MAP_NAME:
            if DEFAULT_RADIUS <= 0 or DEFAULT_SPEED_LIMIT <= 0:
                raise ValueError('DEFAULT_RADIUS and DEFAULT_SPEED_LIMIT must be greater than 0')
            self._map_points = read_path(MISSION_FILE, csv_prefix='map', key='map_points', label='map path')

        self._waypoints = []
        if MISSION_NAME:
            self._waypoints = read_points(
                MISSION_FILE, csv_prefix='waypoint', key='waypoints', default_name='Waypoint', label='waypoint')

        super().__init__('create_map_and_mission_from_file', namespace=namespace)

        self._mission_manager = MissionManagerClient(self)

    def create(self) -> bool:
        read = []
        if MAP_NAME:
            read.append(f'{len(self._map_points)} map points')
        if MISSION_NAME:
            read.append(f'{len(self._waypoints)} waypoints')
        self.get_logger().info(f'[{LOGGING_NAME}] Read {" and ".join(read)} from {MISSION_FILE}')

        result = self._mission_manager.create_map_and_mission(
            MAP_NAME, self._map_points, MISSION_NAME, self._waypoints, DEFAULT_RADIUS, DEFAULT_SPEED_LIMIT)
        if result is None:
            return False

        network_map, mission = result
        report = f'[{LOGGING_NAME}]\n--- Created ---\n'
        if network_map is not None:
            report += f'Map ID: {network_map.uuid}\n'
        if mission is not None:
            report += f'Mission ID: {mission.uuid}\n'
        self.get_logger().info(report)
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
