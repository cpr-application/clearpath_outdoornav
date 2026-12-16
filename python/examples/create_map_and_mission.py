#!/usr/bin/env python3
"""
Create a map, a mission, or both using the mission manager API.

Fill in the map section to create a map, the mission section to create a
mission, or both sections to create both. Leave a section empty (blank name and
no points) to skip it.

Map: creates a map from MAP_POINTS, connecting each point to the next point in
both directions, and checks that the map is connected.
To close a loop, repeat the first point at the end of the path; repeated
points are joined to the existing point instead of being added again. Every
edge uses DEFAULT_RADIUS and DEFAULT_SPEED_LIMIT.

Mission: creates the waypoints in WAYPOINTS and a mission that visits them in
order. Place each waypoint on or near a map path so the robot can plan a route
to it. When creating only a mission, use it with the map its waypoints are on.

All positions are latitude/longitude coordinates in decimal degrees.

The example prints the UUIDs of what it created, which can be used with the
mission endpoint or the other mission examples. If any step fails, it deletes
everything it created and exits with an error.
"""
from clearpath_config.common.utils.yaml import read_yaml
from clearpath_outdoornav_api_lib.mission_manager_client import MissionManagerClient
import rclpy
from rclpy.node import Node

LOGGING_NAME = 'CreateMapAndMission'

ROBOT_CONFIG_PATH = '/etc/clearpath/robot.yaml'

# TODO: To create a map, enter the map name and the (latitude, longitude) points of the map path, in order.
#       Leave MAP_NAME empty and MAP_POINTS without points to skip creating a map.
MAP_NAME = ''
MAP_POINTS = [
    # (45.000000, -75.000000),
]
DEFAULT_RADIUS = 1.25       # [m]
DEFAULT_SPEED_LIMIT = 0.75  # [m/s]

# TODO: To create a mission, enter the mission name and the (name, latitude, longitude) waypoints to visit, in order.
#       Leave MISSION_NAME empty and WAYPOINTS without waypoints to skip creating a mission.
MISSION_NAME = ''
WAYPOINTS = [
    # ('Waypoint 1', 45.000000, -75.000000),
]


class CreateMapAndMission(Node):

    def __init__(self, namespace):
        self._create_map = bool(MAP_NAME or MAP_POINTS)
        self._create_mission = bool(MISSION_NAME or WAYPOINTS)
        if not self._create_map and not self._create_mission:
            raise ValueError('Fill in the map section, the mission section, or both before running the example')
        if self._create_map:
            if not MAP_NAME:
                raise ValueError('Set MAP_NAME to create a map')
            if len(MAP_POINTS) < 2:
                raise ValueError('MAP_POINTS must contain at least 2 points to create a map')
            if DEFAULT_RADIUS <= 0 or DEFAULT_SPEED_LIMIT <= 0:
                raise ValueError('DEFAULT_RADIUS and DEFAULT_SPEED_LIMIT must be greater than 0')
        if self._create_mission:
            if not MISSION_NAME:
                raise ValueError('Set MISSION_NAME to create a mission')
            if not WAYPOINTS:
                raise ValueError('WAYPOINTS must contain at least 1 waypoint to create a mission')

        super().__init__('create_map_and_mission', namespace=namespace)

        self._mission_manager = MissionManagerClient(self)

    def create(self) -> bool:
        result = self._mission_manager.create_map_and_mission(
            MAP_NAME, MAP_POINTS, MISSION_NAME, WAYPOINTS, DEFAULT_RADIUS, DEFAULT_SPEED_LIMIT)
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

    create_map_and_mission = CreateMapAndMission(namespace)
    success = create_map_and_mission.create()

    create_map_and_mission.destroy_node()
    rclpy.shutdown()
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
