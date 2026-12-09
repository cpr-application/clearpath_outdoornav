#!/usr/bin/env python3
"""
Create a map and a mission using the mission manager API.

This example creates a map from MAP_POINTS, connecting each point to the next
point in both directions, and checks that the map is connected. It then creates
the waypoints in WAYPOINTS and a mission that visits them in order. Place each
waypoint on or near the map path so the robot can plan a route to it.

The example prints the map and mission UUIDs when it finishes, which can be used
with the mission endpoint or the other mission examples. If any step fails, it
deletes the map and waypoints it created and exits with an error.
"""
from clearpath_config.common.utils.yaml import read_yaml
from clearpath_outdoornav_api_lib.mission_manager_client import MissionManagerClient
import rclpy
from rclpy.node import Node

LOGGING_NAME = 'CreateMapAndMission'

ROBOT_CONFIG_PATH = '/etc/clearpath/robot.yaml'

# TODO: Enter the map name and the (latitude, longitude) points of the map path, in order
MAP_NAME = ''
MAP_POINTS = [
    # (45.000000, -75.000000),
]
DEFAULT_RADIUS = 1.25       # [m]
DEFAULT_SPEED_LIMIT = 0.75  # [m/s]

# TODO: Enter the mission name and the (name, latitude, longitude) waypoints to visit, in order
MISSION_NAME = ''
WAYPOINTS = [
    # ('Waypoint 1', 45.000000, -75.000000),
]


class CreateMapAndMission(Node):

    def __init__(self, namespace):
        if not MAP_NAME or not MISSION_NAME:
            raise ValueError('Set MAP_NAME and MISSION_NAME before running the example')
        if len(MAP_POINTS) < 2:
            raise ValueError('MAP_POINTS must contain at least 2 points')
        if not WAYPOINTS:
            raise ValueError('WAYPOINTS must contain at least 1 waypoint')
        if DEFAULT_RADIUS <= 0 or DEFAULT_SPEED_LIMIT <= 0:
            raise ValueError('DEFAULT_RADIUS and DEFAULT_SPEED_LIMIT must be greater than 0')

        super().__init__('create_map_and_mission', namespace=namespace)

        self._mission_manager = MissionManagerClient(self)

    def create(self) -> bool:
        result = self._mission_manager.create_map_and_mission(
            MAP_NAME, MAP_POINTS, MISSION_NAME, WAYPOINTS, DEFAULT_RADIUS, DEFAULT_SPEED_LIMIT)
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

    create_map_and_mission = CreateMapAndMission(namespace)
    success = create_map_and_mission.create()

    create_map_and_mission.destroy_node()
    rclpy.shutdown()
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
