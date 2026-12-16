#!/usr/bin/python3

import math

from clearpath_mission_manager_msgs.msg import MapEdgeReq
from clearpath_mission_manager_msgs.srv import (
    CreateMap, CreateNetworkMission, CreateWaypoint, DeleteById, GetAllTasks, GetMap, GetNetworkMission,
    UpdateMapEdges, UpdateNetworkMission, ValidateMap)
from clearpath_navigation_msgs.msg import MapEdge, MapPoint
from clearpath_outdoornav_api_lib.service_utils import call_service
from rclpy.node import Node

LOGGING_NAME = 'MissionManagerClient'

EDGE_PROPERTIES = ('radius', 'speed_limit', 'cost_factor')


class MissionManagerClient:

    def __init__(self, node: Node, namespace: str = '', timeout_sec: float = 10.0):
        self.node = node
        self._timeout_sec = timeout_sec
        prefix = f'/{namespace}/mission_manager' if namespace else 'mission_manager'

        self._create_map_client = self.node.create_client(CreateMap, f'{prefix}/create_map')
        self._get_map_client = self.node.create_client(GetMap, f'{prefix}/get_map')
        self._update_map_edges_client = self.node.create_client(UpdateMapEdges, f'{prefix}/update_map_edges')
        self._validate_map_client = self.node.create_client(ValidateMap, f'{prefix}/validate_map')
        self._create_waypoint_client = self.node.create_client(CreateWaypoint, f'{prefix}/create_waypoint')
        self._create_mission_client = self.node.create_client(CreateNetworkMission, f'{prefix}/create_mission')
        self._get_mission_client = self.node.create_client(GetNetworkMission, f'{prefix}/get_mission')
        self._update_mission_client = self.node.create_client(UpdateNetworkMission, f'{prefix}/update_mission')
        self._get_all_tasks_client = self.node.create_client(GetAllTasks, f'{prefix}/get_all_tasks')
        self._delete_map_client = self.node.create_client(DeleteById, f'{prefix}/delete_map')
        self._delete_mission_client = self.node.create_client(DeleteById, f'{prefix}/delete_mission')
        self._delete_waypoint_client = self.node.create_client(DeleteById, f'{prefix}/delete_waypoint')

    # These calls spin the node until a response arrives, so call them outside of ROS callbacks.
    def create_map_and_mission(self, map_name, map_points, mission_name, waypoints, default_radius, default_speed_limit):
        """
        Create a map, a mission, or both, and return (map, mission).

        Leave map_name empty to skip the map, or mission_name empty to skip the mission; the skipped item
        is returned as None. Returns None if anything fails, after deleting everything this call created.
        """
        network_map = None
        if map_name:
            network_map = self.create_valid_map(map_name, map_points, default_radius, default_speed_limit)
            if network_map is None:
                return None

        mission = None
        if mission_name:
            mission = self.create_mission_with_waypoints(mission_name, waypoints)
            if mission is None:
                if network_map is not None and not self.delete_map(network_map.uuid):
                    self.node.get_logger().error(f'[{LOGGING_NAME}] Failed to delete map {network_map.uuid}')
                return None
        return network_map, mission

    def create_valid_map(self, name, points, default_radius, default_speed_limit):
        network_map = self.create_map(name, points, default_radius, default_speed_limit)
        if network_map is None:
            return None
        self.node.get_logger().info(f'[{LOGGING_NAME}] Created map {name}: {network_map.uuid}')

        if self.is_map_valid(network_map.uuid):
            return network_map
        if not self.delete_map(network_map.uuid):
            self.node.get_logger().error(f'[{LOGGING_NAME}] Failed to delete map {network_map.uuid}')
        return None

    def create_mission_with_waypoints(self, name, waypoints):
        waypoint_ids = []
        for waypoint_name, latitude, longitude in waypoints:
            waypoint = self.create_waypoint(waypoint_name, latitude, longitude)
            if waypoint is None:
                break
            waypoint_ids.append(waypoint.uuid)
            self.node.get_logger().info(f'[{LOGGING_NAME}] Created waypoint {waypoint_name}: {waypoint.uuid}')

        if len(waypoint_ids) == len(waypoints):
            mission = self.create_mission(name, waypoint_ids)
            if mission is not None:
                return mission

        for waypoint_id in reversed(waypoint_ids):
            if not self.delete_waypoint(waypoint_id):
                self.node.get_logger().error(f'[{LOGGING_NAME}] Failed to delete waypoint {waypoint_id}')
        return None

    def is_map_valid(self, map_id) -> bool:
        map_state = self.validate_map(map_id)
        if map_state is None:
            return False
        if not map_state.exists or map_state.num_subgraphs != 1 or map_state.disconnected_point_ids:
            self.node.get_logger().error(
                f'[{LOGGING_NAME}] Map is invalid (exists: {map_state.exists}, subgraphs: {map_state.num_subgraphs}, '
                f'disconnected points: {list(map_state.disconnected_point_ids)})')
            return False
        if map_state.size_exceeded:
            self.node.get_logger().warning(f'[{LOGGING_NAME}] Map is too large to be fully validated')
        return True

    def create_map(self, name, points, default_radius, default_speed_limit, symmetrical=True):
        req = CreateMap.Request()
        req.name = name
        req.default_radius = float(default_radius)
        req.default_speed_limit = float(default_speed_limit)

        # Repeated coordinates reuse the same map point, so a path that returns to an earlier point
        # (e.g. a closed loop) connects to it instead of creating a duplicate point on top of it.
        point_ids = {}
        path_ids = []
        for latitude, longitude in points:
            coordinate = (float(latitude), float(longitude))
            if coordinate not in point_ids:
                point_ids[coordinate] = str(len(point_ids))
                req.points.append(MapPoint(uuid=point_ids[coordinate], latitude=coordinate[0], longitude=coordinate[1]))
            path_ids.append(point_ids[coordinate])

        # The UI draws each edge using its own radius, so set the edge values instead of relying on the map defaults.
        edges = []
        for start_id, end_id in zip(path_ids, path_ids[1:]):
            for edge in [(start_id, end_id), (end_id, start_id)] if symmetrical else [(start_id, end_id)]:
                if edge[0] != edge[1] and edge not in edges:
                    edges.append(edge)
        for start_id, end_id in edges:
            req.connections.append(MapEdgeReq(
                start_point_id=start_id, end_point_id=end_id,
                radius=req.default_radius, speed_limit=req.default_speed_limit))

        if not req.connections:
            self.node.get_logger().error(f'[{LOGGING_NAME}] Map needs at least 2 different points')
            return None

        response = self._call(self._create_map_client, req)
        if response is None:
            return None
        if (not response.result.uuid or len(response.result.points) != len(req.points) or
                len(response.result.connections) != len(req.connections)):
            self.node.get_logger().error(f'[{LOGGING_NAME}] Map was not created as requested')
            if response.result.uuid:
                self.delete_map(response.result.uuid)
            return None
        return response.result

    def get_map(self, map_id):
        response = self._call(self._get_map_client, GetMap.Request(uuid=map_id))
        if response is None:
            return None
        if response.map.uuid != map_id:
            self.node.get_logger().error(f'[{LOGGING_NAME}] Map {map_id} was not found')
            return None
        return response.map

    def update_map_edge_property(self, map_id, property_name, value):
        if property_name not in EDGE_PROPERTIES:
            raise ValueError(f'property_name must be one of {", ".join(EDGE_PROPERTIES)}')
        value = float(value)
        if not math.isfinite(value):
            raise ValueError('value must be a finite number')
        if property_name in ('radius', 'speed_limit') and value <= 0.0:
            raise ValueError(f'{property_name} must be greater than 0')
        if property_name == 'cost_factor' and not MapEdge.MIN_COST_FACTOR < value <= MapEdge.MAX_COST_FACTOR:
            raise ValueError(f'cost_factor must be greater than {MapEdge.MIN_COST_FACTOR} and at most {MapEdge.MAX_COST_FACTOR}')

        network_map = self.get_map(map_id)
        if network_map is None:
            return None
        if not network_map.connections:
            self.node.get_logger().warning(f'[{LOGGING_NAME}] Map {map_id} has no edges to update')
            return 0

        # The service updates radius, speed limit and cost factor together, so send the unchanged values too.
        req = UpdateMapEdges.Request()
        req.map_id = map_id
        req.uuids = [edge.uuid for edge in network_map.connections]
        req.radii = [value if property_name == 'radius' else edge.radius for edge in network_map.connections]
        req.speed_limits = [value if property_name == 'speed_limit' else edge.speed_limit for edge in network_map.connections]
        req.cost_factors = [value if property_name == 'cost_factor' else edge.cost_factor for edge in network_map.connections]

        response = self._call(self._update_map_edges_client, req)
        if response is None:
            return None

        expected_edges = {
            edge_id: (radius, speed_limit, cost_factor)
            for edge_id, radius, speed_limit, cost_factor in zip(req.uuids, req.radii, req.speed_limits, req.cost_factors)
        }
        updated_edges = {edge.uuid: (edge.radius, edge.speed_limit, edge.cost_factor) for edge in response.result}
        if updated_edges.keys() != expected_edges.keys() or any(
                not all(math.isclose(actual, expected, rel_tol=1e-6, abs_tol=1e-6)
                        for actual, expected in zip(updated_edges[edge_id], expected_values))
                for edge_id, expected_values in expected_edges.items()):
            self.node.get_logger().error(f'[{LOGGING_NAME}] Map edges were not updated as requested')
            return None
        return len(response.result)

    def validate_map(self, map_id):
        response = self._call(self._validate_map_client, ValidateMap.Request(uuid=map_id))
        return None if response is None else response.state

    def create_waypoint(self, name, latitude, longitude, heading=-1.0, position_tolerance=-1.0, yaw_tolerance=-1.0):
        req = CreateWaypoint.Request()
        req.name = name
        req.latitude = float(latitude)
        req.longitude = float(longitude)
        req.heading = float(heading)
        req.position_tolerance = float(position_tolerance)
        req.yaw_tolerance = float(yaw_tolerance)

        response = self._call(self._create_waypoint_client, req)
        if response is None:
            return None
        if not response.result.uuid:
            self.node.get_logger().error(f'[{LOGGING_NAME}] Waypoint {name} was not created')
            return None
        return response.result

    def create_mission(self, name, waypoint_ids, onav_config='', replan_enabled=False):
        req = CreateNetworkMission.Request()
        req.name = name
        req.onav_config = onav_config
        req.waypoint_ids = list(waypoint_ids)
        req.return_to_dock_enabled = False
        req.return_to_dock_battery_level = 0.25
        req.resume_mission_battery_level = 0.8
        req.replan_enabled = replan_enabled

        response = self._call(self._create_mission_client, req)
        if response is None:
            return None
        if not response.result.uuid or [waypoint.uuid for waypoint in response.result.waypoints] != req.waypoint_ids:
            self.node.get_logger().error(f'[{LOGGING_NAME}] Mission was not created with the requested waypoints')
            if response.result.uuid:
                self.delete_mission(response.result.uuid)
            return None
        return response.result

    def get_mission(self, mission_id):
        response = self._call(self._get_mission_client, GetNetworkMission.Request(uuid=mission_id))
        if response is None:
            return None
        if response.mission.uuid != mission_id:
            self.node.get_logger().error(f'[{LOGGING_NAME}] Mission {mission_id} was not found')
            return None
        return response.mission

    def set_mission_tasks(self, mission, on_start_ids, on_stop_ids):
        # The service replaces every mission field, so the mission's other values are sent back unchanged.
        req = UpdateNetworkMission.Request()
        req.uuid = mission.uuid
        req.name = mission.name
        req.onav_config = mission.onav_config
        req.waypoint_ids = [waypoint.uuid for waypoint in mission.waypoints]
        req.on_start_ids = list(on_start_ids)
        req.on_stop_ids = list(on_stop_ids)
        req.return_to_dock_enabled = mission.return_to_dock_enabled
        req.return_to_dock_id = mission.return_to_dock_id
        req.return_to_dock_battery_level = mission.return_to_dock_battery_level
        req.resume_mission_battery_level = mission.resume_mission_battery_level
        req.replan_enabled = mission.replan_enabled

        response = self._call(self._update_mission_client, req)
        if response is None:
            return False
        result = response.result
        if (result.uuid != mission.uuid or [task.uuid for task in result.on_start] != req.on_start_ids or
                [task.uuid for task in result.on_stop] != req.on_stop_ids or
                [waypoint.uuid for waypoint in result.waypoints] != req.waypoint_ids):
            self.node.get_logger().error(f'[{LOGGING_NAME}] Mission {mission.uuid} tasks were not updated as requested')
            return False
        return True

    def get_all_tasks(self):
        response = self._call(self._get_all_tasks_client, GetAllTasks.Request())
        return None if response is None else list(response.tasks)

    def find_task(self, tasks, name):
        matches = [task for task in tasks if task.name == name]
        if len(matches) != 1:
            problem = 'was not found' if not matches else f'matches {len(matches)} tasks'
            self.node.get_logger().error(f'[{LOGGING_NAME}] Task name "{name}" {problem}')
            return None
        return matches[0]

    def delete_map(self, map_id) -> bool:
        response = self._call(self._delete_map_client, DeleteById.Request(uuid=map_id))
        return response is not None and response.ok

    def delete_mission(self, mission_id) -> bool:
        response = self._call(self._delete_mission_client, DeleteById.Request(uuid=mission_id))
        return response is not None and response.ok

    def delete_waypoint(self, waypoint_id) -> bool:
        response = self._call(self._delete_waypoint_client, DeleteById.Request(uuid=waypoint_id))
        return response is not None and response.ok

    def _call(self, client, request):
        return call_service(self.node, client, request, self._timeout_sec, LOGGING_NAME)
