#!/usr/bin/python3

from clearpath_mission_manager_msgs.msg import MapEdgeReq
from clearpath_mission_manager_msgs.srv import (
    CreateMap, CreateNetworkMission, CreateWaypoint, DeleteById, ValidateMap)
from clearpath_navigation_msgs.msg import MapPoint
import rclpy
from rclpy.node import Node

LOGGING_NAME = 'MissionManagerClient'


class MissionManagerClient:

    def __init__(self, node: Node, namespace: str = '', timeout_sec: float = 10.0):
        self.node = node
        self._timeout_sec = timeout_sec
        prefix = f'/{namespace}/mission_manager' if namespace else 'mission_manager'

        self._create_map_client = self.node.create_client(CreateMap, f'{prefix}/create_map')
        self._validate_map_client = self.node.create_client(ValidateMap, f'{prefix}/validate_map')
        self._create_waypoint_client = self.node.create_client(CreateWaypoint, f'{prefix}/create_waypoint')
        self._create_mission_client = self.node.create_client(CreateNetworkMission, f'{prefix}/create_mission')
        self._delete_map_client = self.node.create_client(DeleteById, f'{prefix}/delete_map')
        self._delete_mission_client = self.node.create_client(DeleteById, f'{prefix}/delete_mission')
        self._delete_waypoint_client = self.node.create_client(DeleteById, f'{prefix}/delete_waypoint')

    # These calls spin the node until a response arrives, so call them outside of ROS callbacks.
    def create_map(self, name, points, default_radius, default_speed_limit, symmetrical=True):
        req = CreateMap.Request()
        req.name = name
        req.default_radius = float(default_radius)
        req.default_speed_limit = float(default_speed_limit)

        for i, (latitude, longitude) in enumerate(points):
            req.points.append(MapPoint(uuid=str(i), latitude=float(latitude), longitude=float(longitude)))

        for i in range(len(points) - 1):
            req.connections.append(MapEdgeReq(start_point_id=str(i), end_point_id=str(i + 1)))
            if symmetrical:
                req.connections.append(MapEdgeReq(start_point_id=str(i + 1), end_point_id=str(i)))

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
        if not client.wait_for_service(timeout_sec=self._timeout_sec):
            self.node.get_logger().error(f'[{LOGGING_NAME}] {client.srv_name} service not available!')
            return None

        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=self._timeout_sec)
        if not future.done():
            client.remove_pending_request(future)
            self.node.get_logger().error(f'[{LOGGING_NAME}] {client.srv_name} service call timed out')
            return None

        try:
            return future.result()
        except Exception as e:
            self.node.get_logger().error(f'[{LOGGING_NAME}] {client.srv_name} service call failed: {e}')
            return None
