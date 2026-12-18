#!/usr/bin/python3

import rclpy


# Spins the node until the response arrives, so call it outside of ROS callbacks.
def call_service(node, client, request, timeout_sec, logging_name):
    if not client.wait_for_service(timeout_sec=timeout_sec):
        node.get_logger().error(f'[{logging_name}] {client.srv_name} service not available!')
        return None

    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
    if not future.done():
        client.remove_pending_request(future)
        node.get_logger().error(f'[{logging_name}] {client.srv_name} service call timed out')
        return None

    try:
        return future.result()
    except Exception as e:
        node.get_logger().error(f'[{logging_name}] {client.srv_name} service call failed: {e}')
        return None
