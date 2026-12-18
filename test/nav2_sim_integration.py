#!/usr/bin/env python3
"""End-to-end guide save/reload/follow test for the TurtleBot3 simulation."""

import math
import time

import rclpy
from draw_path.srv import (
    ActivateGuide,
    ClearDraft,
    LoadGuide,
    SaveGuide,
    StageStroke,
)
from geometry_msgs.msg import Point
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


class Nav2SimulationClient(Node):
    def __init__(self):
        super().__init__("draw_path_nav2_integration")
        self.navigator = ActionClient(
            self, NavigateToPose, "/navigate_to_pose"
        )
        self.initial_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.feedback = []

    def call(self, service_type, name, request, timeout=90.0):
        client = self.create_client(service_type, name)
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"service unavailable: {name}")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)
        if not future.done():
            raise RuntimeError(f"service timed out: {name}")
        return future.result()

    def follow_route(self, endpoint, yaw):
        if not self.navigator.wait_for_server(timeout_sec=120.0):
            raise RuntimeError("NavigateToPose action server is unavailable")

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = endpoint[0]
        goal.pose.pose.position.y = endpoint[1]
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        send_future = self.navigator.send_goal_async(
            goal, feedback_callback=self.on_feedback
        )
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=30.0)
        if not send_future.done():
            raise RuntimeError("NavigateToPose goal acceptance timed out")
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            raise RuntimeError("NavigateToPose goal was rejected")

        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + 120.0
        while not result_future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not result_future.done():
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=5.0)
            raise RuntimeError("simulation navigation timed out")
        return result_future.result()

    def set_initial_pose(self):
        message = PoseWithCovarianceStamped()
        message.header.frame_id = "map"
        # A zero stamp tells tf2/AMCL to use the latest available transform and
        # avoids rejecting samples while simulated clock and odometry jitter.
        message.header.stamp.sec = 0
        message.header.stamp.nanosec = 0
        message.pose.pose.position.x = -2.0
        message.pose.pose.position.y = -0.5
        message.pose.pose.orientation.w = 1.0
        diagonal = (0.25, 0.25, 0.0, 0.0, 0.0, 0.0685)
        for row in range(6):
            message.pose.covariance[row * 6 + row] = diagonal[row]

        # Publish repeatedly while AMCL and the rest of the lifecycle stack
        # finish starting, so the sample is not lost before activation.
        for _ in range(30):
            self.initial_pose_publisher.publish(message)
            rclpy.spin_once(self, timeout_sec=0.2)

    def on_feedback(self, message):
        feedback = message.feedback
        pose = feedback.current_pose.pose
        self.feedback.append((
            pose.position.x,
            pose.position.y,
            feedback.distance_remaining,
            feedback.number_of_recoveries,
        ))


def build_curved_stroke():
    points = []
    for index in range(101):
        fraction = index / 100.0
        x = -2.0 + 2.5 * fraction
        y = -0.5 + 0.02 * math.sin(2.0 * math.pi * fraction)
        points.append(Point(x=x, y=y, z=0.0))
    return points


def main():
    rclpy.init()
    node = Nav2SimulationClient()
    try:
        node.set_initial_pose()
        points = build_curved_stroke()
        stage = StageStroke.Request(frame_id="map", points=points)
        response = node.call(
            StageStroke, "/draw_path/stage_stroke", stage
        )
        assert response.success, response.message
        staged_count = response.point_count

        response = node.call(
            SaveGuide,
            "/draw_path/save_guide",
            SaveGuide.Request(id="sim_curved_route", overwrite=True),
        )
        assert response.success, response.message

        response = node.call(
            ClearDraft, "/draw_path/clear_draft", ClearDraft.Request()
        )
        assert response.success, response.message

        response = node.call(
            LoadGuide,
            "/draw_path/load_guide",
            LoadGuide.Request(id="sim_curved_route"),
        )
        assert response.success, response.message
        assert response.point_count == staged_count

        response = node.call(
            ActivateGuide,
            "/draw_path/activate_guide",
            ActivateGuide.Request(id="sim_curved_route"),
        )
        assert response.success, response.message
        assert response.point_count == staged_count

        endpoint = (points[-1].x, points[-1].y)
        yaw = 0.15
        result = node.follow_route(endpoint, yaw)
        assert node.feedback, "no NavigateToPose feedback was received"
        first = node.feedback[0]
        last = node.feedback[-1]
        travelled = math.hypot(last[0] - first[0], last[1] - first[1])
        final_error = math.hypot(
            last[0] - endpoint[0], last[1] - endpoint[1]
        )
        assert result.status == 4, f"navigation status was {result.status}"
        assert travelled > 1.0, f"robot moved only {travelled:.2f} m"
        assert final_error < 0.35, f"final pose error was {final_error:.2f} m"
        assert last[3] == 0, (
            f"navigation required {last[3]} recoveries"
        )

        print(
            f"PASS: saved/reloaded {staged_count} points; "
            f"distance remaining {first[2]:.2f} -> {last[2]:.2f} m; "
            f"travelled {travelled:.2f} m; "
            f"final error {final_error:.2f} m; "
            f"pose ({first[0]:.2f}, {first[1]:.2f}) -> "
            f"({last[0]:.2f}, {last[1]:.2f}); "
            f"feedback samples={len(node.feedback)}"
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
