#!/usr/bin/env python3
"""Headless service-chain smoke test; run while draw_path_manager is running."""

import os
import subprocess
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix
from draw_path.srv import (
    ActivateGuide,
    ClearDraft,
    ListGuides,
    SaveGuide,
    StageStroke,
)
from geometry_msgs.msg import Point
from nav_msgs.msg import Path
from rclpy.node import Node


class SmokeClient(Node):
    def __init__(self):
        super().__init__("draw_path_smoke_test")
        self.active_routes = []
        self.route_sub = self.create_subscription(
            Path,
            "/draw_path/active_route",
            self.active_routes.append,
            rclpy.qos.QoSProfile(
                depth=1,
                reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
                durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )

    def call(self, service_type, name, request):
        client = self.create_client(service_type, name)
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"service unavailable: {name}")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done():
            raise RuntimeError(f"service timed out: {name}")
        return future.result()


def main():
    manager = None
    if os.environ.get("DRAW_PATH_SMOKE_LAUNCH") == "1":
        executable_name = (
            "draw_path_manager.exe" if os.name == "nt"
            else "draw_path_manager"
        )
        executable = os.path.join(
            get_package_prefix("draw_path"),
            "lib",
            "draw_path",
            executable_name,
        )
        manager = subprocess.Popen(
            [
                executable,
                "--ros-args",
                "-p",
                "storage_path:=" + os.environ["DRAW_PATH_SMOKE_YAML"],
            ]
        )
        time.sleep(0.5)
        if manager.poll() is not None:
            raise RuntimeError(
                f"draw_path_manager exited during startup with "
                f"code {manager.returncode}: {executable}"
            )
    rclpy.init()
    node = SmokeClient()
    try:
        stage = StageStroke.Request()
        stage.frame_id = "map"
        stage.points = [
            Point(x=0.0, y=0.0),
            Point(x=0.5, y=0.0),
            Point(x=0.5, y=0.5),
        ]
        response = node.call(
            StageStroke, "/draw_path/stage_stroke", stage
        )
        assert response.success, response.message

        save = SaveGuide.Request(id="smoke_route", overwrite=True)
        response = node.call(SaveGuide, "/draw_path/save_guide", save)
        assert response.success, response.message

        response = node.call(
            ListGuides, "/draw_path/list_guides", ListGuides.Request()
        )
        assert "smoke_route" in response.ids, response.message

        activate = ActivateGuide.Request(id="smoke_route")
        response = node.call(
            ActivateGuide, "/draw_path/activate_guide", activate
        )
        assert response.success, response.message

        deadline = time.monotonic() + 5.0
        while not node.active_routes and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert node.active_routes, "active route was not published"
        active = node.active_routes[-1]
        assert active.header.frame_id == "map"
        assert len(active.poses) == response.point_count
        assert len(active.poses) >= 3

        storage = os.environ["DRAW_PATH_SMOKE_YAML"]
        with open(storage, encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
        assert document["format_version"] == 1
        assert "smoke_route" in document["guides"]

        response = node.call(
            ClearDraft, "/draw_path/clear_draft", ClearDraft.Request()
        )
        assert response.success, response.message
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if manager is not None:
            manager.terminate()
            manager.wait(timeout=5.0)


if __name__ == "__main__":
    main()
