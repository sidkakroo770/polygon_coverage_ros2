#!/usr/bin/env python3

import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from nav_msgs.msg import Path
from polygon_coverage_msgs.msg import PolygonWithHolesStamped
from polygon_coverage_msgs.srv import PlanCoverage
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class InteractiveCoverageClient(Node):
    """Convert RViz polygons into visible coverage routes."""

    def __init__(self) -> None:
        super().__init__("interactive_coverage_client")

        self.declare_parameter("polygon_topic", "/polygon")
        self.declare_parameter("service_name", "/plan_coverage")
        self.declare_parameter("path_topic", "/coverage_path")
        self.declare_parameter("waypoints_topic", "/coverage_waypoints")

        self.declare_parameter("lateral_footprint", 1.0)
        self.declare_parameter("lateral_overlap", 0.10)

        self.declare_parameter("request_timeout", 15.0)
        self.declare_parameter("republish_period", 1.0)

        polygon_topic = str(
            self.get_parameter("polygon_topic").value
        )
        service_name = str(
            self.get_parameter("service_name").value
        )
        path_topic = str(
            self.get_parameter("path_topic").value
        )
        waypoints_topic = str(
            self.get_parameter("waypoints_topic").value
        )

        self.request_timeout = float(
            self.get_parameter("request_timeout").value
        )
        republish_period = float(
            self.get_parameter("republish_period").value
        )

        if (
            not math.isfinite(self.request_timeout)
            or self.request_timeout <= 0.0
        ):
            raise ValueError(
                "request_timeout must be finite and greater than zero"
            )

        if (
            not math.isfinite(republish_period)
            or republish_period <= 0.0
        ):
            raise ValueError(
                "republish_period must be finite and greater than zero"
            )

        transient_qos = QoSProfile(depth=1)
        transient_qos.reliability = ReliabilityPolicy.RELIABLE
        transient_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.client = self.create_client(
            PlanCoverage,
            service_name,
        )

        self.path_pub = self.create_publisher(
            Path,
            path_topic,
            transient_qos,
        )

        self.waypoints_pub = self.create_publisher(
            PoseArray,
            waypoints_topic,
            transient_qos,
        )

        # Transient-local means this node also recovers the most recently
        # published polygon if the client itself is restarted.
        self.polygon_sub = self.create_subscription(
            PolygonWithHolesStamped,
            polygon_topic,
            self.polygon_callback,
            transient_qos,
        )

        self.pending_future = None
        self.pending_request_id: Optional[int] = None
        self.pending_started_at = 0.0
        self.next_request_id = 1

        self.last_path: Optional[Path] = None
        self.last_waypoints: Optional[PoseArray] = None

        self.republish_timer = self.create_timer(
            republish_period,
            self.republish_last_route,
        )

        self.watchdog_timer = self.create_timer(
            0.25,
            self.check_request_timeout,
        )

        self.get_logger().info(
            f"Waiting for coverage service {service_name}..."
        )

        while (
            rclpy.ok()
            and not self.client.wait_for_service(timeout_sec=1.0)
        ):
            self.get_logger().info(
                f"{service_name} is not available yet."
            )

        self.get_logger().info(
            "Ready. Draw a polygon in RViz and press Enter. "
            f"Request timeout: {self.request_timeout:.1f} seconds."
        )

    def polygon_callback(
        self,
        polygon_msg: PolygonWithHolesStamped,
    ) -> None:
        hull = polygon_msg.polygon.hull.points

        if len(hull) < 3:
            self.get_logger().error(
                f"Rejected polygon: hull has {len(hull)} vertices."
            )
            return

        if not polygon_msg.header.frame_id:
            self.get_logger().error(
                "Rejected polygon: frame_id is empty."
            )
            return

        all_points = list(hull)

        for hole in polygon_msg.polygon.holes:
            if len(hole.points) < 3:
                self.get_logger().error(
                    "Rejected polygon: every hole needs at least "
                    "three vertices."
                )
                return

            all_points.extend(hole.points)

        for index, point in enumerate(all_points):
            if not all(
                math.isfinite(value)
                for value in (point.x, point.y, point.z)
            ):
                self.get_logger().error(
                    f"Rejected polygon: point {index} is non-finite."
                )
                return

        if self.pending_request_id is not None:
            self.get_logger().warning(
                "A planning request is already running; "
                "ignoring the new polygon."
            )
            return

        footprint = float(
            self.get_parameter("lateral_footprint").value
        )
        overlap = float(
            self.get_parameter("lateral_overlap").value
        )

        if not math.isfinite(footprint) or footprint <= 0.0:
            self.get_logger().error(
                "lateral_footprint must be finite and greater than zero."
            )
            return

        if (
            not math.isfinite(overlap)
            or overlap < 0.0
            or overlap >= 1.0
        ):
            self.get_logger().error(
                "lateral_overlap must be in [0, 1)."
            )
            return

        request = PlanCoverage.Request()
        request.polygon = polygon_msg
        request.lateral_footprint = footprint
        request.lateral_overlap = overlap

        # Interactive demonstration policy only:
        # use the first and final hull vertices as start and goal.
        request.start_pose = self.make_pose(
            polygon_msg,
            hull[0].x,
            hull[0].y,
            hull[0].z,
        )

        request.goal_pose = self.make_pose(
            polygon_msg,
            hull[-1].x,
            hull[-1].y,
            hull[-1].z,
        )

        request_id = self.next_request_id
        self.next_request_id += 1

        self.pending_request_id = request_id
        self.pending_started_at = time.monotonic()

        self.get_logger().info(
            f"Request {request_id}: sending coverage request with "
            f"{len(hull)} hull vertices, "
            f"{len(polygon_msg.polygon.holes)} holes, "
            f"footprint={footprint:.3f}, "
            f"overlap={overlap:.3f}"
        )

        future = self.client.call_async(request)
        self.pending_future = future

        future.add_done_callback(
            lambda completed_future, captured_id=request_id:
                self.coverage_response_callback(
                    captured_id,
                    completed_future,
                )
        )

    @staticmethod
    def make_pose(
        polygon_msg: PolygonWithHolesStamped,
        x: float,
        y: float,
        z: float,
    ) -> PoseStamped:
        pose = PoseStamped()
        pose.header = polygon_msg.header

        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = float(z)
        pose.pose.orientation.w = 1.0

        return pose

    def check_request_timeout(self) -> None:
        if self.pending_request_id is None:
            return

        elapsed = time.monotonic() - self.pending_started_at

        if elapsed < self.request_timeout:
            return

        timed_out_id = self.pending_request_id

        # We cannot guarantee that the remote planner stopped working.
        # Mark this request stale and ignore any eventual late response.
        self.pending_request_id = None
        self.pending_future = None
        self.pending_started_at = 0.0

        self.get_logger().error(
            f"Request {timed_out_id} timed out after "
            f"{self.request_timeout:.1f} seconds. "
            "The client is ready to accept a new polygon."
        )

    def coverage_response_callback(
        self,
        request_id: int,
        future,
    ) -> None:
        if request_id != self.pending_request_id:
            self.get_logger().warning(
                f"Ignoring stale response for request {request_id}."
            )
            return

        self.pending_request_id = None
        self.pending_future = None
        self.pending_started_at = 0.0

        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(
                f"Request {request_id} failed: {exc}"
            )
            return

        if response is None:
            self.get_logger().error(
                f"Request {request_id} returned no response."
            )
            return

        if not response.success:
            self.get_logger().error(
                f"Request {request_id} planning failed: "
                f"{response.message}"
            )
            return

        if not response.waypoints.poses:
            self.get_logger().error(
                f"Request {request_id} reported success but "
                "returned no waypoints."
            )
            return

        path = Path()
        path.header = response.waypoints.header

        for pose in response.waypoints.poses:
            stamped_pose = PoseStamped()
            stamped_pose.header = response.waypoints.header
            stamped_pose.pose = pose
            path.poses.append(stamped_pose)

        self.last_waypoints = response.waypoints
        self.last_path = path

        self.publish_last_route()

        self.get_logger().info(
            f"Request {request_id}: published coverage route with "
            f"{len(path.poses)} waypoints."
        )

    def publish_last_route(self) -> None:
        if self.last_waypoints is not None:
            self.waypoints_pub.publish(self.last_waypoints)

        if self.last_path is not None:
            self.path_pub.publish(self.last_path)

    def republish_last_route(self) -> None:
        self.publish_last_route()


def main(args=None) -> None:
    rclpy.init(args=args)

    node: Optional[InteractiveCoverageClient] = None

    try:
        node = InteractiveCoverageClient()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
