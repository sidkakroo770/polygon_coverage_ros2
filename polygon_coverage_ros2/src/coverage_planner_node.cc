#include <cmath>
#include <exception>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <polygon_coverage_msgs/srv/plan_coverage.hpp>

#include <polygon_coverage_planners/cost_functions/path_cost_functions.h>
#include <polygon_coverage_planners/graphs/sweep_plan_graph.h>
#include <polygon_coverage_planners/planners/polygon_stripmap_planner.h>
#include <polygon_coverage_planners/sensor_models/line.h>

#include "polygon_coverage_ros2/ros_interface.h"

namespace {

using polygon_coverage_msgs::srv::PlanCoverage;
using polygon_coverage_planning::DecompositionType;
using polygon_coverage_planning::Line;
using polygon_coverage_planning::PolygonStripmapPlanner;
using polygon_coverage_planning::computeEuclideanPathCost;
using polygon_coverage_planning::polygonFromMsg;
using polygon_coverage_planning::poseArrayMsgFromPath;
using polygon_coverage_planning::sweep_plan_graph::SweepPlanGraph;

bool finitePosePosition(const geometry_msgs::msg::PoseStamped& pose) {
  return std::isfinite(pose.pose.position.x) &&
         std::isfinite(pose.pose.position.y) &&
         std::isfinite(pose.pose.position.z);
}

bool finitePolygonPoint(const geometry_msgs::msg::Point32& point) {
  return std::isfinite(point.x) &&
         std::isfinite(point.y) &&
         std::isfinite(point.z);
}

bool validatePolygonMessage(
    const polygon_coverage_msgs::msg::PolygonWithHolesStamped& polygon,
    std::string* error) {
  if (polygon.header.frame_id.empty()) {
    *error = "polygon.header.frame_id must not be empty";
    return false;
  }

  if (polygon.polygon.hull.points.size() < 3U) {
    *error = "polygon hull must contain at least three points";
    return false;
  }

  for (const auto& point : polygon.polygon.hull.points) {
    if (!finitePolygonPoint(point)) {
      *error = "polygon hull contains a non-finite coordinate";
      return false;
    }
  }

  for (size_t i = 0; i < polygon.polygon.holes.size(); ++i) {
    const auto& hole = polygon.polygon.holes[i];

    if (hole.points.size() < 3U) {
      *error =
          "polygon hole " + std::to_string(i) +
          " must contain at least three points";
      return false;
    }

    for (const auto& point : hole.points) {
      if (!finitePolygonPoint(point)) {
        *error =
            "polygon hole " + std::to_string(i) +
            " contains a non-finite coordinate";
        return false;
      }
    }
  }

  return true;
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("coverage_planner");

  auto service = node->create_service<PlanCoverage>(
      "plan_coverage",
      [node](
          const std::shared_ptr<PlanCoverage::Request> request,
          std::shared_ptr<PlanCoverage::Response> response) {
        response->success = false;
        response->message.clear();
        response->waypoints.poses.clear();

        try {
          std::string validation_error;
          if (!validatePolygonMessage(
                  request->polygon, &validation_error)) {
            response->message = validation_error;
            return;
          }

          if (!finitePosePosition(request->start_pose) ||
              !finitePosePosition(request->goal_pose)) {
            response->message =
                "start_pose and goal_pose must contain finite coordinates";
            return;
          }

          if (!std::isfinite(request->lateral_footprint) ||
              request->lateral_footprint <= 0.0) {
            response->message =
                "lateral_footprint must be finite and greater than zero";
            return;
          }

          if (!std::isfinite(request->lateral_overlap) ||
              request->lateral_overlap < 0.0 ||
              request->lateral_overlap >= 1.0) {
            response->message =
                "lateral_overlap must be in the range [0, 1)";
            return;
          }

          const std::string& polygon_frame =
              request->polygon.header.frame_id;

          if ((!request->start_pose.header.frame_id.empty() &&
               request->start_pose.header.frame_id != polygon_frame) ||
              (!request->goal_pose.header.frame_id.empty() &&
               request->goal_pose.header.frame_id != polygon_frame)) {
            response->message =
                "polygon, start_pose and goal_pose must use the same frame";
            return;
          }

          PolygonWithHoles polygon;
          double altitude = 0.0;
          std::string frame_id;

          if (!polygonFromMsg(
                  request->polygon,
                  &polygon,
                  &altitude,
                  &frame_id)) {
            response->message =
                "failed to convert or validate polygon geometry";
            return;
          }

          SweepPlanGraph::Settings settings;
          settings.polygon = polygon;
          settings.cost_function = std::bind(
              &computeEuclideanPathCost,
              std::placeholders::_1);

          settings.sensor_model = std::make_shared<Line>(
              request->lateral_footprint,
              request->lateral_overlap);

          settings.decomposition_type = DecompositionType::kBCD;

          // Exclusions are already clearance-buffered by the mission adapter.
          settings.wall_distance = 0.0;
          settings.offset_polygons = false;
          settings.sweep_single_direction = false;

          PolygonStripmapPlanner planner(settings);

          if (!planner.setup() || !planner.isInitialized()) {
            response->message =
                "coverage planner setup failed";
            return;
          }

          const Point_2 start(
              request->start_pose.pose.position.x,
              request->start_pose.pose.position.y);

          const Point_2 goal(
              request->goal_pose.pose.position.x,
              request->goal_pose.pose.position.y);

          std::vector<Point_2> waypoints;

          if (!planner.solve(start, goal, &waypoints)) {
            response->message =
                "coverage planner failed to find a route";
            return;
          }

          if (waypoints.empty()) {
            response->message =
                "coverage planner returned an empty route";
            return;
          }

          poseArrayMsgFromPath(
              waypoints,
              altitude,
              frame_id,
              &response->waypoints);

          response->waypoints.header.stamp = node->now();

          for (auto& pose : response->waypoints.poses) {
            pose.orientation.x = 0.0;
            pose.orientation.y = 0.0;
            pose.orientation.z = 0.0;
            pose.orientation.w = 1.0;
          }

          response->success = true;
          response->message =
              "planned " + std::to_string(waypoints.size()) +
              " waypoints";

          RCLCPP_INFO(
              node->get_logger(),
              "PlanCoverage succeeded with %zu waypoints.",
              waypoints.size());
        } catch (const std::exception& exception) {
          response->success = false;
          response->message =
              std::string("planning exception: ") + exception.what();

          RCLCPP_ERROR(
              node->get_logger(),
              "%s",
              response->message.c_str());
        } catch (...) {
          response->success = false;
          response->message = "unknown planning exception";

          RCLCPP_ERROR(
              node->get_logger(),
              "%s",
              response->message.c_str());
        }
      });

  RCLCPP_INFO(
      node->get_logger(),
      "PlanCoverage service ready at /plan_coverage");

  rclcpp::spin(node);

  service.reset();
  rclcpp::shutdown();
  return 0;
}
