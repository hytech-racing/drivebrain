#include "autonomy.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <map>
#include <string>
#include <memory>
#include <variant>
#include <vector>

#include <google/protobuf/util/time_util.h>
#include <spdlog/spdlog.h>

#include <Telemetry.hpp>
#include <LidarFilter.hpp>
#include <PointCloudDeskew.hpp>
#include <PathPlanner.hpp>
#include <SimConeColors.hpp>

namespace core {

Autonomy::~Autonomy() {
  stop();
}

void Autonomy::start() {
  if (_running.exchange(true)) {
    return;
  }
  _slam = std::make_unique<slam::Slam>();
  _controller = std::make_unique<control::PurePursuitController>();
  _cone_classifier = std::make_unique<perception::ConeClassifier>("intrinsics");
  _thread = std::thread(&Autonomy::_run, this);
  spdlog::info("Autonomy stack started");
}

void Autonomy::stop() {
  if (!_running.exchange(false)) {
    return;
  }
  if (_thread.joinable()) {
    _thread.join();
  }
  spdlog::info("Autonomy stack stopped");
}

bool Autonomy::is_valid() {
  auto dv = StateTracker::instance().dv_state();
  return dv.lidar_is_valid && dv.path && !dv.path->empty();
}

ControllerOutput Autonomy::command(const VehicleState& vehicle_state) {
  if (_controller) {
    const auto step = _controller->step(vehicle_state);
    if (step) {
      return *step;
    }
  }
  ControllerOutput out;
  out.out = std::monostate{};
  return out;
}

void Autonomy::_run() {
  uint32_t overruns = 0;
  std::shared_ptr<const foxglove::PointCloud> last_scan;

  while (_running) {
    const auto start = std::chrono::steady_clock::now();
    const auto scan = StateTracker::instance().wait_for_scan(last_scan, SCAN_WAIT);
    if (!scan) continue;
    const auto received = std::chrono::steady_clock::now();
    auto metrics = std::make_shared<hytech_msgs::AutonomyMetrics>();
    auto finish = [&] {
      const auto end = std::chrono::steady_clock::now();
      if (end - received > _period) {
        ++overruns; // processing overruns, excluding scan time
      }
      metrics->set_loop_ms(std::chrono::duration<float, std::milli>(end - start).count());
      metrics->set_processing_ms(std::chrono::duration<float, std::milli>(end - received).count());
      metrics->set_overrun_count(overruns);
      log(metrics);
    };
    last_scan = scan;
    const uint64_t scan_ns = google::protobuf::util::TimeUtil::TimestampToNanoseconds(last_scan->timestamp());

    // Deskew the point cloud
    const Eigen::Isometry3d& T_base_lidar = StateTracker::instance().T_base_lidar();
    publish_transform("base_link", "os_sensor", scan_ns, T_base_lidar);
    const auto cloud = perception::deskew_cloud(*last_scan, StateTracker::instance().odom_twist(), T_base_lidar);
    const auto deskewed = std::chrono::steady_clock::now();
    metrics->set_lidar_scan_wait_ms(std::chrono::duration<float, std::milli>(received - start).count());
    metrics->set_lidar_deskew_ms(std::chrono::duration<float, std::milli>(deskewed - received).count());
    log_foxglove_only(cloud, "perception/deskewed_points");

    std::shared_ptr<dv_msgs::Cones> cones = perception::filter_cloud(*cloud);
    cones = _classifier.classify(cones, StateTracker::instance().camera_detections_at(scan_ns), last_scan->frame_id());
    perception::color_cones_from_sim_ground_truth(*cones, T_base_lidar);
    render_cones(cones, "filtered_cones", "os_sensor");

    // Get odometry pose for the scan
    const auto pose = StateTracker::instance().odom_pose(scan_ns, ODOM_TIMEOUT);
    metrics->set_perception_odom_ms(std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - deskewed).count());
    if (!pose) {
      spdlog::warn("Autonomy: no odom pose for scan at {} ns, skipping SLAM", scan_ns);
      finish();
      continue;
    }

    // Perform SLAM update with the filtered cones
    const auto slam_start = std::chrono::steady_clock::now();
    const auto map = _slam->update(*cones, scan_ns, *pose, T_base_lidar);
    metrics->set_slam_ms(std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - slam_start).count());
    if (!map) {
      spdlog::warn("Autonomy: no slam update at {} ns", scan_ns);
      finish();
      continue;
    }

    if (_slam->map_state) {
      const Eigen::Isometry2d pose_map = _slam->map_state->pose_map_from_odom * *pose;
      const double yaw = std::atan2(pose_map.linear()(1, 0), pose_map.linear()(0, 0));
      auto map_pose = std::make_shared<hytech_msgs::pose>();
      map_pose->mutable_position()->set_x(pose_map.translation().x());
      map_pose->mutable_position()->set_y(pose_map.translation().y());
      map_pose->mutable_orientation()->set_w(std::cos(yaw / 2));
      map_pose->mutable_orientation()->set_z(std::sin(yaw / 2));
      log(map_pose, "slam/vehicle_pose");                                  // MCAP + Foxglove
      render_pose(map_pose, "vehicle_pose_map");                           // box in the 3D panel, map frame
      render_car(map_pose, "vehicle_model");                               // 3D model, render_car_model in the config turns it off
      StateTracker::instance().handle_receive_protobuf_message(map_pose);  // planner + pure pursuit
      StateTracker::instance().set_pose_map_from_odom(_slam->map_state->pose_map_from_odom);
    }

    // Update the state tracker with the new cone observations and plan a path
    StateTracker::instance().set_cone_observations(map);
    const auto plan_start = std::chrono::steady_clock::now();
    auto path = planning::plan_path(*map);
    metrics->set_planning_ms(std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - plan_start).count());
    render_path(path, "planned_path", "map", {1.0, 0.0, 1.0, 1.0}); // magenta, apart from the green trails

    StateTracker::instance().set_dv_path(std::make_shared<const std::vector<xyz_vec<float>>>(std::move(path))); // Used by the pure pursuit controller
    finish();
  }
}

}
