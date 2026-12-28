#include "PurePursuitController.hpp"
#include <spdlog/spdlog.h>
#include <chrono>

#include <Literals.hpp>

#include <cmath>
#include <optional>

bool control::PurePursuitController::init() {
    return true;
}

std::optional<ControllerOutput> control::PurePursuitController::step(const VehicleState& in) {
    _refresh_params();
    const auto path = StateTracker::instance().dv_state().path;

    if (!_target_speed || !_torque_lim) {
        return std::nullopt;
    }

    SpeedControlOut speed_out = {};
    speed_out.mcu_recv_millis = in.prev_MCU_recv_millis;
    const auto torque_lim = *_torque_lim;
    speed_out.torque_lim_nm = {torque_lim, torque_lim, torque_lim, torque_lim};

    ControllerOutput out = {};
    auto steering = path ? _steering(in, *path) : std::nullopt;
    if (steering) {
        const float rpm = *_target_speed * constants::METERS_PER_SECOND_TO_RPM;
        speed_out.desired_rpms = {rpm, rpm, rpm, rpm};
        out.desired_steering_deg = steering->angle_rad * 180.0f / M_PI;
        out.lookahead_point_map_frame = steering->target;
    } else {
        speed_out.desired_rpms = {0.0f, 0.0f, 0.0f, 0.0f};
    }
    out.out = speed_out;
    return out;
}

std::optional<control::PurePursuitController::Steering> control::PurePursuitController::_steering(const VehicleState& in, const std::vector<xyz_vec<float>>& path) const {
    if (path.size() < 2) {
        return std::nullopt;
    }
    const auto& pos = in.vehicle_position_map_frame;
    const auto& heading = in.vehicle_heading_map_frame_unit_vector;
    auto dist = [](const xyz_vec<float>& a, const xyz_vec<float>& b) { return std::hypot(b.x - a.x, b.y - a.y); };

    size_t closest = 0;
    for (size_t i = 1; i < path.size(); ++i) {
        if (dist(pos, path[i]) < dist(pos, path[closest])) {
            closest = i;
        }
    }

    xyz_vec<float> target = path.back();
    if (!_lookahead_dist) {
        return std::nullopt;
    }
    float remaining = *_lookahead_dist;
    for (size_t i = closest; i + 1 < path.size(); ++i) {
        const float seg = dist(path[i], path[i + 1]);
        if (seg >= remaining) {
            const float t = remaining / seg;
            target = {path[i].x + t * (path[i + 1].x - path[i].x), path[i].y + t * (path[i + 1].y - path[i].y), 0.0f};
            break;
        }
        remaining -= seg;
    }

    const float dx = target.x - pos.x;
    const float dy = target.y - pos.y;
    const float dist_sq = dx * dx + dy * dy;
    if (dist_sq < 1e-4f) {
        return std::nullopt;
    }
    const float lateral = heading.x * dy - heading.y * dx;
    float steering_angle = std::atan(2.0f * lateral / dist_sq * _wheelbase);
    const float column_deg = steering_angle * 180.0f / M_PI / COLUMN_TO_WHEEL;
    static auto last_warn = std::chrono::steady_clock::time_point{};
    const auto now = std::chrono::steady_clock::now();
    if (min_angle_deg && column_deg < *min_angle_deg && now - last_warn > std::chrono::milliseconds(500)) {
        last_warn = now;
        spdlog::warn("Controller: Requested steering angle of {} exceeds physical boundaries of {}", column_deg, *min_angle_deg);
    } else if (max_angle_deg && column_deg > *max_angle_deg && now - last_warn > std::chrono::milliseconds(500)) {
        last_warn = now;
        spdlog::warn("Controller: Requested steering angle of {} exceeds physical boundaries of {}", column_deg, *max_angle_deg);
    }
    return Steering{steering_angle, target};
}

void control::PurePursuitController::_refresh_params() {
    const auto now = std::chrono::steady_clock::now();
    if (now - _last_refresh < std::chrono::seconds(1)) return;
    _last_refresh = now;

    if (auto v = _config_params.get_param<float>("PurePursuitController/lookahead_dist")) _lookahead_dist = *v;
    if (auto v = _config_params.get_param<float>("PurePursuitController/target_speed")) _target_speed = *v;
    if (auto v = _config_params.get_param<float>("PurePursuitController/torque_lim")) _torque_lim = *v;
}
