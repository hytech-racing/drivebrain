#pragma once

#include <Controller.hpp>
#include <StateTracker.hpp>
#include <optional>
#include <vector>
#include "FoxgloveServer.hpp"

using namespace core;

namespace control {

class PurePursuitController {
   public:
    bool init();
    float get_dt_sec() { return 0.01f; }
    std::optional<ControllerOutput> step(const VehicleState& in);

   private:
    struct Steering {
        float angle_rad;
        xyz_vec<float> target;
    };

    /* Front-wheel angle (rad) that arcs onto the point one lookahead past the
     * closest path point, and that point */
    std::optional<Steering> _steering(
        const VehicleState& in, const std::vector<xyz_vec<float>>& path) const;

    FoxgloveServer& _config_params = core::FoxgloveServer::instance();

    std::chrono::steady_clock::time_point _last_refresh{};
    void _refresh_params();

    std::optional<float> _lookahead_dist = _config_params.get_param<float>("PurePursuitController/lookahead_dist");
    std::optional<float> _target_speed = _config_params.get_param<float>("PurePursuitController/target_speed");
    std::optional<float> _torque_lim = _config_params.get_param<float>("PurePursuitController/torque_lim");
    float _wheelbase = 1.53f;

    const std::optional<float> min_angle_deg = _config_params.get_param<float>("kraken_comms/min_angle_deg");
    const std::optional<float> max_angle_deg = _config_params.get_param<float>("kraken_comms/max_angle_deg");
    static constexpr float COLUMN_TO_WHEEL = 0.2428f;
};

}  // namespace control
