#pragma once

#include <Controller.hpp>
#include <StateTracker.hpp>
#include <optional>
#include <vector>

using namespace core;

namespace control {

class PurePursuitController {
   public:
    bool init();
    float get_dt_sec() { return 0.01f; }
    ControllerOutput step(const VehicleState& in);

   private:
    struct Steering {
        float angle_rad;
        xyz_vec<float> target;
    };

    /* Front-wheel angle (rad) that arcs onto the point one lookahead past the
     * closest path point, and that point */
    std::optional<Steering> _steering(
        const VehicleState& in, const std::vector<xyz_vec<float>>& path) const;

    float _lookahead_dist = 3.5f;
    float _wheelbase = 1.53f;
    float _target_speed = 7.0f;
    float _torque_lim = 5.0f;

    const std::optional<float> min_angle_deg = core::FoxgloveServer::instance().get_param<float>("kraken_comms/min_angle_deg");
    const std::optional<float> max_angle_deg = core::FoxgloveServer::instance().get_param<float>("kraken_comms/max_angle_deg");
    static constexpr float COLUMN_TO_WHEEL = 0.2428f;
};

}  // namespace control
