#include <algorithm>
#include <cmath>

#include <StateTracker.hpp>
#include <Telemetry.hpp>
#include <cmath>
#include <foxglove/PointCloud.pb.h>
#include <foxglove/websocket/parameter.hpp>

using namespace core;

namespace {
  constexpr double sample_rate_hz = 1000.0;
  constexpr double accel_filter_cutoff_hz = 10.0;
  constexpr double max_accel_m_ss = 20;
}

StateTracker::StateTracker()
    : _low_pass_filters{
        core::ButterworthLowPass2(sample_rate_hz, accel_filter_cutoff_hz),
        core::ButterworthLowPass2(sample_rate_hz, accel_filter_cutoff_hz),
        core::ButterworthLowPass2(sample_rate_hz, accel_filter_cutoff_hz)} 
{
    const auto mount = [](const std::string& name) {
        return FoxgloveServer::instance().get_param<float>("static_transforms/" + name).value();
    };
    _T_base_lidar = Eigen::Translation3d(mount("lidar_x_m"), mount("lidar_y_m"), mount("lidar_z_m")) *
                    Eigen::AngleAxisd(mount("lidar_yaw_deg") * M_PI / 180.0, Eigen::Vector3d::UnitZ());
}

/****************************************************************
 * Public class methods
 ****************************************************************/
void core::StateTracker::create() {
    StateTracker* expected = nullptr;
    StateTracker* local = new StateTracker();
    if(!_s_instance.compare_exchange_strong(expected, local, std::memory_order_release, std::memory_order_relaxed)) {
        // Already initialized, delete local instance
        delete local;
    }
}

core::StateTracker& core::StateTracker::instance() {
    StateTracker* instance = _s_instance.load(std::memory_order_acquire);
    assert(instance != nullptr && "StateTracker has not been initialized");
    return *instance;
}

void core::StateTracker::destroy() {
    StateTracker* instance = _s_instance.exchange(nullptr, std::memory_order_acq_rel);
    if (instance) {
        delete instance;
    }
}

void StateTracker::set_previous_control_output(core::ControllerOutput &prev_controller_output) {
    std::unique_lock lk(_state_mutex);
    _vehicle_state.prev_controller_output = prev_controller_output;
}

// TODO: we should rename this to like update_state
void StateTracker::handle_receive_protobuf_message(std::shared_ptr<google::protobuf::Message> msg) {
    if (msg->GetDescriptor() == foxglove::PointCloud::descriptor()) {
        auto in_msg = std::static_pointer_cast<const foxglove::PointCloud>(msg);
        {
            std::unique_lock lk(_dv_state_mutex);
            _dv_state.lidar_cloud = in_msg;
        }
        _dv_state_cv.notify_all();
    } else if (msg->GetDescriptor() == hytech_msgs::VNData::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech_msgs::VNData>(msg);
        xyz_vec<float> body_vel_ms = {(in_msg->vn_vel_m_s().x()), (in_msg->vn_vel_m_s().y()),
                                      (in_msg->vn_vel_m_s().z())};

        xyz_vec<float> body_accel_mss = {(in_msg->vn_linear_accel_m_ss().x()),
                                         (in_msg->vn_linear_accel_m_ss().y()),
                                         (in_msg->vn_linear_accel_m_ss().z())};

        xyz_vec<float> angular_rate_rads = {(in_msg->vn_angular_rate_rad_s().x()),
                                            (in_msg->vn_angular_rate_rad_s().y()),
                                            (in_msg->vn_angular_rate_rad_s().z())};

        ypr_vec<float> ypr_rad = {(in_msg->vn_ypr_rad().yaw()), (in_msg->vn_ypr_rad().pitch()),
                                  (in_msg->vn_ypr_rad().roll())};

        auto ins_mode_int = in_msg->status().ins_mode_int();
        auto vel_u = in_msg->status().ins_vel_u();

        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.current_body_vel_ms = body_vel_ms;
            _vehicle_state.current_body_accel_mss = body_accel_mss;
            _vehicle_state.current_angular_rate_rads = angular_rate_rads;
            _vehicle_state.current_ypr_rad = ypr_rad;
            _vehicle_state.ins_status.status_mode = ins_mode_int;
            _vehicle_state.ins_status.vel_uncertainty = vel_u;
        }
    } else if (msg->GetDescriptor() == hytech_msgs::OMSData::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech_msgs::OMSData>(msg);
        const uint64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        
        std::array<float, 3> raw_acc_data = {
            in_msg->acc_m_ss().x(),
            in_msg->acc_m_ss().y(),
            in_msg->acc_m_ss().z()
        };    
        std::array<float, 3> filtered_acc_data;
        for (int i = 0; i < 3; i++) {
            float accel = raw_acc_data[i];
            if (accel < -max_accel_m_ss) {
                accel = -max_accel_m_ss;
            } else if (accel > max_accel_m_ss) {
                accel = max_accel_m_ss;
            }
            accel = _median_filters[i].step(accel);
            accel = _low_pass_filters[i].step(accel);
            filtered_acc_data[i] = accel;
        }
        in_msg->mutable_filtered_acc_m_ss()->set_x(filtered_acc_data[0]);
        in_msg->mutable_filtered_acc_m_ss()->set_y(filtered_acc_data[1]);
        in_msg->mutable_filtered_acc_m_ss()->set_z(filtered_acc_data[2]);
        core::log(in_msg);
        _odometry.update(*in_msg, now_ns);
    } else if (msg->GetDescriptor() == hytech_msgs::VCRData_s::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech_msgs::VCRData_s>(msg);
        bool is_rtd = (in_msg->status().vehicle_state() == hytech_msgs::VehicleState_e::READY_TO_DRIVE);
        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.is_ready_to_drive = is_rtd;
        }
    } else if (msg->GetDescriptor() == hytech_msgs::ACUAllData::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech_msgs::ACUAllData>(msg);
        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.acc_data.min_cell_voltage = in_msg->core_data().min_cell_voltage();
        }
    } else if (msg->GetDescriptor() == foxglove::PointCloud::descriptor()) {
        // UPDATE driverless vehicle state
    } else if (msg->GetDescriptor() == hytech_msgs::pose::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech_msgs::pose>(msg);
        const auto& q = in_msg->orientation();
        const float yaw = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                                     1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.vehicle_position_map_frame = {in_msg->position().x(), in_msg->position().y(), 0.0f};
            _vehicle_state.vehicle_heading_map_frame_unit_vector = {std::cos(yaw), std::sin(yaw), 0.0f};
        }
    } else {
        _receive_low_level_state(msg);
    }
    _update_estimators();
}

std::pair<core::VehicleState, bool> StateTracker::vehicle_state() {
    auto state_is_valid = _validate_timestamps(_timestamp_array);

    VehicleState current_state  = { };

    {
        std::unique_lock lk(_state_mutex);
        _vehicle_state.state_is_valid = state_is_valid;
        current_state = _vehicle_state;
        if (_pose_map_from_odom) {
            const Eigen::Isometry2d pose_map = *_pose_map_from_odom * _odometry.latest_pose();
            const float yaw = std::atan2(pose_map.linear()(1, 0), pose_map.linear()(0, 0));
            current_state.vehicle_position_map_frame = {static_cast<float>(pose_map.translation().x()), static_cast<float>(pose_map.translation().y()), 0.0f};
            current_state.vehicle_heading_map_frame_unit_vector = {std::cos(yaw), std::sin(yaw), 0.0f};
        }
    }

    return {current_state, state_is_valid};
}

/* 3 scan periods at 20hz: long enough to ride out a dropped scan, short enough to catch a dead sensor */
static constexpr std::chrono::milliseconds LIDAR_TIMEOUT(250);

core::DriverlessState StateTracker::dv_state() {
    DriverlessState current_state;

    {
        /* Copying DriverlessState is a shared_ptr refcount bump, not a point-data copy. */
        std::unique_lock lk(_dv_state_mutex);
        current_state = _dv_state;
    }

    current_state.lidar_is_valid = false;
    if (current_state.lidar_cloud) {
        auto scan_time_ns = google::protobuf::util::TimeUtil::TimestampToNanoseconds(current_state.lidar_cloud->timestamp());
        auto curr_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        current_state.lidar_is_valid = (curr_time_ns - scan_time_ns) < std::chrono::nanoseconds(LIDAR_TIMEOUT).count();
    }

    return current_state;
}

std::shared_ptr<const foxglove::PointCloud> StateTracker::wait_for_scan(
    const std::shared_ptr<const foxglove::PointCloud>& last, const std::chrono::milliseconds timeout) {
    std::unique_lock lk(_dv_state_mutex);
    _dv_state_cv.wait_for(lk, timeout, [&] { return _dv_state.lidar_cloud && _dv_state.lidar_cloud != last; });
    return _dv_state.lidar_cloud != last ? _dv_state.lidar_cloud : nullptr;
}

std::optional<Eigen::Isometry2d> StateTracker::odom_pose(uint64_t timestamp_ns, std::chrono::nanoseconds timeout) {
    return _odometry.pose(timestamp_ns, timeout);
}

Eigen::Vector3d StateTracker::odom_twist() {
    return _odometry.twist();
}

void StateTracker::set_pose_map_from_odom(const Eigen::Isometry2d& pose_map_from_odom) {
    std::unique_lock lk(_state_mutex);
    _pose_map_from_odom = pose_map_from_odom;
}

void StateTracker::set_dv_path(std::shared_ptr<const std::vector<xyz_vec<float>>> path) {
    std::unique_lock lk(_dv_state_mutex);
    _dv_state.path = std::move(path);
}

void StateTracker::set_cone_observations(std::shared_ptr<const dv_msgs::Cones> cones) {
    std::unique_lock lk(_dv_state_mutex);
    _dv_state.cone_observations = std::move(cones);
}

void StateTracker::set_ground_truth_cones(std::shared_ptr<const dv_msgs::Cones> cones) {
    std::unique_lock lk(_dv_state_mutex);
    _dv_state.ground_truth_cones = std::move(cones);
}

void StateTracker::set_ground_truth_pose(double x, double y, double yaw) {
    std::unique_lock lk(_dv_state_mutex);
    _dv_state.has_ground_truth_pose = true;
    _dv_state.ground_truth_x = x;
    _dv_state.ground_truth_y = y;
    _dv_state.ground_truth_yaw = yaw;
}

void StateTracker::set_camera_detections(const std::string& camera, uint64_t capture_ns,
                                         std::shared_ptr<const std::vector<ConeDetection>> detections) {
    if (!capture_ns || !detections) return;
    {
        std::lock_guard lock(_dv_state_mutex);
        auto& history = _camera_history[camera];
        history[capture_ns] = std::move(detections);
        while (history.size() > 64) history.erase(history.begin());
    }
    _dv_state_cv.notify_all();
}

core::CameraDetections StateTracker::camera_detections_at(uint64_t scan_ns) {
    std::unique_lock lock(_dv_state_mutex);
    _dv_state_cv.wait_for(lock, std::chrono::milliseconds(100), [&] {
        return !_camera_history.empty() && std::all_of(_camera_history.begin(), _camera_history.end(),
            [&](const auto& camera) { return camera.second.rbegin()->first >= scan_ns; });
    });
    CameraDetections matched;
    for (const auto& [camera, history] : _camera_history) {
        uint64_t best_delta = 50'000'001;
        for (const auto& [capture_ns, detections] : history) {
            const uint64_t delta = capture_ns > scan_ns ? capture_ns - scan_ns : scan_ns - capture_ns;
            if (delta < best_delta) {
                best_delta = delta;
                matched[camera] = detections;
            }
        }
    }
    return matched;
}

static constexpr std::chrono::milliseconds TELEOP_TIMEOUT(500);

void StateTracker::set_teleop_command(const TeleopCommand& command) {
    std::unique_lock lk(_teleop_mutex);
    _teleop_command = command;
}

std::pair<core::TeleopCommand, bool> StateTracker::teleop_command() {
    TeleopCommand current_command;
    {
        std::unique_lock lk(_teleop_mutex);
        current_command = _teleop_command;
    }

    bool is_valid = current_command.recv_time.time_since_epoch().count() > 0 &&
                    (std::chrono::steady_clock::now() - current_command.recv_time) < TELEOP_TIMEOUT;

    return {current_command, is_valid};
}

/****************************************************************
 * Private class methods
 ****************************************************************/
template <size_t ind, typename inverter_dynamics_message>
void StateTracker::_handle_set_inverter_dynamics(std::shared_ptr<google::protobuf::Message> msg) {
    auto in_msg = std::static_pointer_cast<inverter_dynamics_message>(msg);
    {
        std::unique_lock lk(_state_mutex);
        _raw_input_data.raw_inverter_torques.set_from_index<ind>(in_msg->actual_torque_nm());
        _raw_input_data.raw_inverter_power.set_from_index<ind>(in_msg->actual_power_w());
        _vehicle_state.current_rpms.set_from_index<ind>(in_msg->actual_speed_rpm());
        _vehicle_state.current_torques_nm = _raw_input_data.raw_inverter_torques;
    }
}

template <size_t ind, typename inverter_temps_message>
void StateTracker::_handle_set_inverter_temps(std::shared_ptr<google::protobuf::Message> msg) {
    
    auto in_msg = std::static_pointer_cast<inverter_temps_message>(msg);
    {
        std::unique_lock lk(_state_mutex);
        _vehicle_state.dt_data.inverter_igbt_temps_c.set_from_index<ind>(in_msg->igbt_temp());
        _vehicle_state.dt_data.inverter_temps_c.set_from_index<ind>(in_msg->inverter_temp());
        _vehicle_state.dt_data.inverter_motor_temps_c.set_from_index<ind>(in_msg->motor_temp());
    }
}

void StateTracker::_receive_low_level_state(std::shared_ptr<google::protobuf::Message> msg) {
    if (msg->GetDescriptor() == hytech::rear_suspension::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech::rear_suspension>(msg);
        {
            std::unique_lock lk(_state_mutex);
            _timestamp_array[0] = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::high_resolution_clock::now().time_since_epoch());
            _raw_input_data.raw_load_cell_values.RL = in_msg->rl_load_cell();
            _raw_input_data.raw_load_cell_values.RR = in_msg->rr_load_cell();
            _raw_input_data.raw_shock_pot_values.RL = in_msg->rl_shock_pot();
            _raw_input_data.raw_shock_pot_values.RR = in_msg->rr_shock_pot();
            _vehicle_state.loadcells = _raw_input_data.raw_load_cell_values;
            _vehicle_state.suspension_potentiometers_mm = _raw_input_data.raw_shock_pot_values;
        }
    } else if (msg->GetDescriptor() == hytech::front_suspension::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech::front_suspension>(msg);
        {
            std::unique_lock lk(_state_mutex);
            _timestamp_array[1] = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::high_resolution_clock::now().time_since_epoch());
            _raw_input_data.raw_load_cell_values.FL = in_msg->fl_load_cell();
            _raw_input_data.raw_load_cell_values.FR = in_msg->fr_load_cell();
            _raw_input_data.raw_shock_pot_values.FL = in_msg->fl_shock_pot();
            _raw_input_data.raw_shock_pot_values.FR = in_msg->fr_shock_pot();
            _vehicle_state.loadcells = _raw_input_data.raw_load_cell_values;
            _vehicle_state.suspension_potentiometers_mm = _raw_input_data.raw_shock_pot_values;
        }
    } else if (msg->GetDescriptor() == hytech::pedals_system_data::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech::pedals_system_data>(msg);
        core::DriverInput input = {(in_msg->accel_pedal()), (in_msg->brake_pedal())};
        {
            std::unique_lock lk(_state_mutex);
            _timestamp_array[2] = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::high_resolution_clock::now().time_since_epoch());
            _vehicle_state.input = input;
        }
    } else if (msg->GetDescriptor() == hytech::steering_data::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech::steering_data>(msg);
        {
            std::unique_lock lk(_state_mutex);
            _timestamp_array[3] = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::high_resolution_clock::now().time_since_epoch());
            _raw_input_data.raw_steering_analog = in_msg->steering_analog_raw();
            _raw_input_data.raw_steering_digital = in_msg->steering_digital_raw();
            _vehicle_state.received_steering_angle = true;
            _vehicle_state.last_steering_recv_time = std::chrono::steady_clock::now();
        }
    } else if (msg->GetDescriptor() == hytech::em_measurement::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech::em_measurement>(msg);
        float em_voltage = in_msg->em_voltage();
        float em_current = in_msg->em_current();
        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.old_energy_meter_kw = (-1.0f * em_voltage * em_current / 1000.0f);
        }
    } 
    else {
        _receive_inverter_states(msg);
    }
}

void StateTracker::_receive_inverter_states(std::shared_ptr<google::protobuf::Message> msg) {
    auto descriptor = msg->GetDescriptor();
    if (descriptor == hytech::inv1_dynamics::descriptor()) {
        _handle_set_inverter_dynamics<0, hytech::inv1_dynamics>(msg);
    } else if (descriptor == hytech::inv2_dynamics::descriptor()) {
        _handle_set_inverter_dynamics<1, hytech::inv2_dynamics>(msg);
    } else if (descriptor == hytech::inv3_dynamics::descriptor()) {
        _handle_set_inverter_dynamics<2, hytech::inv3_dynamics>(msg);
    } else if (descriptor == hytech::inv4_dynamics::descriptor()) {
        _handle_set_inverter_dynamics<3, hytech::inv4_dynamics>(msg);
    } else if (descriptor == hytech::inv1_temps::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech::inv1_temps>(msg);
        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.dt_data.inverter_igbt_temps_c.FL = in_msg->igbt_temp();
            _vehicle_state.dt_data.inverter_temps_c.FL = in_msg->inverter_temp();
            _vehicle_state.dt_data.inverter_motor_temps_c.FL = in_msg->motor_temp();
        }
    } else if (descriptor == hytech::inv2_temps::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech::inv2_temps>(msg);
        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.dt_data.inverter_igbt_temps_c.FR = in_msg->igbt_temp();
            _vehicle_state.dt_data.inverter_temps_c.FR = in_msg->inverter_temp();
            _vehicle_state.dt_data.inverter_motor_temps_c.FR = in_msg->motor_temp();
        }
    } else if (descriptor == hytech::inv3_temps::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech::inv3_temps>(msg);
        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.dt_data.inverter_igbt_temps_c.RL = in_msg->igbt_temp();
            _vehicle_state.dt_data.inverter_temps_c.RL = in_msg->inverter_temp();
            _vehicle_state.dt_data.inverter_motor_temps_c.RL = in_msg->motor_temp();
        }
    } else if (descriptor == hytech::inv4_temps::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech::inv4_temps>(msg);
        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.dt_data.inverter_igbt_temps_c.RR = in_msg->igbt_temp();
            _vehicle_state.dt_data.inverter_temps_c.RR = in_msg->inverter_temp();
            _vehicle_state.dt_data.inverter_motor_temps_c.RR = in_msg->motor_temp();
        }
    } else if (descriptor == hytech::inv1_overload::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech::inv1_overload>(msg);
        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.motor_overload_percentages.FL = in_msg->motor_overload_percentage();
        }
    } else if (descriptor == hytech::inv2_overload::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech::inv2_overload>(msg);
        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.motor_overload_percentages.FR = in_msg->motor_overload_percentage();
        }
    } else if (descriptor == hytech::inv3_overload::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech::inv3_overload>(msg);
        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.motor_overload_percentages.RL = in_msg->motor_overload_percentage();
        }
    } else if (descriptor == hytech::inv4_overload::descriptor()) {
        auto in_msg = std::static_pointer_cast<hytech::inv4_overload>(msg);
        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.motor_overload_percentages.RR = in_msg->motor_overload_percentage();
        }
    } else if(descriptor == hytech::inv1_status::descriptor()) {
        
        auto in_msg = std::static_pointer_cast<hytech::inv1_status>(msg);
        auto voltage = in_msg->dc_bus_voltage();
        {
            std::unique_lock lk(_state_mutex);
            _vehicle_state.acc_data.pack_voltage = static_cast<float>(voltage);
        }
    }
}

void StateTracker::_update_estimators() {
    std::unique_lock lk(_state_mutex);

    // Update the fz estimator
    estimation::fz_control_input_vector u;
    u <<
        _vehicle_state.current_body_accel_mss.x, _vehicle_state.current_body_accel_mss.y;
    _fz_estimator.predict(u);
    _fz_estimator.update(_vehicle_state.loadcells.FL, _vehicle_state.loadcells.FR, _vehicle_state.loadcells.RL, _vehicle_state.loadcells.RR);

    auto estimates = _fz_estimator.getEstimates();

    std::shared_ptr<hytech_msgs::FzEstimator> fz_estimate = std::make_shared<hytech_msgs::FzEstimator>();

    fz_estimate->set_fl_fz_estimate(estimates(0));
    fz_estimate->set_fr_fz_estimate(estimates(1));
    fz_estimate->set_rl_fz_estimate(estimates(2));
    fz_estimate->set_rr_fz_estimate(estimates(3));
        
    core::log(fz_estimate);

    // Update the steering estimator
    if (_vehicle_state.received_steering_angle) {
        _steering_estimator.update(_raw_input_data.raw_steering_analog, _raw_input_data.raw_steering_digital);
        _vehicle_state.steering_angle_deg = _steering_estimator.get_steering_angle_degs();
        _vehicle_state.steering_column_angle_deg = _steering_estimator.get_column_angle_degs();
        _vehicle_state.updated_steering_estimator = true;
    }

    std::shared_ptr<hytech_msgs::SteeringEstimator> steering_estimate = std::make_shared<hytech_msgs::SteeringEstimator>();
    steering_estimate->set_steering_angle_deg(_steering_estimator.get_steering_angle_degs());
    steering_estimate->set_steering_angle_rads(_steering_estimator.get_steering_angle_rads());
    steering_estimate->set_column_angle_deg(_steering_estimator.get_column_angle_degs());
    core::log(steering_estimate);
}

template <size_t arr_len>
bool StateTracker::_validate_timestamps(const std::array<std::chrono::microseconds, arr_len> &timestamp_arr) {
    std::array<std::chrono::microseconds, arr_len> timestamp_array_to_sort;
    
    {
        std::unique_lock lk(_state_mutex);
        timestamp_array_to_sort = timestamp_arr;
    }

    auto debug_copy = timestamp_array_to_sort;
    const std::chrono::microseconds threshold(500000); // 500 milliseconds in microseconds

    // Sort the array
    std::sort(timestamp_array_to_sort.begin(), timestamp_array_to_sort.end());

    // Check if the range between the smallest and largest timestamps is within the threshold
    auto min_stamp = timestamp_array_to_sort.front();
    auto max_stamp = timestamp_array_to_sort.back();

    bool within_threshold = (max_stamp - min_stamp) <= threshold;

    auto curr_time = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::high_resolution_clock::now().time_since_epoch());

    constexpr std::chrono::seconds debug_print_period(1);
    
    bool all_members_received = min_stamp.count() > 0; // count here is the count in microseconds
    bool last_update_recent_enough =
        (std::chrono::duration_cast<std::chrono::microseconds>(curr_time - max_stamp)) < threshold;

    // TEMP DEBUG
    bool valid = within_threshold && all_members_received && last_update_recent_enough;
    if (!valid) {
        static int dbg = 0;
        if (dbg++ % 250 == 0) {
            spdlog::warn("[DBG] validate_ts: all_recv={} within_thresh={} recent={} stamps=[{},{},{},{}]",
                all_members_received, within_threshold, last_update_recent_enough,
                debug_copy[0].count(), debug_copy[1].count(), debug_copy[2].count(), debug_copy[3].count());
        }
    }
    return valid;
}
