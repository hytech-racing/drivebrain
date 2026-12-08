#pragma once

#include <condition_variable>
#include <cstdint>
#include <map>
#include <optional>
#include <foxglove/PointCloud.pb.h>
#include <foxglove/websocket/base64.hpp>
#include <foxglove/websocket/websocket_notls.hpp>
#include <foxglove/websocket/websocket_server.hpp>
#include <foxglove/websocket/server_factory.hpp>
#include <google/protobuf/descriptor.pb.h>
#include <google/protobuf/util/time_util.h>
#include <vector> 
#include <string> 
#include <fstream> 
#include <thread>
#include <chrono>
#include <spdlog/spdlog.h>

#include "hytech_msgs.pb.h"
#include "ht_can.pb.h"
#include "dv_msgs.pb.h"
#include "FzEstimator.h"
#include "SteeringEstimator.h"
#include "Odometry.hpp"
#include "MedianFilter.hpp"
#include "ButterworthLowPass2.hpp"

/**
 * The state tracker acts as a thread-safe translation unit
 * between our comms interfaces and the rest of the program. It keeps track 
 * of current internal vehicle state, and observed external state.
 */
namespace core {

    /**
     * @struct Represents a vehicle vector (4 elements of any type)
     */
    template <typename T>
    struct veh_vec {

        T FL;
        T FR;
        T RL;
        T RR;

        template<size_t ind>
        void set_from_index(T val) {
            static_assert(ind <= 3, "ERROR: index cannot be greater than 3");
            if constexpr (ind == 0) {
                FL = val;
            } else if(ind == 1) {
                FR = val;
            } else if(ind == 2) {
                RL = val;
            } else {
                RR = val;
            }
        }
        
        template <size_t ind>
        T get_from_index() {
            static_assert(ind <= 3, "ERROR: index cannot be greater than 3");
            if constexpr (ind == 0) {
                return FL;
            } else if(ind == 1) {
                return FR;
            } else if(ind == 2) {
                return RL;
            } else {
                return RR;
            }
        }

    };

    /**
     * @struct Represents an xyz vector (3 elements of any type)
     */
    template <typename T>
    struct xyz_vec {
        T x;
        T y;
        T z;
    };

    /**
     * @struct Represents a ypr vector (3 elements of any type that represent angle)
     */
    template <typename T>
    struct ypr_vec  {   
        T yaw;
        T pitch;
        T roll;
    };

    /**
     * @struct Represents raw sensor data
     */
    struct RawInputData  {
        veh_vec<float> raw_load_cell_values;
        veh_vec<float> raw_shock_pot_values;
        float raw_steering_analog;
        float raw_steering_digital;
        veh_vec<float> raw_inverter_torques;
        veh_vec<float> raw_inverter_power;
    };

    /**
     * @struct position
     */
    struct Position {
        double lat;
        double lon;
        bool valid;
    };

    /**
     * @struct A teleop command from the Foxglove teleop panel, as a Twist.
     * Forward speed and yaw rate get mapped to torque and steering by the app.
     */
    struct TeleopCommand {
        float linear_x;
        float angular_z;
        std::chrono::steady_clock::time_point recv_time;
    };

    /**
     * @struct Contains requested pedals information
     */
    struct DriverInput {
        float requested_accel; // float from 0 to 1 representing percent of accel pedal travel
        float requested_brake; // float from 0 to 1 representing pedal travel of brake
    };

    /**
     * @struct Contains the torque outputs of the controller
     */
    struct ControllerTorqueOut {
        veh_vec<float> res_torque_lim_nm;
    };

    /**
     * @struct Represents the outputs of the tire model 
     */
    struct TireDynamics {
        veh_vec<xyz_vec<float>> tire_forces_n;
        veh_vec<xyz_vec<float>> tire_moments_nm;
        veh_vec<float> accel_saturation_nm;
        veh_vec<float> brake_saturation_nm;
        float v_y_lm;
        float psi_dot_lm_rad_s;
        TireDynamics() {
            tire_forces_n = {};
            tire_moments_nm = {};
            accel_saturation_nm = {};
            brake_saturation_nm = {};
            v_y_lm = 0;
            psi_dot_lm_rad_s = 0;
        }
    };

    /**
     * @struct Represents more specific outputs of the controller 
     * re. torque vectoring statuses
     */
    struct TorqueVectoringStatus {
        veh_vec<float> torque_additional_nm;
        float additional_mz_moment_nm;
        float des_psi_dot;
        float psi_dot_err;
        float perceived_vx;
        float integral_yaw_rate_err;
        float perceived_psi_dot;
    };

    /**
     * @struct Collection of desired speed and torques
     */
    struct SpeedControlOut {
        int64_t mcu_recv_millis;
        veh_vec<float> desired_rpms;
        veh_vec<float> torque_lim_nm;
    };

    /**
     * @struct A specific torque control out
     */
    struct TorqueControlOut {
        veh_vec<float> desired_torques_nm;
    };


    /**
     * @struct A controller output
     */
    struct ControllerOutput {
        std::variant<SpeedControlOut, TorqueControlOut, std::monostate> out;
        // To only be set in a driverless context
        std::optional<float> desired_steering_deg;
        // Map-frame point the steering is aiming at, for path-tracking controllers
        std::optional<xyz_vec<float>> lookahead_point_map_frame;
    };

    /**
     * @struct Contains the health of our ins 
     */
    struct INSStatus {
        float vel_uncertainty;
        int status_mode;
    };

    /**
     * @struct Contains drivetrain information
     */
    struct DrivetrainData {
        veh_vec<float> inverter_igbt_temps_c;
        veh_vec<float> inverter_temps_c;
        veh_vec<float> inverter_motor_temps_c;
    };

    /**
     * @struct Contains accumulator information
     */
    struct AccumulatorData {
        float min_cell_voltage;
        float pack_voltage;
    };

    /**
     * @struct Contains a wealth of data
     * representing the entire internal 
     * state of the vehicle. 
     */
    struct VehicleState {
        bool is_ready_to_drive; 
        DriverInput input;
        xyz_vec<float> current_body_vel_ms;
        xyz_vec<float> current_body_accel_mss;
        xyz_vec<float> current_angular_rate_rads;
        ypr_vec<float> current_ypr_rad;
        veh_vec<float> current_rpms;
        veh_vec<float> motor_overload_percentages;
        bool state_is_valid;
        int prev_MCU_recv_millis;
        float steering_angle_deg;
        float steering_column_angle_deg;
        bool received_steering_angle = false;
        bool updated_steering_estimator = false;
        /* steady_clock time the last steering_data message arrived, used to detect stale steering feedback */
        std::chrono::steady_clock::time_point last_steering_recv_time{};
        ControllerOutput prev_controller_output;
        TireDynamics tire_dynamics;
        veh_vec<float> driver_torque;
        veh_vec<float> suspension_potentiometers_mm;
        Position vehicle_position;
        veh_vec<float> loadcells;
        veh_vec<float> current_torques_nm;
        INSStatus ins_status;
        float old_energy_meter_kw;
        DrivetrainData dt_data;
        AccumulatorData acc_data;

        xyz_vec<float> vehicle_position_map_frame;
        xyz_vec<float> vehicle_heading_map_frame_unit_vector;
    };

    enum class ControllerManagerStatus
    {
        NO_ERROR = 0,
        ERROR_CONTROLLER_INDEX_OUT_OF_RANGE = 1,
        ERROR_SPEED_TOO_HIGH = 2,
        ERROR_TORQUE_TOO_HIGH = 3,
        ERROR_DRIVER_ON_PEDAL = 4,
        ERROR_CONTROLLER_NO_TORQUE_OR_SPEED_OUTPUT = 5,
        ERROR_OUTPUT_EXCEEDS_PHYS_LIMITS = 6,
        ERROR_REQUESTING_SAME_CTR_TYPE = 7,
        NUM_CONTROLLER_MANAGER_STATUSES = 8,
        ERROR_NULLPTR_CONTROLLER = 9
    };

    struct ControllerManagerState
    {
        ControllerManagerStatus current_status;
        ControllerOutput current_controller_output;
    };

    struct LidarPoint { float x, y, z; };
    static_assert(sizeof(LidarPoint) == 12);

    struct PointView {
        const LidarPoint* ptr = nullptr;
        std::size_t n = 0;
        std::size_t size() const { return n; }
        const LidarPoint& operator[](std::size_t i) const { return ptr[i]; }
        const LidarPoint* begin() const { return ptr; }
        const LidarPoint* end() const { return ptr + n; }
    };

    inline PointView points(const foxglove::PointCloud& pc) {
        return {reinterpret_cast<const LidarPoint*>(pc.data().data()), pc.data().size() / sizeof(LidarPoint)};
    }

    inline std::shared_ptr<const foxglove::PointCloud> to_cloud(const std::vector<LidarPoint>& pts,
                                                                const foxglove::PointCloud& src) {
        auto out = std::make_shared<foxglove::PointCloud>();
        *out->mutable_timestamp() = src.timestamp();
        out->set_frame_id(src.frame_id());
        *out->mutable_pose() = src.pose();
        out->set_point_stride(sizeof(LidarPoint));
        const char* names[] = {"x", "y", "z"};
        for (int i = 0; i < 3; i++) {
            auto* field = out->add_fields();
            field->set_name(names[i]);
            field->set_offset(i * sizeof(float));
            field->set_type(foxglove::PackedElementField::FLOAT32);
        }
        out->set_data(reinterpret_cast<const char*>(pts.data()), pts.size() * sizeof(LidarPoint));
        return out;
    }


    /**
     * A YOLO cone detection in full-res upright camera pixels, the image the camera intrinsics describe
     */
    struct ConeDetection {
        float x0, y0, x1, y1;
        dv_msgs::Cones::ConeColor color;
        float score;
    };

    using CameraDetections = std::map<std::string, std::shared_ptr<const std::vector<ConeDetection>>>;

    /* Maps a detector class name ("blue", "yellow", "orange", ...) to a cone color */
    inline dv_msgs::Cones::ConeColor cone_color_from_name(const std::string& name) {
        if (name == "blue") return dv_msgs::Cones::BLUE;
        if (name == "yellow") return dv_msgs::Cones::YELLOW;
        if (name == "orange") return dv_msgs::Cones::ORANGE_SMALL;
        return dv_msgs::Cones::UNKNOWN;
    }

    /**
     * @struct Contains driverless data representing the entire internal
     * and external state of the vehicle
     */
    struct DriverlessState {
        std::shared_ptr<const foxglove::PointCloud> lidar_cloud;
        bool lidar_is_valid;
        std::shared_ptr<const dv_msgs::Cones> cone_observations;
        // Full colored track map from the sim, map frame. Only set in HOOTL
        std::shared_ptr<const dv_msgs::Cones> ground_truth_cones;
        // True car pose from the sim (x, y, yaw), same frame as ground_truth_cones. Only set in HOOTL
        bool has_ground_truth_pose = false;
        double ground_truth_x = 0.0, ground_truth_y = 0.0, ground_truth_yaw = 0.0;
        std::shared_ptr<const std::vector<xyz_vec<float>>> path;
    };


    /**
     * Allows different communications interfaces
     * to update the internal state of drivebrain in a thread-safe manner
     */
    class StateTracker {

        public: 

            /**
             * Constructor for initializing a new StateTracker singleton instance
             */
            static void create(); 

            /**
             * Fetches the StateTracker singleton instance
             */
            static StateTracker& instance(); 

            /* Destroys the StateTracker singleton instance */
            static void destroy(); 

            /* Destructs an instnace of the StateTracker */
            ~StateTracker() {
                spdlog::info("Destructing state tracker");

                _s_instance.store(nullptr, std::memory_order_release);
                spdlog::info("State tracker instance released");
            }

            /**
             * Receives a protobuf message and adds any useful information to the internal 
             * vehicle state. 
             * 
             * @param message the message with information to add. 
             */
            void handle_receive_protobuf_message(std::shared_ptr<google::protobuf::Message> message);
            
            /**
             * Sets the previous control output of the controller
             * 
             * @param previous_control_output the previous output of the controller
             */
            void set_previous_control_output(ControllerOutput &previous_control_output);
            
            /**
             * Returns a pair of the current vehicle state and whether or not it's valid given the timestamps
             * 
             * @return the vehicle state and whether or not its valid. 
             */
            std::pair<core::VehicleState, bool> vehicle_state();

            /**
             * Returns the current driverless state. Consumers judge freshness themselves off
             * the recv times in the struct, since each one wants its own staleness threshold.
             *
             * @return the driverless state.
             */
            DriverlessState dv_state();

            /**
             * Blocks until a scan newer than `last` arrives.
             *
             * @param timeout how long to wait before giving up
             * @return the new scan, or nullptr on timeout
             */
            std::shared_ptr<const foxglove::PointCloud> wait_for_scan(
                const std::shared_ptr<const foxglove::PointCloud>& last, std::chrono::milliseconds timeout);

            /**
             * Sets the latest planned path produced by the autonomy stack.
             *
             * @param path the planned path, map frame
             */
            void set_dv_path(std::shared_ptr<const std::vector<xyz_vec<float>>> path);

            /**
             * Sets the latest cone observations produced by perception.
             *
             * @param cones the observed cones, vehicle frame
             */
            void set_cone_observations(std::shared_ptr<const dv_msgs::Cones> cones);

            /**
             * Sets the ground-truth track map sent by the sim.
             *
             * @param cones every cone on the track with its true color, map frame
             */
            void set_ground_truth_cones(std::shared_ptr<const dv_msgs::Cones> cones);

            /** Sets the true car pose sent by the sim (the car's reference point, same frame as the ground-truth cones). */
            void set_ground_truth_pose(double x, double y, double yaw);

            /**
             * Buffers camera detections by image capture time.
             *
             * @param camera the camera name, blackfly_<serial>
             * @param capture_ns host-clock capture time of the image
             * @param detections the detections
             */
            void set_camera_detections(const std::string& camera, uint64_t capture_ns, std::shared_ptr<const std::vector<ConeDetection>> detections);
            // Nearest frame within 50 ms, waiting up to 100 ms for inference.
            CameraDetections camera_detections_at(uint64_t scan_ns);

            /**
             * Pose of base_link in the odom frame at the given host timestamp, interpolated
             * from the odometry history.
             *
             * @param timestamp_ns host time to look up
             * @param timeout how long to wait for odometry to reach the timestamp
             * @return the pose, or nullopt if the timestamp is outside the buffered history
             */
            std::optional<Eigen::Isometry2d> odom_pose(uint64_t timestamp_ns,
                                                       std::chrono::nanoseconds timeout = {});

            /* Latest body velocity and yaw rate from the OMS: (vx m/s, vy m/s, yaw rate rad/s) */
            Eigen::Vector3d odom_twist();

            /* SLAM's map <- odom correction; vehicle_state() applies it to the latest odometry so the map pose moves at odom rate */
            void set_pose_map_from_odom(const Eigen::Isometry2d& pose_map_from_odom);

            /* Lidar mounting pose in base_link, from the static_transforms config */
            const Eigen::Isometry3d& T_base_lidar() const { return _T_base_lidar; }

            /**
             * Sets the latest teleop command received from the Foxglove teleop panel.
             *
             * @param command the teleop command
             */
            void set_teleop_command(const TeleopCommand& command);

            /**
             * Returns the latest teleop command.
             *
             * @return the teleop command, and whether it is recent enough to act on
             */
            std::pair<TeleopCommand, bool> teleop_command();

        private:

            template <size_t index, typename inverter_dynamics_message>
            void _handle_set_inverter_dynamics(std::shared_ptr<google::protobuf::Message> msg);

            template <size_t index, typename inverter_temps_message>
            void _handle_set_inverter_temps(std::shared_ptr<google::protobuf::Message> msg);

            template<size_t arr_len> 
            bool _validate_timestamps(const std::array<std::chrono::microseconds, arr_len> &timestamp_arr);

            void _receive_low_level_state(std::shared_ptr<google::protobuf::Message> message);

            void _receive_inverter_states(std::shared_ptr<google::protobuf::Message> message);

            void _update_estimators();

            VehicleState _vehicle_state = { };
            RawInputData _raw_input_data = { };
            std::mutex _state_mutex;
            std::array<std::chrono::microseconds, 4> _timestamp_array;

            DriverlessState _dv_state = { };
            std::mutex _dv_state_mutex;
            std::condition_variable _dv_state_cv;
            std::map<std::string, std::map<uint64_t, std::shared_ptr<const std::vector<ConeDetection>>>> _camera_history;

            TeleopCommand _teleop_command = { };
            std::mutex _teleop_mutex;
            
            estimation::Odometry _odometry;
            std::optional<Eigen::Isometry2d> _pose_map_from_odom;
            Eigen::Isometry3d _T_base_lidar = Eigen::Isometry3d::Identity();

            /* Private constructor called by the init method */
            StateTracker();
            
            /* Singleton move semantics */
            StateTracker(const StateTracker&) = delete; 
            StateTracker& operator=(const StateTracker&) = delete;

            /* Singleton instance */
            inline static std::atomic<StateTracker*> _s_instance; 

            /* Estimators */
            estimation::FzEstimator _fz_estimator;

            estimation::SteeringEstimator _steering_estimator;

            std::array<ButterworthLowPass2, 3> _low_pass_filters;
            std::array<MedianFilter<10>, 3> _median_filters;
    };
}
