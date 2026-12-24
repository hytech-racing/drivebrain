#include "drivebrain_app.hpp"
#include "ETHRecvComms.hpp"
#include "FoxgloveServer.hpp"
#include "MCAPLogger.hpp"
#include "OusterComms.hpp"
#include "hytech_msgs.pb.h"
#include "dv_msgs.pb.h"
#include "Telemetry.hpp"
#include "ControllerManager.hpp"
#include "DrivebrainControllerInterface.hpp"
#include "PathPlanner.hpp"
#include <StateTracker.hpp>
#include <atomic>
#include <chrono>
#include <mcap/writer.hpp>
#include <memory>
#include <fmt/chrono.h>
#include <spdlog/spdlog.h>
#include <filesystem>
#include <stdexcept>

std::atomic<bool> running{true};

void sig_handler(int signal) {
    if(signal == SIGINT || signal == SIGTERM) {
      running = false;
    }
}

DrivebrainApp::DrivebrainApp(const std::string& json_param_path, const std::string& dbc_path)
  : _json_params_path(json_param_path)
  , _dbc_path(dbc_path) {}

DrivebrainApp::~DrivebrainApp() {
  running = false;
  _tegrastats.reset();
  _autonomy.stop();

  /* Threads that call core::log outlive run(), so they must stop before the sinks go away. */
  _stop_producers();

  core::FoxgloveServer::destroy();
  core::MCAPLogger::destroy();
  spdlog::info("Logging singletons safely destroyed");
}

void DrivebrainApp::_stop_producers() {
#if HOOTL_ENABLED
  comms::SimComms::destroy();
#endif
  _camera_drivers.clear();
  _ouster_driver.reset();
#if !HOOTL_ENABLED
  _kraken_comms.reset();
#endif
  _telem_can.reset();
  _aux_can.reset();
  _oms_comms.reset();
  _vn_driver.reset();
  _acu_core_eth_driver.reset();
  _acu_eth_driver.reset();
  _vcr_eth_driver.reset();
  _vcf_eth_driver.reset();
}

void DrivebrainApp::run() {
  std::signal(SIGINT, sig_handler);
  std::signal(SIGTERM, sig_handler);

  core::MCAPLogger::create("recordings/", mcap::McapWriterOptions(""), _json_params_path);
  core::FoxgloveServer::create(_json_params_path);
  core::StateTracker::create();

  core::MCAPLogger::instance().open_new_mcap();
  core::MCAPLogger::instance().init_logging();

  spdlog::info("Constructed logging singletons");
  _tegrastats = std::make_unique<core::Tegrastats>();

  _acu_core_eth_driver = std::make_unique<comms::ETHRecvComms<hytech_msgs::ACUCoreData>>(_io_context, 7777);
  _acu_eth_driver = std::make_unique<comms::ETHRecvComms<hytech_msgs::ACUAllData>>(_io_context, 7766);
  _vcr_eth_driver = std::make_unique<comms::ETHRecvComms<hytech_msgs::VCRData_s>>(_io_context, 9999);
  _vcf_eth_driver = std::make_unique<comms::ETHRecvComms<hytech_msgs::VCFData_s>>(_io_context, 4444);

  spdlog::info("Initialized ethernet drivers");

#if !HOOTL_ENABLED
  if (core::FoxgloveServer::instance().get_param<bool>("oms/enabled").value_or(false)) {
    auto oms_host = core::FoxgloveServer::instance().get_param<std::string>("oms/host");
    auto oms_port = core::FoxgloveServer::instance().get_param<int>("oms/port");
    if (oms_host && oms_port) {
      _oms_comms = std::make_unique<comms::OMSComms>(_io_context, oms_host.value(), static_cast<uint16_t>(oms_port.value()));
    } else {
      spdlog::error("Couldn't load oms/host and oms/port");
    }
  }
#endif

#if HOOTL_ENABLED
  comms::SimComms::create();
  comms::SimComms::instance().start();
#endif

  // bool vn_init_not_successful;
  // _vn_driver = std::make_unique<comms::VNDriver>(_io_context, vn_init_not_successful);
  // if (vn_init_not_successful) {
  //   spdlog::error("Failed to initialize vectornav driver");
  // }

#if JETSON_ENABLED
  _ouster_driver = std::make_unique<comms::OusterComms>();
  spdlog::info("ouster driver init");
#endif

#if !HOOTL_ENABLED
  _kraken_comms = std::make_unique<comms::KrakenComms>();
  if (!_kraken_comms->init()) {
    spdlog::error("Failed to initialize KrakenComms");
    _kraken_comms.reset();
  }
#endif

  _telem_can = std::make_unique<comms::CANComms>(core::FoxgloveServer::instance().get_param<std::string>("telem_can_device").value(), _dbc_path);
  // _aux_can = std::make_unique<comms::CANComms>(core::FoxgloveServer::instance().get_param<std::string>("aux_can_device").value(), _dbc_path);
  spdlog::info("Initialized CAN drivers");

  #if JETSON_ENABLED
  _camera_init_thread = std::thread([this]() {
    try {
      // start every GigE camera aravis can find
      constexpr unsigned int expected_cameras = 2;
      unsigned int num_cameras = 0;
      for (int attempt = 0; attempt < 15; ++attempt) {
        arv_update_device_list();
        num_cameras = arv_get_n_devices();
        if (num_cameras >= expected_cameras) break;
        spdlog::info("Waiting for cameras...");
        std::this_thread::sleep_for(std::chrono::seconds(2));
      }
      spdlog::info("Found {} cameras", num_cameras);
      for (unsigned int i = 0; i < num_cameras; i++) {
        std::unique_lock lock{_camera_drivers_mutex};
        auto camera = std::make_unique<comms::BlackflyComms>();
        camera->start(arv_get_device_id(i), std::string("blackfly_") + arv_get_device_serial_nbr(i), "BayerRG8", 10.0);
        _camera_drivers.push_back(std::move(camera));
      }
    } catch (const std::exception& e) {
      spdlog::error("Failed to initialize cameras: {}", e.what());
    }
  });
#endif

  _mode1 = std::make_shared<control::LoadCellTorqueController>(); 
  if (!_mode1->init()) {
    spdlog::error("Failed to initialize mode 1");
  }

  // _mode2 = std::make_shared<control::TeleopController>();
  // if (!_mode2->init()) {
  //   spdlog::error("Failed to initialize mode 2");
  // }

  std::array<std::shared_ptr<control::Controller<core::ControllerOutput, core::VehicleState>>, constants::NUM_DRIVERED_CONTROLLERS> controllers{_mode1/*, _mode2*/};
  
  // Create controller manager instance
  ControllerManager<control::Controller<ControllerOutput, VehicleState>, constants::NUM_DRIVERED_CONTROLLERS>::create(controllers);
  if(!ControllerManager<control::Controller<ControllerOutput, VehicleState>, constants::NUM_DRIVERED_CONTROLLERS>::instance().init()) {
    throw std::runtime_error("Failed to initialize controller manager");
  }

  spdlog::info("Constructed controller manager");

  core::DrivebrainControllerInterface::create();

  spdlog::info("Constructed drivebrain controller interface");

  core::DriveMode drive_mode = static_cast<core::DriveMode>(core::DrivebrainControllerInterface::instance().get_drive_mode());

  if (drive_mode == core::DriveMode::AUTONOMOUS || drive_mode == core::DriveMode::TELEOP) {
    _autonomy.start();
  }

  running = true;

  _io_context_thread = std::thread([this]() {
    try {
      _io_context.run();
    } catch (const std::exception& e) {
      spdlog::error("io_context error: {}", e.what());
    }
   });

  _loop_thread = std::thread([this]() {
    try {
      _loop();
    } catch (const std::exception& e) {
      spdlog::error("_loop threw: {}", e.what());
    } catch (...) {
      spdlog::error("_loop threw unknown exception");
    }
    spdlog::error("_loop thread exiting, running={}", running.load());
  });

  spdlog::info("Spawned threads");
  
  // Join threads when loop thread finishes
  if(_loop_thread.joinable()) _loop_thread.join();
  _autonomy.stop();
  _io_context.stop();
  if(_io_context_thread.joinable()) _io_context_thread.join();
  if(_camera_init_thread.joinable()) _camera_init_thread.join();
  spdlog::info("Joined all threads");
}

core::ControllerOutput DrivebrainApp::_teleop_command(const core::TeleopCommand& command) {
  constexpr float TELEOP_TORQUE_NM = 2.0f;
  constexpr float TELEOP_STEERING_DEG = 15.0f;

  core::TorqueControlOut torque;
  float corner_torque = command.linear_x * TELEOP_TORQUE_NM;
  torque.desired_torques_nm = {corner_torque, corner_torque, corner_torque, corner_torque};

  core::ControllerOutput out;
  out.out = torque;
  out.desired_steering_deg = command.angular_z * TELEOP_STEERING_DEG;
  return out;
}

void DrivebrainApp::_actuate(const core::ControllerOutput& out) {
  static auto desired_rpm_msg = std::make_shared<hytech::drivebrain_speed_set_input>();
  static auto torque_limit_msg = std::make_shared<hytech::drivebrain_torque_lim_input>();
  static auto desired_torque_msg = std::make_shared<hytech::drivebrain_desired_torque_input>();
  static auto steering_msg = std::make_shared<hytech::drivebrain_steering_input>();

  if (const core::SpeedControlOut* speedControl = std::get_if<core::SpeedControlOut>(&out.out)) {
    desired_rpm_msg->set_drivebrain_set_rpm_fl(speedControl->desired_rpms.FL);
    desired_rpm_msg->set_drivebrain_set_rpm_fr(speedControl->desired_rpms.FR);
    desired_rpm_msg->set_drivebrain_set_rpm_rl(speedControl->desired_rpms.RL);
    desired_rpm_msg->set_drivebrain_set_rpm_rr(speedControl->desired_rpms.RR);

    torque_limit_msg->set_drivebrain_torque_fl(speedControl->torque_lim_nm.FL);
    torque_limit_msg->set_drivebrain_torque_fr(speedControl->torque_lim_nm.FR);
    torque_limit_msg->set_drivebrain_torque_rl(speedControl->torque_lim_nm.RL);
    torque_limit_msg->set_drivebrain_torque_rr(speedControl->torque_lim_nm.RR);

    _telem_can->send_message(desired_rpm_msg);
    _telem_can->send_message(torque_limit_msg);
//   #if !JETSON_ENABLED
//     _aux_can->send_message(desired_rpm_msg);
//     _aux_can->send_message(torque_limit_msg);
// #endif

    core::log(desired_rpm_msg);
    core::log(torque_limit_msg);

  } else if (const core::TorqueControlOut* torqueControl = std::get_if<core::TorqueControlOut>(&out.out)) {
    desired_torque_msg->set_drivebrain_torque_fl(torqueControl->desired_torques_nm.FL);
    desired_torque_msg->set_drivebrain_torque_fr(torqueControl->desired_torques_nm.FR);
    desired_torque_msg->set_drivebrain_torque_rl(torqueControl->desired_torques_nm.RL);
    desired_torque_msg->set_drivebrain_torque_rr(torqueControl->desired_torques_nm.RR);
    
#if !JETSON_ENABLED
_telem_can->send_message(desired_torque_msg);
// _aux_can->send_message(desired_torque_msg);
#endif

    core::log(desired_torque_msg);
  }

  if (out.desired_steering_deg) {
    // Send the steering message over CAN for logging
    steering_msg->set_drivebrain_steering(*out.desired_steering_deg);
    _telem_can->send_message(steering_msg);
    core::log(steering_msg);

    // Actuate the steering angle
#if !HOOTL_ENABLED
    if (_kraken_comms) {
      _kraken_comms->set_angle(*out.desired_steering_deg * (1.0/0.2428));
    }
#endif
  }
}

void DrivebrainApp::_loop() {
  auto metrics = std::make_shared<hytech_msgs::Metrics>();
  uint32_t overruns = 0;
  auto loop_time = 0.004;
  std::chrono::microseconds loop_time_ms((int) (loop_time * 1000000.0f));
  auto next_tick = std::chrono::steady_clock::now();

  while(running) {

    const auto start = std::chrono::steady_clock::now();
    metrics->set_control_wakeup_delay_ms(std::chrono::duration<float, std::milli>(start - next_tick).count());
    next_tick += loop_time_ms;

    auto state_and_validity = core::StateTracker::instance().vehicle_state();
    core::ControllerOutput out_struct;
    bool command_is_valid;

    core::DriveMode drive_mode = static_cast<core::DriveMode>(core::DrivebrainControllerInterface::instance().get_drive_mode());

    if (drive_mode == core::DriveMode::AUTONOMOUS) {
      _autonomy.start(); // Fine to do this cuz start() is idempotent and won't restart an already running stack
      out_struct = _autonomy.command(state_and_validity.first); 
      command_is_valid = _autonomy.is_valid();
    } else if (drive_mode == core::DriveMode::TELEOP) {
      auto teleop_and_validity = core::StateTracker::instance().teleop_command();
      out_struct = _teleop_command(teleop_and_validity.first);
      command_is_valid = teleop_and_validity.second;
    } else {
      auto& controller_manager = ControllerManager<control::Controller<ControllerOutput, VehicleState>, constants::NUM_DRIVERED_CONTROLLERS>::instance();
      out_struct = controller_manager.step_active_controller(state_and_validity.first);
      command_is_valid = state_and_validity.second;
    }

    core::StateTracker::instance().set_previous_control_output(out_struct);

    bool enabled = core::DrivebrainControllerInterface::instance().is_enabled();

    if (command_is_valid && enabled) {
      _actuate(out_struct);
    } else {
      static auto desired_rpm_msg = std::make_shared<hytech::drivebrain_speed_set_input>();
      static auto torque_limit_msg = std::make_shared<hytech::drivebrain_torque_lim_input>();

      desired_rpm_msg->set_drivebrain_set_rpm_fl(0);
      desired_rpm_msg->set_drivebrain_set_rpm_fr(0);
      desired_rpm_msg->set_drivebrain_set_rpm_rl(0);
      desired_rpm_msg->set_drivebrain_set_rpm_rr(0);

      torque_limit_msg->set_drivebrain_torque_fl(0);
      torque_limit_msg->set_drivebrain_torque_fr(0);
      torque_limit_msg->set_drivebrain_torque_rl(0);
      torque_limit_msg->set_drivebrain_torque_rr(0);

      _telem_can->send_message(desired_rpm_msg);
      _telem_can->send_message(torque_limit_msg);
    }

    // Log MCAP Info
    std::tuple<std::string, bool> mcap_status = core::MCAPLogger::instance().status();
    std::string logile_name = std::get<0>(mcap_status);
    std::shared_ptr<hytech_msgs::McapInfo> mcap_info = std::make_shared<hytech_msgs::McapInfo>();
    mcap_info->set_current_mcap(logile_name);
    core::log(mcap_info);

    // Check for loop overruns
    auto now = std::chrono::steady_clock::now();
    if(now > next_tick) {
      ++overruns;
      spdlog::warn("Loop overrun by {}", now-next_tick);
      next_tick = now;
    }

    metrics->set_control_loop_ms(std::chrono::duration<float, std::milli>(now - start).count());
    metrics->set_control_overrun_count(overruns);
    core::log(metrics, "control/metrics");
    std::this_thread::sleep_until(next_tick);
  }

}
