#include "sml_arm_hardware/sml_arm_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <sstream>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#ifdef ERROR
#undef ERROR
#endif
#endif

namespace sml_arm_hardware
{

namespace
{

constexpr std::array<JointHardwareConfig, SML_ARM_DOF> kDefaultJointCfgs = {{
  {1600U, 100.0f, -3.14159f, 3.14159f, 0.4363f, 0.3098f, false},
  {1600U, 80.0f, -1.57080f, 1.57080f, 0.3491f, 0.2618f, false},
  {1600U, 100.0f, -2.35619f, 2.35619f, 0.4363f, 0.3098f, false},
  {1600U, 50.0f, -3.14159f, 3.14159f, 0.6981f, 0.5236f, false},
  {1600U, 50.0f, -2.09440f, 2.09440f, 0.6981f, 0.5236f, false},
  {1600U, 50.0f, -3.14159f, 3.14159f, 0.6981f, 0.5236f, false},
}};

bool ends_with(const std::string & str, const std::string & suffix)
{
  return str.size() >= suffix.size() &&
         str.compare(str.size() - suffix.size(), suffix.size(), suffix) == 0;
}

template <typename T>
T get_param_or(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  const T & fallback)
{
  auto it = params.find(key);
  if (it == params.end() || it->second.empty()) {
    return fallback;
  }
  if constexpr (std::is_same_v<T, std::string>) {
    return it->second;
  } else if constexpr (std::is_same_v<T, bool>) {
    return it->second == "true" || it->second == "1" || it->second == "True";
  } else if constexpr (std::is_same_v<T, int>) {
    return std::stoi(it->second);
  } else if constexpr (std::is_same_v<T, uint32_t>) {
    return static_cast<uint32_t>(std::stoul(it->second));
  } else {
    return static_cast<T>(std::stod(it->second));
  }
}

void finalize_frame_crc(uint8_t * frame, size_t total_size)
{
  const uint16_t crc = sml_crc16_ccitt(frame, total_size - sizeof(uint16_t));
  frame[total_size - 2U] = static_cast<uint8_t>(crc & 0xFFU);
  frame[total_size - 1U] = static_cast<uint8_t>((crc >> 8) & 0xFFU);
}

}  // namespace

SmlArmHardware::~SmlArmHardware()
{
  stop_io_threads();
#ifdef _WIN32
  if (win_timer_active_) {
    ::timeEndPeriod(1);
    win_timer_active_ = false;
  }
#endif
}

hardware_interface::CallbackReturn SmlArmHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
      hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  const auto & hp = info_.hardware_parameters;
  serial_port_ = get_param_or<std::string>(hp, "serial_port", "/dev/ttyUSB0");
  baud_rate_ = get_param_or<int>(hp, "baud_rate", 921600);
  comm_timeout_ms_ = std::max(50, get_param_or<int>(hp, "comm_timeout_ms", 250));
  auto_zero_ = get_param_or<bool>(hp, "auto_zero", false);
  push_calibration_ = get_param_or<bool>(hp, "push_calibration", true);

  joint_cfgs_ = kDefaultJointCfgs;
  for (size_t i = 0; i < SML_ARM_DOF; ++i) {
    const std::string idx = std::to_string(i + 1U);
    joint_cfgs_[i].steps_per_rev =
      get_param_or<uint32_t>(hp, "steps_per_rev_" + idx, joint_cfgs_[i].steps_per_rev);
    joint_cfgs_[i].gear_ratio =
      get_param_or<float>(hp, "gear_ratio_" + idx, joint_cfgs_[i].gear_ratio);
    joint_cfgs_[i].max_vel_rad_s =
      get_param_or<float>(hp, "max_vel_" + idx, joint_cfgs_[i].max_vel_rad_s);
    joint_cfgs_[i].max_accel_rad_s2 =
      get_param_or<float>(hp, "max_accel_" + idx, joint_cfgs_[i].max_accel_rad_s2);
    joint_cfgs_[i].min_angle_rad =
      get_param_or<float>(hp, "min_angle_" + idx, joint_cfgs_[i].min_angle_rad);
    joint_cfgs_[i].max_angle_rad =
      get_param_or<float>(hp, "max_angle_" + idx, joint_cfgs_[i].max_angle_rad);
    joint_cfgs_[i].invert = get_param_or<bool>(hp, "invert_" + idx, joint_cfgs_[i].invert);
  }

  arm_joint_names_.fill("");
  grip_joint_names_.fill("");

  for (const auto & j : info_.joints) {
    bool matched = false;
    for (size_t i = 0; i < SML_ARM_DOF; ++i) {
      if (ends_with(j.name, "dof_joint" + std::to_string(i + 1U))) {
        arm_joint_names_[i] = j.name;
        matched = true;
        break;
      }
    }
    if (!matched) {
      if (ends_with(j.name, "gripper_left_finger_joint")) {
        grip_joint_names_[0] = j.name;
      } else if (ends_with(j.name, "gripper_right_finger_joint")) {
        grip_joint_names_[1] = j.name;
      }
    }
  }

  for (size_t i = 0; i < SML_ARM_DOF; ++i) {
    if (arm_joint_names_[i].empty()) {
      RCLCPP_ERROR(get_logger(), "Missing URDF joint matching dof_joint%zu", i + 1U);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  RCLCPP_INFO(
    get_logger(),
    "Configured SmlArmHardware: port=%s baud=%d timeout=%dms auto_zero=%s push_cal=%s",
    serial_port_.c_str(), baud_rate_, comm_timeout_ms_,
    auto_zero_ ? "true" : "false", push_calibration_ ? "true" : "false");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SmlArmHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  try {
    for (size_t i = 0; i < SML_ARM_DOF; ++i) {
      arm_pos_state_h_[i] =
        get_state_interface_handle(arm_joint_names_[i] + "/" + hardware_interface::HW_IF_POSITION);
      arm_vel_state_h_[i] =
        get_state_interface_handle(arm_joint_names_[i] + "/" + hardware_interface::HW_IF_VELOCITY);
      arm_pos_cmd_h_[i] =
        get_command_interface_handle(arm_joint_names_[i] + "/" + hardware_interface::HW_IF_POSITION);
      try {
        arm_vel_cmd_h_[i] =
          get_command_interface_handle(arm_joint_names_[i] + "/" + hardware_interface::HW_IF_VELOCITY);
      } catch (const std::exception &) {
        arm_vel_cmd_h_[i].reset();
        RCLCPP_WARN(
          get_logger(),
          "Velocity command interface not found for %s; falling back to finite-difference velocity.",
          arm_joint_names_[i].c_str());
      }
    }
    for (size_t i = 0; i < SML_GRIPPER_JOINTS; ++i) {
      if (!grip_joint_names_[i].empty()) {
        grip_pos_state_h_[i] = get_state_interface_handle(
          grip_joint_names_[i] + "/" + hardware_interface::HW_IF_POSITION);
        grip_vel_state_h_[i] = get_state_interface_handle(
          grip_joint_names_[i] + "/" + hardware_interface::HW_IF_VELOCITY);
        grip_pos_cmd_h_[i] = get_command_interface_handle(
          grip_joint_names_[i] + "/" + hardware_interface::HW_IF_POSITION);
      }
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Failed caching hardware interface handles: %s", ex.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  std::string err;
  if (!serial_.open(serial_port_, baud_rate_, err)) {
    RCLCPP_ERROR(get_logger(), "%s", err.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

#ifdef _WIN32
  if (!win_timer_active_) {
    if (::timeBeginPeriod(1) == TIMERR_NOERROR) {
      win_timer_active_ = true;
    }
  }
#endif

  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    has_rx_state_ = false;
    latest_state_ = {};
    tx_stamps_.fill({});
    tx_stamp_idx_ = 0U;
    last_rtt_ms_ = 0.0;
    max_rtt_ms_ = 0.0;
    tx_rate_hz_ = 0.0;
    rx_rate_hz_ = 0.0;
  }
  {
    std::lock_guard<std::mutex> lk(cmd_mtx_);
    pending_cmd_ = {};
    pending_cmd_.magic[0] = SML_PROTOCOL_MAGIC_0;
    pending_cmd_.magic[1] = SML_PROTOCOL_MAGIC_1;
    pending_cmd_.version = SML_PROTOCOL_VERSION;
    pending_cmd_.msg_type = SML_MSG_CMD_JOINTS;
    pending_cmd_.enable_mask = 0x00U;
    pending_cmd_.gripper_pos_m[0] = 0.038f;
    pending_cmd_.gripper_pos_m[1] = 0.038f;
  }

  start_io_threads();

  // Wait up to 1.5s for initial MCU state packet.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
  bool connected = false;
  while (std::chrono::steady_clock::now() < deadline) {
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      if (has_rx_state_) {
        connected = true;
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }

  if (!connected) {
    RCLCPP_ERROR(
      get_logger(),
      "No SML binary telemetry from ESP32-S3 on %s @ %d baud.",
      serial_port_.c_str(), baud_rate_);
    stop_io_threads();
#ifdef _WIN32
    if (win_timer_active_) {
      ::timeEndPeriod(1);
      win_timer_active_ = false;
    }
#endif
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (push_calibration_) {
    std::string cal_msg;
    if (!push_joint_calibration(cal_msg)) {
      RCLCPP_WARN(get_logger(), "Calibration push warning: %s", cal_msg.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Synced calibration limits/velocities to ESP32-S3.");
    }
  }

  // Register non-RT ROS 2 safety/homing services & diagnostics on framework node.
  if (auto node = get_node(); node != nullptr && !srv_set_zero_) {
    srv_set_zero_ = node->create_service<std_srvs::srv::Trigger>(
      "/sml_arm_hardware/set_zero",
      std::bind(&SmlArmHardware::handle_set_zero_srv, this, std::placeholders::_1, std::placeholders::_2));
    srv_estop_ = node->create_service<std_srvs::srv::Trigger>(
      "/sml_arm_hardware/estop",
      std::bind(&SmlArmHardware::handle_estop_srv, this, std::placeholders::_1, std::placeholders::_2));
    srv_clear_estop_ = node->create_service<std_srvs::srv::Trigger>(
      "/sml_arm_hardware/clear_estop",
      std::bind(&SmlArmHardware::handle_clear_estop_srv, this, std::placeholders::_1, std::placeholders::_2));
    pub_status_ = node->create_publisher<std_msgs::msg::String>("/sml_arm_hardware/status", 10);
    status_timer_ = node->create_wall_timer(
      std::chrono::milliseconds(500), std::bind(&SmlArmHardware::publish_status, this));
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SmlArmHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  SmlArmStateFrame st {};
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (!has_rx_state_) {
      RCLCPP_ERROR(get_logger(), "Cannot activate without active ESP32-S3 telemetry.");
      return hardware_interface::CallbackReturn::ERROR;
    }
    st = latest_state_;
  }

  if ((st.status_flags & SML_STATUS_ESTOP) != 0U) {
    std::string msg;
    if (!send_control_request(SML_MSG_ESTOP, 0x7FU, 0U, msg)) {
      RCLCPP_ERROR(get_logger(), "Failed clearing E-Stop on activation: %s", msg.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  if ((st.status_flags & SML_STATUS_HOMED) == 0U) {
    if (auto_zero_) {
      std::string msg;
      if (!send_control_request(SML_MSG_HOME, 0x3FU, 0U, msg)) {
        RCLCPP_ERROR(get_logger(), "auto_zero failed: %s", msg.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      RCLCPP_INFO(get_logger(), "auto_zero:=true zeroed all 6 arm joints at current pose.");
      std::lock_guard<std::mutex> lk(state_mtx_);
      for (size_t i = 0; i < SML_ARM_DOF; ++i) {
        latest_state_.joint_pos_rad[i] = 0.0f;
        latest_state_.joint_vel_rad_s[i] = 0.0f;
      }
      st = latest_state_;
    } else {
      RCLCPP_ERROR(
        get_logger(),
        "ESP32-S3 reports unhomed joint coordinates (!SML_STATUS_HOMED). "
        "Home the arm first, call /sml_arm_hardware/set_zero, or launch with auto_zero:=true.");
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // Bumpless initialization of command & state interfaces to current ESP32 position.
  {
    std::lock_guard<std::mutex> lk(cmd_mtx_);
    for (size_t i = 0; i < SML_ARM_DOF; ++i) {
      const double pos = static_cast<double>(st.joint_pos_rad[i]);
      (void)set_state(arm_pos_state_h_[i], pos, true);
      (void)set_state(arm_vel_state_h_[i], 0.0, true);
      (void)set_command(arm_pos_cmd_h_[i], pos, true);
      if (arm_vel_cmd_h_[i]) {
        (void)set_command(arm_vel_cmd_h_[i], 0.0, true);
      }
      prev_cmd_rad_[i] = pos;
      ff_vel_rad_s_[i] = 0.0;
      pending_cmd_.joint_pos_rad[i] = static_cast<float>(pos);
      pending_cmd_.joint_vel_rad_s[i] = 0.0f;
    }
    for (size_t i = 0; i < SML_GRIPPER_JOINTS; ++i) {
      const double gpos = static_cast<double>(st.gripper_pos_m[i]);
      if (grip_pos_state_h_[i]) {
        (void)set_state(grip_pos_state_h_[i], gpos, true);
        (void)set_state(grip_vel_state_h_[i], 0.0, true);
        (void)set_command(grip_pos_cmd_h_[i], gpos, true);
      }
      prev_grip_m_[i] = gpos;
      pending_cmd_.gripper_pos_m[i] = static_cast<float>(gpos);
    }
    pending_cmd_.enable_mask = 0x7FU;
    cmd_dirty_ = true;
  }

  hw_active_.store(true, std::memory_order_release);
  cmd_cv_.notify_one();
  RCLCPP_INFO(get_logger(), "SmlArmHardware ACTIVE (100 Hz RT sync running).");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SmlArmHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  hw_active_.store(false, std::memory_order_release);
  {
    std::lock_guard<std::mutex> lk(cmd_mtx_);
    pending_cmd_.enable_mask = 0x00U;
    for (size_t i = 0; i < SML_ARM_DOF; ++i) {
      pending_cmd_.joint_vel_rad_s[i] = 0.0f;
    }
    cmd_dirty_ = true;
  }
  cmd_cv_.notify_one();
  RCLCPP_INFO(get_logger(), "SmlArmHardware INACTIVE (motors cleanly idled, zero retained).");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SmlArmHardware::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  hw_active_.store(false, std::memory_order_release);
  status_timer_.reset();
  stop_io_threads();
#ifdef _WIN32
  if (win_timer_active_) {
    ::timeEndPeriod(1);
    win_timer_active_ = false;
  }
#endif
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type SmlArmHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  SmlArmStateFrame st {};
  bool have_state = false;
  std::chrono::steady_clock::time_point last_rx {};

  {
    std::unique_lock<std::mutex> lock(state_mtx_, std::try_to_lock);
    if (lock.owns_lock() && has_rx_state_) {
      st = latest_state_;
      last_rx = last_rx_tp_;
      have_state = true;
    }
  }

  if (!have_state) {
    return hardware_interface::return_type::OK;
  }

  const auto age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - last_rx).count();
  if (hw_active_.load(std::memory_order_relaxed) && age_ms > comm_timeout_ms_) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "ESP32-S3 communication timeout (%ld ms > %d ms limit).",
      static_cast<long>(age_ms), comm_timeout_ms_);
  }

  for (size_t i = 0; i < SML_ARM_DOF; ++i) {
    (void)set_state(arm_pos_state_h_[i], static_cast<double>(st.joint_pos_rad[i]), false);
    (void)set_state(arm_vel_state_h_[i], static_cast<double>(st.joint_vel_rad_s[i]), false);
  }
  for (size_t i = 0; i < SML_GRIPPER_JOINTS; ++i) {
    if (grip_pos_state_h_[i]) {
      (void)set_state(grip_pos_state_h_[i], static_cast<double>(st.gripper_pos_m[i]), false);
      (void)set_state(grip_vel_state_h_[i], 0.0, false);
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SmlArmHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!hw_active_.load(std::memory_order_relaxed)) {
    return hardware_interface::return_type::OK;
  }

  const double raw_dt_ms = period.seconds() * 1000.0;
  if (std::isfinite(raw_dt_ms) && raw_dt_ms > 0.1 && raw_dt_ms < 500.0) {
    const double prev_dt = write_dt_ms_.load(std::memory_order_relaxed);
    write_dt_ms_.store(0.85 * prev_dt + 0.15 * raw_dt_ms, std::memory_order_relaxed);
  }
  const double dt = std::clamp(period.seconds(), 0.002, 0.10);
  std::array<float, SML_ARM_DOF> cmd_pos{};
  std::array<float, SML_ARM_DOF> cmd_vel{};
  std::array<float, SML_GRIPPER_JOINTS> grip_pos{};

  for (size_t i = 0; i < SML_ARM_DOF; ++i) {
    double target = prev_cmd_rad_[i];
    (void)get_command(arm_pos_cmd_h_[i], target, false);
    if (!std::isfinite(target)) {
      target = prev_cmd_rad_[i];
    }

    const double vmax = static_cast<double>(joint_cfgs_[i].max_vel_rad_s);
    double vel_cmd = 0.0;
    if (arm_vel_cmd_h_[i] && get_command(arm_vel_cmd_h_[i], vel_cmd, false) && std::isfinite(vel_cmd)) {
      ff_vel_rad_s_[i] = std::clamp(vel_cmd, -vmax, vmax);
    } else {
      const double raw_vel = (target - prev_cmd_rad_[i]) / dt;
      if (std::abs(raw_vel) < 1e-4) {
        ff_vel_rad_s_[i] = 0.0;
      } else {
        const double clamped_vel = std::clamp(raw_vel, -vmax, vmax);
        ff_vel_rad_s_[i] = 0.45 * clamped_vel + 0.55 * ff_vel_rad_s_[i];
      }
    }
    prev_cmd_rad_[i] = target;

    cmd_pos[i] = static_cast<float>(target);
    cmd_vel[i] = static_cast<float>(ff_vel_rad_s_[i]);
  }

  for (size_t i = 0; i < SML_GRIPPER_JOINTS; ++i) {
    double gtarget = prev_grip_m_[i];
    if (grip_pos_cmd_h_[i]) {
      (void)get_command(grip_pos_cmd_h_[i], gtarget, false);
      if (!std::isfinite(gtarget)) {
        gtarget = prev_grip_m_[i];
      }
      prev_grip_m_[i] = gtarget;
    }
    grip_pos[i] = static_cast<float>(gtarget);
  }

  {
    std::unique_lock<std::mutex> lock(cmd_mtx_, std::try_to_lock);
    if (lock.owns_lock()) {
      pending_cmd_.enable_mask = 0x7FU;
      for (size_t i = 0; i < SML_ARM_DOF; ++i) {
        pending_cmd_.joint_pos_rad[i] = cmd_pos[i];
        pending_cmd_.joint_vel_rad_s[i] = cmd_vel[i];
      }
      for (size_t i = 0; i < SML_GRIPPER_JOINTS; ++i) {
        pending_cmd_.gripper_pos_m[i] = grip_pos[i];
      }
      cmd_dirty_ = true;
    }
  }
  cmd_cv_.notify_one();
  return hardware_interface::return_type::OK;
}

void SmlArmHardware::start_io_threads()
{
  if (io_running_.load()) {
    return;
  }
  io_running_.store(true);
  rx_thread_ = std::thread(&SmlArmHardware::rx_loop, this);
  tx_thread_ = std::thread(&SmlArmHardware::tx_loop, this);
}

void SmlArmHardware::stop_io_threads()
{
  io_running_.store(false);
  cmd_cv_.notify_all();
  req_cv_.notify_all();
  serial_.close();
  if (tx_thread_.joinable()) {
    tx_thread_.join();
  }
  if (rx_thread_.joinable()) {
    rx_thread_.join();
  }
}

void SmlArmHardware::tx_loop()
{
  auto prev_tx_tp = std::chrono::steady_clock::now();
  bool has_tx = false;

  while (io_running_.load(std::memory_order_acquire)) {
    SmlArmCommandFrame cmd_to_send{};
    {
      std::unique_lock<std::mutex> lock(cmd_mtx_);
      cmd_cv_.wait_for(lock, std::chrono::milliseconds(20), [&]() {
        return cmd_dirty_ || !io_running_.load(std::memory_order_relaxed);
      });
      if (!io_running_.load(std::memory_order_acquire)) {
        break;
      }
      cmd_dirty_ = false;
      cmd_to_send = pending_cmd_;
    }

    // 1. Transmit any pending non-RT control/config request without blocking for ACK.
    {
      std::vector<uint8_t> req_bytes;
      {
        std::lock_guard<std::mutex> rlk(req_mtx_);
        if (pending_req_.active && !pending_req_.sent && !pending_req_.done) {
          req_bytes = pending_req_.raw;
          pending_req_.sent = true;
        }
      }
      if (!req_bytes.empty()) {
        std::string err;
        if (!serial_.write_all(req_bytes.data(), req_bytes.size(), err)) {
          std::lock_guard<std::mutex> rlk(req_mtx_);
          if (pending_req_.active && !pending_req_.done) {
            pending_req_.done = true;
            pending_req_.success = false;
            pending_req_.error_code = 255U;
            pending_req_.detail = err.empty() ? "Serial write failed" : err;
            req_cv_.notify_all();
          }
        }
      }
    }

    // 2. Transmit RT SmlArmCommandFrame immediately (full-duplex; rx_loop handles replies).
    const uint16_t seq = next_seq_.fetch_add(1U, std::memory_order_relaxed);
    cmd_to_send.seq = seq;
    finalize_frame_crc(reinterpret_cast<uint8_t *>(&cmd_to_send), sizeof(cmd_to_send));

    const auto tx_tp = std::chrono::steady_clock::now();
    {
      std::lock_guard<std::mutex> slk(state_mtx_);
      tx_stamps_[tx_stamp_idx_] = {seq, tx_tp, true};
      tx_stamp_idx_ = (tx_stamp_idx_ + 1U) % tx_stamps_.size();
      if (has_tx) {
        const double dt_tx = std::chrono::duration<double>(tx_tp - prev_tx_tp).count();
        if (dt_tx > 1e-4) {
          tx_rate_hz_ = 0.85 * tx_rate_hz_ + 0.15 * (1.0 / dt_tx);
        }
      }
      prev_tx_tp = tx_tp;
      has_tx = true;
    }

    std::string err;
    if (!serial_.write_all(reinterpret_cast<const uint8_t *>(&cmd_to_send), sizeof(cmd_to_send), err)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Serial TX error: %s", err.c_str());
    }
  }
}

void SmlArmHardware::rx_loop()
{
  auto prev_rx_tp = std::chrono::steady_clock::now();
  bool has_prev_rx = false;
  uint8_t rx_buf[256];

  while (io_running_.load(std::memory_order_acquire)) {
    uint8_t mtype = 0U;
    size_t flen = 0U;
    std::string err;
    const int rc = serial_.read_frame(
      rx_buf, sizeof(rx_buf), mtype, flen, 20, crc_errors_, err);
    if (rc < 0) {
      if (io_running_.load(std::memory_order_acquire)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Serial RX error: %s", err.c_str());
      }
      continue;
    }
    if (rc == 0) {
      continue;
    }

    if (mtype == SML_MSG_ACK && flen == sizeof(SmlArmAckFrame)) {
      SmlArmAckFrame ack{};
      std::memcpy(&ack, rx_buf, sizeof(ack));
      std::lock_guard<std::mutex> rlk(req_mtx_);
      if (pending_req_.active && !pending_req_.done &&
          ack.seq == pending_req_.seq && ack.acked_msg_type == pending_req_.msg_type) {
        pending_req_.done = true;
        pending_req_.error_code = ack.error_code;
        pending_req_.success = (ack.error_code == 0U);
        pending_req_.detail = pending_req_.success ? "OK" : "MCU rejected request";
        req_cv_.notify_all();
      }
    } else if (mtype == SML_MSG_STATE_JOINTS && flen == sizeof(SmlArmStateFrame)) {
      SmlArmStateFrame st{};
      std::memcpy(&st, rx_buf, sizeof(st));
      const auto rx_tp = std::chrono::steady_clock::now();

      std::lock_guard<std::mutex> slk(state_mtx_);
      for (const auto & ts : tx_stamps_) {
        if (ts.valid && ts.seq == st.seq) {
          const double rtt_ms = std::chrono::duration<double, std::milli>(rx_tp - ts.tp).count();
          last_rtt_ms_ = (last_rtt_ms_ <= 0.0) ? rtt_ms : (0.8 * last_rtt_ms_ + 0.2 * rtt_ms);
          if (rtt_ms > max_rtt_ms_) {
            max_rtt_ms_ = rtt_ms;
          }
          break;
        }
      }
      if (has_prev_rx) {
        const double dt_rx = std::chrono::duration<double>(rx_tp - prev_rx_tp).count();
        if (dt_rx > 1e-4) {
          rx_rate_hz_ = 0.85 * rx_rate_hz_ + 0.15 * (1.0 / dt_rx);
        }
      }
      prev_rx_tp = rx_tp;
      has_prev_rx = true;

      latest_state_ = st;
      has_rx_state_ = true;
      last_rx_tp_ = rx_tp;
    }
  }
}

bool SmlArmHardware::send_control_request(
  uint8_t msg_type, uint8_t axis_mask, uint8_t action, std::string & msg)
{
  SmlArmControlReqFrame req{};
  req.magic[0] = SML_PROTOCOL_MAGIC_0;
  req.magic[1] = SML_PROTOCOL_MAGIC_1;
  req.version = SML_PROTOCOL_VERSION;
  req.msg_type = msg_type;
  req.seq = next_seq_.fetch_add(1U, std::memory_order_relaxed);
  req.axis_mask = axis_mask;
  req.action = action;
  finalize_frame_crc(reinterpret_cast<uint8_t *>(&req), sizeof(req));

  std::unique_lock<std::mutex> rlk(req_mtx_);
  pending_req_.active = true;
  pending_req_.sent = false;
  pending_req_.done = false;
  pending_req_.success = false;
  pending_req_.msg_type = msg_type;
  pending_req_.seq = req.seq;
  pending_req_.raw.resize(sizeof(req));
  std::memcpy(pending_req_.raw.data(), &req, sizeof(req));
  rlk.unlock();

  cmd_cv_.notify_one();

  rlk.lock();
  const bool finished = req_cv_.wait_for(rlk, std::chrono::milliseconds(600), [&]() {
    return pending_req_.done;
  });
  const bool ok = finished && pending_req_.success;
  msg = finished ? pending_req_.detail : "Timed out waiting for MCU ACK";
  if (finished && !ok && pending_req_.error_code != 0U) {
    msg = "MCU error_code=" + std::to_string(pending_req_.error_code);
  }
  pending_req_.active = false;
  return ok;
}

bool SmlArmHardware::push_joint_calibration(std::string & msg)
{
  SmlArmConfigFrame cfg{};
  cfg.magic[0] = SML_PROTOCOL_MAGIC_0;
  cfg.magic[1] = SML_PROTOCOL_MAGIC_1;
  cfg.version = SML_PROTOCOL_VERSION;
  cfg.msg_type = SML_MSG_CONFIG_JOINTS;
  cfg.seq = next_seq_.fetch_add(1U, std::memory_order_relaxed);
  cfg.invert_mask = 0U;
  for (size_t i = 0; i < SML_ARM_DOF; ++i) {
    if (joint_cfgs_[i].invert) {
      cfg.invert_mask |= static_cast<uint8_t>(1U << i);
    }
    cfg.steps_per_rev[i] = joint_cfgs_[i].steps_per_rev;
    cfg.gear_ratio[i] = joint_cfgs_[i].gear_ratio;
    cfg.min_angle_rad[i] = joint_cfgs_[i].min_angle_rad;
    cfg.max_angle_rad[i] = joint_cfgs_[i].max_angle_rad;
    cfg.max_vel_rad_s[i] = joint_cfgs_[i].max_vel_rad_s;
    cfg.max_accel_rad_s2[i] = joint_cfgs_[i].max_accel_rad_s2;
  }
  finalize_frame_crc(reinterpret_cast<uint8_t *>(&cfg), sizeof(cfg));

  std::unique_lock<std::mutex> rlk(req_mtx_);
  pending_req_.active = true;
  pending_req_.sent = false;
  pending_req_.done = false;
  pending_req_.success = false;
  pending_req_.msg_type = SML_MSG_CONFIG_JOINTS;
  pending_req_.seq = cfg.seq;
  pending_req_.raw.resize(sizeof(cfg));
  std::memcpy(pending_req_.raw.data(), &cfg, sizeof(cfg));
  rlk.unlock();

  cmd_cv_.notify_one();

  rlk.lock();
  const bool finished = req_cv_.wait_for(rlk, std::chrono::milliseconds(600), [&]() {
    return pending_req_.done;
  });
  const bool ok = finished && pending_req_.success;
  msg = finished ? pending_req_.detail : "Timed out waiting for config ACK";
  if (finished && !ok && pending_req_.error_code != 0U) {
    msg = "MCU error_code=" + std::to_string(pending_req_.error_code);
  }
  pending_req_.active = false;
  return ok;
}

void SmlArmHardware::publish_status()
{
  if (!pub_status_) {
    return;
  }
  SmlArmStateFrame st{};
  bool has_rx = false;
  double rtt_ms = 0.0;
  double rtt_max_ms = 0.0;
  double tx_hz = 0.0;
  double rx_hz = 0.0;
  {
    std::lock_guard<std::mutex> slk(state_mtx_);
    st = latest_state_;
    has_rx = has_rx_state_;
    rtt_ms = last_rtt_ms_;
    rtt_max_ms = max_rtt_ms_;
    max_rtt_ms_ = 0.0;
    tx_hz = tx_rate_hz_;
    rx_hz = rx_rate_hz_;
  }
  const double write_dt_ms = write_dt_ms_.load(std::memory_order_relaxed);
  std::ostringstream oss;
  oss << "connected=" << (has_rx ? 1 : 0)
      << " active=" << (hw_active_.load() ? 1 : 0)
      << " homed=" << ((st.status_flags & SML_STATUS_HOMED) ? 1 : 0)
      << " streaming=" << ((st.status_flags & SML_STATUS_STREAMING) ? 1 : 0)
      << " estop=" << ((st.status_flags & SML_STATUS_ESTOP) ? 1 : 0)
      << " watchdog=" << ((st.status_flags & SML_STATUS_WATCHDOG_TRIPPED) ? 1 : 0)
      << " limit_hit=" << ((st.status_flags & SML_STATUS_LIMIT_HIT) ? 1 : 0)
      << " tx_hz=" << tx_hz
      << " rx_hz=" << rx_hz
      << " rtt_ms=" << rtt_ms
      << " rtt_max_ms=" << rtt_max_ms
      << " write_dt_ms=" << write_dt_ms
      << " crc_err=" << crc_errors_;

  std_msgs::msg::String msg;
  msg.data = oss.str();
  pub_status_->publish(msg);
}

void SmlArmHardware::handle_set_zero_srv(
  const std_srvs::srv::Trigger::Request::SharedPtr /*req*/,
  std_srvs::srv::Trigger::Response::SharedPtr res)
{
  std::string msg;
  const bool ok = send_control_request(SML_MSG_HOME, 0x3FU, 0U, msg);
  if (ok) {
    {
      std::lock_guard<std::mutex> slk(state_mtx_);
      for (size_t i = 0; i < SML_ARM_DOF; ++i) {
        latest_state_.joint_pos_rad[i] = 0.0f;
        latest_state_.joint_vel_rad_s[i] = 0.0f;
      }
    }
    {
      std::lock_guard<std::mutex> clk(cmd_mtx_);
      for (size_t i = 0; i < SML_ARM_DOF; ++i) {
        prev_cmd_rad_[i] = 0.0;
        ff_vel_rad_s_[i] = 0.0;
        pending_cmd_.joint_pos_rad[i] = 0.0f;
        pending_cmd_.joint_vel_rad_s[i] = 0.0f;
      }
      cmd_dirty_ = true;
    }
    cmd_cv_.notify_one();
  }
  res->success = ok;
  res->message = ok ? "All 6 arm joints zeroed (SML_STATUS_HOMED)." : msg;
}

void SmlArmHardware::handle_estop_srv(
  const std_srvs::srv::Trigger::Request::SharedPtr /*req*/,
  std_srvs::srv::Trigger::Response::SharedPtr res)
{
  hw_active_.store(false, std::memory_order_release);
  std::string msg;
  const bool ok = send_control_request(SML_MSG_ESTOP, 0x7FU, 1U, msg);
  res->success = ok;
  res->message = ok ? "ESP32-S3 hardware E-Stop asserted." : msg;
}

void SmlArmHardware::handle_clear_estop_srv(
  const std_srvs::srv::Trigger::Request::SharedPtr /*req*/,
  std_srvs::srv::Trigger::Response::SharedPtr res)
{
  std::string msg;
  const bool ok = send_control_request(SML_MSG_ESTOP, 0x7FU, 0U, msg);
  if (ok) {
    SmlArmStateFrame st {};
    {
      std::lock_guard<std::mutex> slk(state_mtx_);
      st = latest_state_;
    }
    {
      std::lock_guard<std::mutex> clk(cmd_mtx_);
      for (size_t i = 0; i < SML_ARM_DOF; ++i) {
        const double pos = static_cast<double>(st.joint_pos_rad[i]);
        prev_cmd_rad_[i] = pos;
        ff_vel_rad_s_[i] = 0.0;
        pending_cmd_.joint_pos_rad[i] = st.joint_pos_rad[i];
        pending_cmd_.joint_vel_rad_s[i] = 0.0f;
      }
      pending_cmd_.enable_mask = 0x7FU;
      cmd_dirty_ = true;
    }
    hw_active_.store(true, std::memory_order_release);
    cmd_cv_.notify_one();
  }
  res->success = ok;
  res->message = ok ? "ESP32-S3 E-Stop cleared (coordinates synced)." : msg;
}

}  // namespace sml_arm_hardware

PLUGINLIB_EXPORT_CLASS(sml_arm_hardware::SmlArmHardware, hardware_interface::SystemInterface)
