#ifndef SML_ARM_HARDWARE__SML_ARM_HARDWARE_HPP_
#define SML_ARM_HARDWARE__SML_ARM_HARDWARE_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "sml_arm_hardware/serial_transport.hpp"
#include "sml_arm_hardware/sml_arm_protocol.h"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace sml_arm_hardware
{

struct JointHardwareConfig
{
  uint32_t steps_per_rev = 1600U;
  float gear_ratio = 100.0f;
  float min_angle_rad = -3.14159f;
  float max_angle_rad = 3.14159f;
  float max_vel_rad_s = 0.5236f;
  float max_accel_rad_s2 = 0.3098f;
  bool invert = false;
};

class SmlArmHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(SmlArmHardware)

  ~SmlArmHardware() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void tx_loop();
  void rx_loop();
  void start_io_threads();
  void stop_io_threads();
  bool send_control_request(uint8_t msg_type, uint8_t axis_mask, uint8_t action, std::string & msg);
  bool push_joint_calibration(std::string & msg);
  void publish_status();

  void handle_set_zero_srv(
    const std_srvs::srv::Trigger::Request::SharedPtr req,
    std_srvs::srv::Trigger::Response::SharedPtr res);
  void handle_estop_srv(
    const std_srvs::srv::Trigger::Request::SharedPtr req,
    std_srvs::srv::Trigger::Response::SharedPtr res);
  void handle_clear_estop_srv(
    const std_srvs::srv::Trigger::Request::SharedPtr req,
    std_srvs::srv::Trigger::Response::SharedPtr res);

  // Configuration parameters
  std::string serial_port_ = "/dev/ttyUSB0";
  int baud_rate_ = 921600;
  int comm_timeout_ms_ = 250;
  bool auto_zero_ = false;
  bool push_calibration_ = true;
  std::array<JointHardwareConfig, SML_ARM_DOF> joint_cfgs_{};

  // Joint interface names & RT-cached handles (zero lookup in read/write)
  std::array<std::string, SML_ARM_DOF> arm_joint_names_{};
  std::array<std::string, SML_GRIPPER_JOINTS> grip_joint_names_{};
  std::array<hardware_interface::StateInterface::SharedPtr, SML_ARM_DOF> arm_pos_state_h_{};
  std::array<hardware_interface::StateInterface::SharedPtr, SML_ARM_DOF> arm_vel_state_h_{};
  std::array<hardware_interface::CommandInterface::SharedPtr, SML_ARM_DOF> arm_pos_cmd_h_{};
  std::array<hardware_interface::CommandInterface::SharedPtr, SML_ARM_DOF> arm_vel_cmd_h_{};
  std::array<hardware_interface::StateInterface::SharedPtr, SML_GRIPPER_JOINTS> grip_pos_state_h_{};
  std::array<hardware_interface::StateInterface::SharedPtr, SML_GRIPPER_JOINTS> grip_vel_state_h_{};
  std::array<hardware_interface::CommandInterface::SharedPtr, SML_GRIPPER_JOINTS> grip_pos_cmd_h_{};

  // RT feedforward estimation state
  std::array<double, SML_ARM_DOF> prev_cmd_rad_{};
  std::array<double, SML_ARM_DOF> ff_vel_rad_s_{};
  std::array<double, SML_GRIPPER_JOINTS> prev_grip_m_{};

  // Async serial transport & thread synchronization
  SerialTransport serial_;
  std::thread tx_thread_;
  std::thread rx_thread_;
  std::atomic<bool> io_running_{false};
  std::atomic<bool> hw_active_{false};
  bool win_timer_active_ = false;

  std::mutex cmd_mtx_;
  std::condition_variable cmd_cv_;
  SmlArmCommandFrame pending_cmd_{};
  bool cmd_dirty_ = false;

  // Synchronous request slot executed cleanly inside tx_thread_ / rx_thread_
  struct PendingReq
  {
    bool active = false;
    bool sent = false;
    bool done = false;
    bool success = false;
    uint8_t msg_type = 0U;
    uint16_t seq = 0U;
    std::vector<uint8_t> raw;
    uint8_t error_code = 0U;
    std::string detail;
  };
  std::mutex req_mtx_;
  std::condition_variable req_cv_;
  PendingReq pending_req_;

  struct TxStamp
  {
    uint16_t seq = 0U;
    std::chrono::steady_clock::time_point tp{};
    bool valid = false;
  };

  std::mutex state_mtx_;
  SmlArmStateFrame latest_state_{};
  bool has_rx_state_ = false;
  std::chrono::steady_clock::time_point last_rx_tp_{};
  std::array<TxStamp, 16> tx_stamps_{};
  size_t tx_stamp_idx_ = 0U;
  double last_rtt_ms_ = 0.0;
  double max_rtt_ms_ = 0.0;
  double tx_rate_hz_ = 0.0;
  double rx_rate_hz_ = 0.0;
  std::atomic<double> write_dt_ms_{10.0};
  uint64_t crc_errors_ = 0;
  std::atomic<uint16_t> next_seq_{1U};

  // Non-RT ROS 2 diagnostics & safety services
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_set_zero_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_clear_estop_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace sml_arm_hardware

#endif  // SML_ARM_HARDWARE__SML_ARM_HARDWARE_HPP_
