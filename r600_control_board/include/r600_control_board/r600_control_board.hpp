// Copyright (c) 2026, ROAS Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef R600_CONTROL_BOARD__R600_CONTROL_BOARD_HPP_
#define R600_CONTROL_BOARD__R600_CONTROL_BOARD_HPP_

#include <algorithm>
#include <array>
#include <atomic>
#include <bitset>
#include <cmath>
#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <libserial/SerialPort.h>

#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_publisher.hpp"

#include "std_msgs/msg/empty.hpp"
#include "r600_interfaces/srv/set_charging.hpp"
#include "r600_interfaces/srv/set_led.hpp"
#include "r600_interfaces/msg/battery_feedback.hpp"
#include "r600_interfaces/msg/control_board_feedback.hpp"
#include "r600_interfaces/msg/robot_feedback.hpp"

using ChargingService = r600_interfaces::srv::SetCharging;
using LEDService = r600_interfaces::srv::SetLED;
using BatteryFeedbackMsg = r600_interfaces::msg::BatteryFeedback;
using ControlBoardFeedbackMsg = r600_interfaces::msg::ControlBoardFeedback;
using RobotFeedbackMsg = r600_interfaces::msg::RobotFeedback;

enum class LedState
{
  Normal,
  Warning,
  Charging,
  Error,
  Estop,
};

struct LedCommand
{
  uint8_t color{ 0 };
  uint8_t mode{ 0 };

  bool operator==(const LedCommand& other) const
  {
    return color == other.color && mode == other.mode;
  }

  bool operator!=(const LedCommand& other) const
  {
    return !(*this == other);
  }
};

struct PendingCommand
{
  enum class Type
  {
    LED,
    CHARGING,
  };

  Type type{ Type::LED };
  LedCommand led{};
  bool charging_enable{ false };
  std::shared_ptr<std::promise<bool>> result;
};

class R600ControlBoard : public rclcpp::Node
{
public:
  R600ControlBoard(const std::string& node);

  ~R600ControlBoard() override;

  /**
   * \brief Update internal error / estop flags from robot feedback and refresh the LED state
   * \param msg robot feedback
   */
  void robot_feedback_callback(const RobotFeedbackMsg::ConstSharedPtr& msg);

  /**
   * \brief Enable or disable the charging relay on the control board
   * \param req service request (charging on/off)
   * \param resp service response (success flag and message)
   */
  void set_charging(const std::shared_ptr<ChargingService::Request> req,
                    std::shared_ptr<ChargingService::Response> resp);

  /**
   * \brief Forward a SetLED request to the control board (rejected when internal LED control is enabled)
   * \param req service request (color / mode)
   * \param resp service response (success flag and message)
   */
  void set_led(const std::shared_ptr<LEDService::Request> req, std::shared_ptr<LEDService::Response> resp);

  /**
   * \brief Send a SetLED frame to the device with a mode-specific transition time
   * \param command desired color / mode
   * \return true on confirmed response
   */
  bool send_led_command(const LedCommand& command);

  /**
   * \brief Timer callback: request the control board status frame, validate, and publish feedback
   */
  void get_control_board_feedback();

  /**
   * \brief Timer callback: request BMS status + cell voltage frames and publish battery feedback
   */
  void get_battery_feedback();

  /**
   * \brief Map a logical LED state to a (color, mode) pair
   * \param state desired LED state
   * \return matching (color, mode) command
   */
  LedCommand create_led_command(LedState state) const;

  /**
   * \brief Resolve the desired LED state by priority (Estop > Error > Charging > Warning > Normal)
   *        and send a SetLED request only when it differs from the last sent command
   */
  void update_led_state();

  /**
   * \brief Single periodic tick
   */
  void timer_callback();

private:
  /**
   * \brief Block until at least `inter_tx_gap_` has elapsed since the last MCU transaction
   */
  void wait_for_gap();

  /**
   * \brief Record the current time as the end of the most recent MCU transaction
   */
  void mark_tx();

  /**
   * \brief Move pending commands into a local queue and execute them one by one with gap enforcement
   */
  void drain_pending_commands();

  /**
   * \brief Dispatch one pending command
   * \return true on confirmed MCU response
   */
  bool execute_pending(const PendingCommand& cmd);

  /**
   * \brief Push a command into the pending queue
   */
  void enqueue_command(PendingCommand&& cmd);

  /**
   * \brief Open the serial port if not already open
   * \return true if the port is open after the call
   */
  bool ensure_serial_open();

  /**
   * \brief Two's-complement 16-bit checksum over the half-open byte range [start, end)
   * \param buf serial buffer
   * \param start inclusive start index
   * \param end exclusive end index
   * \return packed 16-bit checksum
   */
  static uint16_t compute_checksum(const LibSerial::DataBuffer& buf, size_t start, size_t end);

  /**
   * \brief Send a 9-byte short command frame with four payload bytes and read the 9-byte response
   *        under serial_mutex_
   * \param cmd_id command code byte
   * \param payload0 payload byte 0
   * \param payload1 payload byte 1
   * \param payload2 payload byte 2
   * \param payload3 payload byte 3
   * \param resp_buffer destination for the response frame
   * \param expected_resp_cmd expected response command byte
   * \param ctx label used in error logs
   * \return true on a valid response with matching header and command
   */
  bool exchange_short_command(uint8_t cmd_id, uint8_t payload0, uint8_t payload1, uint8_t payload2, uint8_t payload3,
                              LibSerial::DataBuffer& resp_buffer, uint8_t expected_resp_cmd, const char* ctx);

  // ROS2 interfaces
  rclcpp::Service<ChargingService>::SharedPtr srv_set_charging_;
  rclcpp::Service<LEDService>::SharedPtr srv_set_led_;

  rclcpp::Subscription<RobotFeedbackMsg>::SharedPtr sub_robot_feedback_;

  rclcpp::Publisher<BatteryFeedbackMsg>::SharedPtr pub_battery_;
  rclcpp::Publisher<ControlBoardFeedbackMsg>::SharedPtr pub_control_board_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_fault_reset_;

  std::shared_ptr<realtime_tools::RealtimePublisher<BatteryFeedbackMsg>> rp_battery_;
  std::shared_ptr<realtime_tools::RealtimePublisher<ControlBoardFeedbackMsg>> rp_control_board_;

  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::CallbackGroup::SharedPtr timer_callback_group_;
  rclcpp::CallbackGroup::SharedPtr service_callback_group_;

  mutable std::mutex serial_mutex_, state_mutex_, update_mutex_, pending_mutex_;

  LibSerial::SerialPort serial_;
  std::string port_;
  bool use_internal_led_control_{ false };
  std::atomic<bool> shutting_down_{ false };

  std::queue<PendingCommand> pending_commands_;
  std::chrono::steady_clock::time_point last_tx_time_{ std::chrono::steady_clock::time_point::min() };
  std::chrono::milliseconds inter_tx_gap_{ 20 };

  // Previous RESET button state, for rising-edge fault-reset publishing
  bool prev_reset_button_{ false };

  // Latest received robot feedback flags for LED state
  bool latest_warning_{ false };
  bool latest_charging_{ false };
  bool latest_error_{ false };
  bool latest_estop_{ false };

  // Latest received snapshots
  std::optional<BatteryFeedbackMsg> latest_battery_snapshot_;
  std::optional<ControlBoardFeedbackMsg> latest_control_board_snapshot_;
  std::optional<LedCommand> last_led_command_;
};

#endif  // R600_CONTROL_BOARD__R600_CONTROL_BOARD_HPP_
