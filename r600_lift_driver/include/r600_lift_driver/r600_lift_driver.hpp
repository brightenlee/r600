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

#ifndef R600_LIFT_DRIVER__R600_LIFT_DRIVER_HPP_
#define R600_LIFT_DRIVER__R600_LIFT_DRIVER_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <gpiod.hpp>
#include <modbus/modbus.h>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "realtime_tools/realtime_publisher.hpp"

#include "std_srvs/srv/trigger.hpp"
#include "r600_interfaces/action/control_lift.hpp"
#include "r600_interfaces/msg/control_board_feedback.hpp"
#include "r600_interfaces/msg/lift_error.hpp"
#include "r600_interfaces/msg/lift_feedback.hpp"
#include "r600_lift_driver/registers.hpp"

using ControlLiftAction = r600_interfaces::action::ControlLift;
using ControlBoardFeedbackMsg = r600_interfaces::msg::ControlBoardFeedback;
using LiftFeedbackMsg = r600_interfaces::msg::LiftFeedback;
using LiftError = r600_interfaces::msg::LiftError;

enum class LiftStatus
{
  SUCCESS,
  CANCELED,
  FAILED
};

class R600LiftDriver : public rclcpp::Node
{
public:
  R600LiftDriver(const std::string& node);

  ~R600LiftDriver();

  /**
   * \brief Open and configure the Modbus RTU link to the drive
   * \return true if the port was opened
   */
  bool connect_modbus();

  /**
   * \brief Open the GPIO chip and claim the limit and load sensor lines as inputs
   * \return true once every line reads
   */
  bool open_gpio();

  /**
   * \brief Read the drive state and write the operating parameters
   * \return true if every register was written and read back with the same value
   */
  bool initialize();

  /**
   * \brief Run the lift towards one end until the limit sensor there sees it
   * \param up true to raise the lift, false to lower it
   * \param check_cancel polled while moving, returns true when the caller wants to give up
   * \param[out] out_error LiftError code describing why the move stopped
   * \param[out] out_message reason for a failure, or a note if the lift was already there
   * \return SUCCESS once the limit sensor on that side is active and the lift rests on the brake
   */
  LiftStatus move_lift(bool up, const std::function<bool()>& check_cancel, uint8_t& out_error,
                       std::string& out_message);

  rclcpp_action::GoalResponse handle_lift_goal([[maybe_unused]] const rclcpp_action::GoalUUID& uuid,
                                               std::shared_ptr<const ControlLiftAction::Goal> goal);

  rclcpp_action::CancelResponse handle_lift_cancel(
      [[maybe_unused]] const std::shared_ptr<rclcpp_action::ServerGoalHandle<ControlLiftAction>> goal_handle);

  void handle_lift_accepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<ControlLiftAction>> goal_handle);

  void execute_lift(const std::shared_ptr<rclcpp_action::ServerGoalHandle<ControlLiftAction>> goal_handle);

  /**
   * \brief Clear a latched drive fault and report whether any alarm survived
   */
  void clear_alarm([[maybe_unused]] const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> response);

private:
  /**
   * \brief Read the drive while the lift is idle and publish lift/feedback
   */
  void poll_status();

  /**
   * \brief Sample the limit and load sensors and update their debounced states
   */
  void poll_gpio();

  /**
   * \brief Update a debounced input with one raw sample
   * \param raw what the input read this time
   * \param[in,out] count samples in a row that disagreed with the state
   * \param[in,out] state the debounced state, changed once enough samples agree
   * \param on_message logged when the state turns true
   * \param off_message logged when the state turns false
   */
  void debounce_input(bool raw, int& count, std::atomic<bool>& state, const char* on_message, const char* off_message);

  /**
   * \brief Stop the lift at the stop deceleration and leave it on the brake
   * \return false after logging if the drive did not switch off in time
   */
  bool stop_motion();

  /**
   * \brief Read both alarm words as alarm names
   * \return comma separated alarm names, or a note that nothing is raised
   */
  std::string read_alarm();

  /**
   * \brief Tell why the servo switched off unexpectedly
   * \param status the status word that showed it stopped
   * \return human readable reason
   */
  std::string describe_stop(uint16_t status) const;

  /**
   * \brief Switch the servo on from any drive state, holding the current position
   * \param[out] out_message human readable reason, left as it was on success
   * \return LiftError::NONE once the servo is on, otherwise the code saying why it is not
   */
  uint8_t enable_servo(std::string& out_message);

  /**
   * \brief Stop the drive and switch the servo off, so the brake holds the lift
   * \return false after logging if the drive did not switch off in time
   */
  bool release_servo();

  /**
   * \brief Poll the status word until the drive reaches a state, since the brake makes a switch take its delay
   * \param reached returns true for the status word being waited for
   * \param timeout how long to wait before giving up
   * \param[out] status the last status word read, for the caller to report
   * \return true once reached says so
   */
  bool wait_for_state(const std::function<bool(uint16_t)>& reached, std::chrono::milliseconds timeout,
                      uint16_t& status);

  /**
   * \brief How long a trapezoidal profile needs to cover a distance at the configured rates
   * \param distance travel in encoder increments, sign is ignored
   * \return seconds, or zero if the speed or acceleration is not set
   */
  double expected_travel_time(int64_t distance) const;

  /**
   * \brief Set the target to the current position, so the servo does not move to an old one
   * \return false if a read or write failed, which that helper has already logged
   */
  bool hold_current_position();

  /**
   * \brief Run fn on the one worker thread, after the previous one has finished
   * \param fn work to run off the calling thread
   */
  void launch_worker(std::function<void()> fn);

  // Every helper below needs mutex_ held, since the Modbus context is not thread safe

  /**
   * \brief Read one 16 bit register
   * \param addr Modbus address of the register
   * \param[out] out value the drive returned
   * \param desc what the read is for, used in the error log
   * \return false if the drive did not answer either attempt
   */
  bool read_u16(int addr, uint16_t& out, const char* desc);

  /**
   * \brief Read a 32 bit object as two consecutive registers
   * \param addr Modbus address of the low word
   * \param[out] out value the drive returned
   * \param desc what the read is for, used in the error log
   * \return false if the drive did not answer either attempt
   */
  bool read_u32(int addr, uint32_t& out, const char* desc);

  /**
   * \brief Write one 16 bit register and wait for the drive to apply it
   * \param addr Modbus address of the register
   * \param value value to write
   * \param desc what the write is for, used in the error log
   * \return false if the drive did not accept either attempt
   */
  bool write_u16(int addr, uint16_t value, const char* desc);

  /**
   * \brief Write a 32 bit object as two consecutive registers and wait for the drive to apply it
   * \param addr Modbus address of the low word
   * \param value value to write
   * \param desc what the write is for, used in the error log
   * \return false if the drive did not accept either attempt
   */
  bool write_u32(int addr, uint32_t value, const char* desc);

  /**
   * \brief Write one 16 bit register and read it back to confirm the drive kept it
   * \param addr Modbus address of the register
   * \param value value to write
   * \param desc what the write is for, used in the error log
   * \return false if the write failed or the read back did not match
   */
  bool write_u16_verified(int addr, uint16_t value, const char* desc);

  /**
   * \brief Write a 32 bit object and read it back to confirm the drive kept it
   * \param addr Modbus address of the low word
   * \param value value to write
   * \param desc what the write is for, used in the error log
   * \return false if the write failed or the read back did not match
   */
  bool write_u32_verified(int addr, uint32_t value, const char* desc);

  // ROS2 interfaces
  rclcpp_action::Server<ControlLiftAction>::SharedPtr action_lift_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_clear_alarm_;

  rclcpp::Subscription<ControlBoardFeedbackMsg>::SharedPtr sub_control_board_;

  rclcpp::Publisher<LiftFeedbackMsg>::SharedPtr pub_lift_;
  std::shared_ptr<realtime_tools::RealtimePublisher<LiftFeedbackMsg>> rp_lift_;

  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr gpio_timer_;

  rclcpp::CallbackGroup::SharedPtr action_callback_group_;
  rclcpp::CallbackGroup::SharedPtr status_callback_group_;
  rclcpp::CallbackGroup::SharedPtr gpio_callback_group_;

  mutable std::mutex mutex_;

  // Modbus RTU interface
  std::string port_;
  modbus_t* ctx_{ nullptr };

  // GPIO interface
  gpiod::chip chip_;
  gpiod::line lower_line_;
  gpiod::line upper_line_;
  gpiod::line load_line_1_;
  gpiod::line load_line_2_;

  // Lift parameters
  int lift_speed_{ 0 };                   // rpm at the motor
  int lift_acceleration_{ 0 };            // rpm/s at the motor
  int stop_deceleration_{ 0 };            // rpm/s at the motor, for a stop at a limit or a cancel
  double max_travel_revolutions_{ 0.0 };  // motor turns one move may take before giving up

  // GPIO sensors after debouncing
  std::atomic<bool> lower_limit_{ false };
  std::atomic<bool> upper_limit_{ false };
  std::atomic<bool> loaded_{ false };
  std::atomic<bool> gpio_ok_{ false };
  int lower_debounce_count_{ 0 };
  int upper_debounce_count_{ 0 };
  int load_debounce_count_{ 0 };
  int gpio_read_failures_{ 0 };

  // Load sensor mismatch, used only in poll_gpio
  int load_mismatch_samples_{ 0 };
  bool load_mismatch_reported_{ false };

  // Emergency stop from the control board
  std::atomic<bool> estop_{ false };

  // Whether the lift is moving
  std::atomic<uint8_t> motion_{ LiftFeedbackMsg::STOPPED };

  // Last values read from the drive, for the feedback and change logs
  // The move updates the status word and the position too
  std::atomic<uint16_t> last_status_word_{ 0 };
  std::atomic<int32_t> last_position_{ 0 };
  uint16_t last_error_state_{ 0 };
  uint16_t last_extended_error_{ 0 };
  uint16_t last_overload_level_{ 0 };

  // Only one command at a time
  std::atomic<bool> is_running_{ false };
  std::atomic<bool> shutdown_requested_{ false };
  std::mutex worker_mutex_;
  std::thread worker_thread_;

  // Polls in a row that got no answer, and the node shuts down at MODBUS_FATAL_FAILURES
  int modbus_read_failures_{ 0 };
};

#endif  // R600_LIFT_DRIVER__R600_LIFT_DRIVER_HPP_
