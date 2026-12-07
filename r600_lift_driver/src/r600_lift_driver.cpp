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

#include "r600_lift_driver/r600_lift_driver.hpp"

#include <cmath>
#include <iterator>
#include <stdexcept>

constexpr int MODBUS_BAUDRATE = 19200;
constexpr int MODBUS_SLAVE_ID = 3;
constexpr int MODBUS_RESPONSE_TIMEOUT_US = 500000;
constexpr int MODBUS_COMMAND_DELAY_MS = 10;
constexpr int MODBUS_ATTEMPTS = 2;
constexpr int MODBUS_FATAL_FAILURES = 10;

constexpr int SERVO_SETTLE_MS = 200;
constexpr int ENABLE_TIMEOUT_MS = 500;
constexpr int RELEASE_TIMEOUT_MS = 2000;  // A stop from the top speed plus the brake delay, with room to spare

constexpr const char* GPIO_CHIP_LABEL = "gpio_eiois200";
constexpr unsigned int LOWER_LIMIT_LINE = 2;
constexpr unsigned int UPPER_LIMIT_LINE = 7;
constexpr unsigned int LOAD_SENSOR_1_LINE = 1;
constexpr unsigned int LOAD_SENSOR_2_LINE = 6;

constexpr int STATUS_POLL_INTERVAL_MS = 100;
constexpr int GPIO_POLL_INTERVAL_MS = 5;
constexpr int GPIO_DEBOUNCE_SAMPLES = 2;
constexpr int GPIO_FAILURES_UNTIL_LOST = 3;
constexpr int LOAD_SENSOR_MISMATCH_MS = 1000;  // Longer than a load takes to settle on both sensors

constexpr uint16_t MAX_SPEED_LIMIT_RPM = 3000;  // Rated speed of the motor

constexpr int MOVE_POLL_INTERVAL_MS = 5;
constexpr int MOVE_DRIVE_CHECK_INTERVAL_MS = 200;
constexpr int DRIVE_READ_FAILURES_UNTIL_LOST = 2;
constexpr double MOVE_TIMEOUT_FACTOR = 2.0;
constexpr double MOVE_TIMEOUT_FLOOR_S = 5.0;
constexpr double TRAVEL_END_WINDOW_REVOLUTIONS = 0.03;  // Distance from the travel end that counts as reached

constexpr uint16_t GAIN_KVP = 80;
constexpr uint16_t GAIN_KVI = 1;
constexpr uint16_t GAIN_KVI_32 = 0;
constexpr uint16_t GAIN_KPP = 800;

constexpr int DIN_FUNCTION_REGISTERS[] = { reg::DIN1_FUNCTION, reg::DIN2_FUNCTION, reg::DIN3_FUNCTION,
                                           reg::DIN4_FUNCTION, reg::DIN5_FUNCTION, reg::DIN6_FUNCTION,
                                           reg::DIN7_FUNCTION };

R600LiftDriver::R600LiftDriver(const std::string& node) : Node(node)
{
  this->declare_parameter<std::string>("port", "/dev/ttyS0");
  this->declare_parameter<int>("lift_speed", 1000);
  this->declare_parameter<int>("lift_acceleration", 2000);
  this->declare_parameter<int>("stop_deceleration", 3000);
  this->declare_parameter<double>("max_travel_revolutions", 110.0);

  this->get_parameter("port", port_);
  this->get_parameter("lift_speed", lift_speed_);
  this->get_parameter("lift_acceleration", lift_acceleration_);
  this->get_parameter("stop_deceleration", stop_deceleration_);
  this->get_parameter("max_travel_revolutions", max_travel_revolutions_);

  action_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  status_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  gpio_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rcl_action_server_options_t action_server_options = rcl_action_server_get_default_options();

  action_lift_ = rclcpp_action::create_server<ControlLiftAction>(
      this, "lift/control",
      std::bind(&R600LiftDriver::handle_lift_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&R600LiftDriver::handle_lift_cancel, this, std::placeholders::_1),
      std::bind(&R600LiftDriver::handle_lift_accepted, this, std::placeholders::_1), action_server_options,
      action_callback_group_);

  srv_clear_alarm_ = this->create_service<std_srvs::srv::Trigger>(
      "lift/clear_alarm", std::bind(&R600LiftDriver::clear_alarm, this, std::placeholders::_1, std::placeholders::_2));

  sub_control_board_ = this->create_subscription<ControlBoardFeedbackMsg>(
      "control_board/feedback", 10, [this](const ControlBoardFeedbackMsg::SharedPtr msg) {
        estop_.store(msg->estop_switch, std::memory_order_relaxed);
      });

  pub_lift_ = this->create_publisher<LiftFeedbackMsg>("lift/feedback", 10);
  rp_lift_ = std::make_shared<realtime_tools::RealtimePublisher<LiftFeedbackMsg>>(pub_lift_);

  if (!open_gpio())
    throw std::runtime_error("Failed to open the GPIO sensors");

  if (!connect_modbus())
    throw std::runtime_error("Failed to connect Modbus");

  if (initialize())
  {
    RCLCPP_INFO(this->get_logger(), "Initialized lift successfully.");
  }
  else
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to initialize lift.");
    modbus_close(ctx_);
    modbus_free(ctx_);
    throw std::runtime_error("Failed to initialize lift");
  }

  gpio_timer_ = this->create_wall_timer(std::chrono::milliseconds(GPIO_POLL_INTERVAL_MS),
                                        std::bind(&R600LiftDriver::poll_gpio, this), gpio_callback_group_);
  status_timer_ = this->create_wall_timer(std::chrono::milliseconds(STATUS_POLL_INTERVAL_MS),
                                          std::bind(&R600LiftDriver::poll_status, this), status_callback_group_);
}

R600LiftDriver::~R600LiftDriver()
{
  shutdown_requested_.store(true, std::memory_order_relaxed);

  {
    std::unique_lock worker_lock(worker_mutex_);

    if (worker_thread_.joinable())
      worker_thread_.join();
  }

  std::unique_lock lock(mutex_);
  release_servo();

  if (ctx_)
  {
    modbus_close(ctx_);
    modbus_free(ctx_);
  }
}

bool R600LiftDriver::connect_modbus()
{
  std::unique_lock lock(mutex_);

  ctx_ = modbus_new_rtu(port_.c_str(), MODBUS_BAUDRATE, 'N', 8, 1);

  if (ctx_ == nullptr)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to create Modbus context: %s", modbus_strerror(errno));
    return false;
  }

  if (modbus_connect(ctx_) == -1)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to connect Modbus on [%s]: %s", port_.c_str(), modbus_strerror(errno));
    modbus_free(ctx_);
    return false;
  }

  modbus_set_slave(ctx_, MODBUS_SLAVE_ID);
  modbus_set_response_timeout(ctx_, 0, MODBUS_RESPONSE_TIMEOUT_US);

  return true;
}

bool R600LiftDriver::open_gpio()
{
  try
  {
    chip_.open(GPIO_CHIP_LABEL, gpiod::chip::OPEN_BY_LABEL);

    lower_line_ = chip_.get_line(LOWER_LIMIT_LINE);
    upper_line_ = chip_.get_line(UPPER_LIMIT_LINE);
    load_line_1_ = chip_.get_line(LOAD_SENSOR_1_LINE);
    load_line_2_ = chip_.get_line(LOAD_SENSOR_2_LINE);

    gpiod::line_request request;
    request.consumer = "r600_lift";
    request.request_type = gpiod::line_request::DIRECTION_INPUT;
    request.flags = gpiod::line_request::FLAG_ACTIVE_LOW;

    lower_line_.request(request);
    upper_line_.request(request);
    load_line_1_.request(request);
    load_line_2_.request(request);

    lower_limit_.store(lower_line_.get_value() != 0, std::memory_order_relaxed);
    upper_limit_.store(upper_line_.get_value() != 0, std::memory_order_relaxed);
    loaded_.store(load_line_1_.get_value() != 0 || load_line_2_.get_value() != 0, std::memory_order_relaxed);

    gpio_ok_.store(true, std::memory_order_relaxed);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to open GPIO chip [%s]: %s", GPIO_CHIP_LABEL, e.what());
    return false;
  }

  RCLCPP_INFO(this->get_logger(), "Opened GPIO chip [%s]. Lower limit: %s, Upper limit: %s, Load: %s", GPIO_CHIP_LABEL,
              lower_limit_.load() ? "active" : "released", upper_limit_.load() ? "active" : "released",
              loaded_.load() ? "detected" : "none");

  if (lower_limit_.load() && upper_limit_.load())
    RCLCPP_WARN(this->get_logger(), "Both limit sensors are active. Check the sensor wiring.");

  return true;
}

bool R600LiftDriver::initialize()
{
  std::unique_lock lock(mutex_);

  uint32_t device_type = 0, drive_resolution = 0;
  uint16_t status_word = 0, error_state = 0, extended_error = 0;

  if (!read_u32(reg::DEVICE_TYPE, device_type, "read device type") ||
      !read_u32(reg::ENCODER_RESOLUTION, drive_resolution, "read encoder resolution") ||
      !read_u16(reg::STATUS_WORD, status_word, "read status word") ||
      !read_u16(reg::ERROR_STATE, error_state, "read error state") ||
      !read_u16(reg::EXTENDED_ERROR, extended_error, "read extended error"))
    return false;

  if (drive_resolution != static_cast<uint32_t>(unit::ENCODER_RESOLUTION))
  {
    RCLCPP_ERROR(this->get_logger(), "Encoder resolution is %u inc/rev but the driver assumes %d inc/rev.",
                 drive_resolution, unit::ENCODER_RESOLUTION);
    return false;
  }

  RCLCPP_INFO(this->get_logger(), "Drive identified. Device type: 0x%08X, Status: 0x%04X, Encoder: %u inc/rev",
              device_type, status_word, drive_resolution);

  // Running against a closed brake damages the motor, so the brake setup is checked before enabling
  uint16_t brake_installed = 0, out5_function = 0;

  if (!read_u16(reg::ADDITIONAL_DEVICE, brake_installed, "read additional device") ||
      !read_u16(reg::DOUT5_FUNCTION, out5_function, "read OUT5 function"))
    return false;

  if (brake_installed != additional_device::BRAKE || out5_function != dout_function::MOTOR_BRAKE)
  {
    RCLCPP_ERROR(this->get_logger(),
                 "The drive is not set up for the holding brake. Additional device (6410.17): %u, expected %u. "
                 "OUT5 function (2010.13): 0x%04X, expected 0x%04X. Set them with KincoServo3 and store the motor "
                 "parameters.",
                 brake_installed, additional_device::BRAKE, out5_function, dout_function::MOTOR_BRAKE);
    return false;
  }

  // Stop mode
  if (!write_u16_verified(reg::QUICK_STOP_MODE, stop_mode::QUICK_RAMP_THEN_OFF, "set quick stop mode") ||
      !write_u16_verified(reg::FAULT_STOP_MODE, stop_mode::WITHOUT_CONTROL, "set fault stop mode") ||
      !write_u16_verified(reg::SHUTDOWN_STOP_MODE, stop_mode::QUICK_RAMP_THEN_OFF, "set shutdown stop mode") ||
      !write_u16_verified(reg::DISABLE_STOP_MODE, stop_mode::QUICK_RAMP_THEN_OFF, "set disable stop mode") ||
      !write_u16_verified(reg::HALT_MODE, halt_mode::QUICK_RAMP, "set halt mode"))
    return false;

  // Clear a latched fault and leave the drive disabled
  if (error_state != 0 || extended_error != 0 || (status_word & status_bits::FAULT))
  {
    RCLCPP_WARN(this->get_logger(), "Drive is in fault state (%s). Resetting.",
                alarm_bits::describe(error_state, extended_error).c_str());

    if (!write_u16(reg::CONTROL_WORD, control_word::SHUTDOWN, "lower the reset bit") ||
        !write_u16(reg::CONTROL_WORD, control_word::FAULT_RESET, "reset fault"))
      return false;
  }

  if (!release_servo())
    return false;

  if (!write_u16_verified(reg::OPERATION_MODE, operation_mode::POSITION, "select position mode"))
    return false;

  for (size_t i = 0; i < std::size(DIN_FUNCTION_REGISTERS); ++i)
  {
    uint16_t function = 0;

    if (!read_u16(DIN_FUNCTION_REGISTERS[i], function, "read input function"))
      continue;

    if (function == din_function::NONE)
      continue;

    if (!write_u16_verified(DIN_FUNCTION_REGISTERS[i], din_function::NONE, "clear input function"))
      return false;
  }

  // Speed and acceleration
  if (!write_u16_verified(reg::MAX_SPEED_RPM, MAX_SPEED_LIMIT_RPM, "set max speed") ||
      !write_u32_verified(reg::PROFILE_SPEED, unit::rpm_to_dec(lift_speed_), "set profile speed") ||
      !write_u32_verified(reg::PROFILE_ACCELERATION, unit::rpm_s_to_dec(lift_acceleration_),
                          "set profile acceleration") ||
      !write_u32_verified(reg::PROFILE_DECELERATION, unit::rpm_s_to_dec(lift_acceleration_),
                          "set profile deceleration") ||
      !write_u32_verified(reg::QUICK_STOP_DECELERATION, unit::rpm_s_to_dec(stop_deceleration_),
                          "set quick stop deceleration"))
    return false;

  // Control loop gains
  if (!write_u16_verified(reg::KVP, GAIN_KVP, "set velocity proportional gain") ||
      !write_u16_verified(reg::KVI, GAIN_KVI, "set velocity integral gain") ||
      !write_u16_verified(reg::KVI_32, GAIN_KVI_32, "set fine velocity integral gain") ||
      !write_u16_verified(reg::KPP, GAIN_KPP, "set position proportional gain"))
    return false;

  RCLCPP_INFO(this->get_logger(), "Motion profile set. Speed: %d rpm, Ramp: %d rpm/s, Stop: %d rpm/s", lift_speed_,
              lift_acceleration_, stop_deceleration_);

  return true;
}

LiftStatus R600LiftDriver::move_lift(bool up, const std::function<bool()>& check_cancel, uint8_t& out_error,
                                     std::string& out_message)
{
  auto fail = [&out_error, &out_message](uint8_t error, std::string message) {
    out_error = error;
    out_message = std::move(message);
    return LiftStatus::FAILED;
  };

  const char* direction = up ? "up" : "down";
  const char* limit_name = up ? "upper" : "lower";
  const std::atomic<bool>& stop_limit = up ? upper_limit_ : lower_limit_;
  const std::atomic<bool>& start_limit = up ? lower_limit_ : upper_limit_;

  if (estop_.load(std::memory_order_relaxed))
    return fail(LiftError::ESTOP, "The emergency stop is pressed.");

  if (!gpio_ok_.load(std::memory_order_relaxed))
    return fail(LiftError::SENSOR, "The limit sensors cannot be read.");

  if (lower_limit_.load(std::memory_order_relaxed) && upper_limit_.load(std::memory_order_relaxed))
    return fail(LiftError::SENSOR, "Both limit sensors are active. Check the sensor wiring.");

  if (stop_limit.load(std::memory_order_relaxed))
  {
    out_error = LiftError::NONE;
    out_message = std::string("Already at the ") + limit_name + " limit.";
    RCLCPP_INFO(this->get_logger(), "%s", out_message.c_str());
    return LiftStatus::SUCCESS;
  }

  // Mark the lift as moving, so poll_status leaves the bus to the move
  motion_.store(up ? LiftFeedbackMsg::MOVING_UP : LiftFeedbackMsg::MOVING_DOWN, std::memory_order_relaxed);
  auto reset_motion_on_exit = std::shared_ptr<void>(
      nullptr, [this](void*) { motion_.store(LiftFeedbackMsg::STOPPED, std::memory_order_relaxed); });

  // Set up before enabling, so every exit stops the lift and leaves it on the brake
  bool stopped = false;
  bool stop_succeeded = true;
  auto stop = [this, &stopped, &stop_succeeded]() {
    if (stopped)
      return stop_succeeded;

    stopped = true;
    std::unique_lock lock(mutex_);
    stop_succeeded = stop_motion();
    return stop_succeeded;
  };
  auto stop_on_exit = std::shared_ptr<void>(nullptr, [&stop](void*) { stop(); });

  // A failed stop is reported first, since the lift may still be moving
  auto stop_and_fail = [&stop, &fail](uint8_t error, std::string message) {
    if (!stop())
      return fail(LiftError::COMMUNICATION, message + " Failed to stop the lift.");

    return fail(error, std::move(message));
  };

  {
    std::unique_lock lock(mutex_);

    std::string message;
    if (const uint8_t error = enable_servo(message); error != LiftError::NONE)
      return fail(error, message);
  }

  int32_t start_position = 0;
  {
    std::unique_lock lock(mutex_);

    if (!write_u32_verified(reg::PROFILE_SPEED, unit::rpm_to_dec(lift_speed_), "set profile speed"))
      return fail(LiftError::COMMUNICATION, "Failed to set up the move.");

    uint32_t position = 0;
    if (!read_u32(reg::ACTUAL_POSITION, position, "read actual position"))
      return fail(LiftError::COMMUNICATION, "Failed to read the position before moving.");

    start_position = static_cast<int32_t>(position);
  }

  // A positive motor turn raises the lift
  const int64_t travel_inc = std::llround(max_travel_revolutions_ * unit::ENCODER_RESOLUTION);
  const int64_t travel_end = static_cast<int64_t>(start_position) + (up ? travel_inc : -travel_inc);

  const double timeout_s = std::max(MOVE_TIMEOUT_FLOOR_S, expected_travel_time(travel_inc) * MOVE_TIMEOUT_FACTOR);
  RCLCPP_INFO(this->get_logger(), "Moving %s. Position: %d inc", direction, start_position);

  {
    std::unique_lock lock(mutex_);

    if (!write_u32(reg::TARGET_POSITION, static_cast<uint32_t>(static_cast<int32_t>(travel_end)),
                   "set target position") ||
        !write_u16(reg::CONTROL_WORD, control_word::ABSOLUTE_ARMED, "arm the move") ||
        !write_u16(reg::CONTROL_WORD, control_word::ABSOLUTE_TRIGGER, "start the move") ||
        !write_u16(reg::CONTROL_WORD, control_word::ABSOLUTE_ARMED, "finish the setpoint handshake"))
      return fail(LiftError::COMMUNICATION, "Failed to start the move.");
  }

  const auto started = std::chrono::steady_clock::now();
  auto last_drive_check = started;
  int drive_read_failures = 0;
  bool start_limit_was_active = start_limit.load(std::memory_order_relaxed);
  uint32_t position = static_cast<uint32_t>(start_position);

  while (rclcpp::ok())
  {
    if (estop_.load(std::memory_order_relaxed))
      return stop_and_fail(LiftError::ESTOP, "The emergency stop was pressed during the move.");

    if (!gpio_ok_.load(std::memory_order_relaxed))
      return stop_and_fail(LiftError::SENSOR, "Lost the limit sensors during the move.");

    if (stop_limit.load(std::memory_order_relaxed))
    {
      if (!stop())
        return fail(LiftError::COMMUNICATION,
                    std::string("Reached the ") + limit_name + " limit but failed to stop the lift.");

      break;
    }

    // The lift is heading away from the limit it watches if the limit it started from becomes active
    const bool start_limit_active = start_limit.load(std::memory_order_relaxed);
    if (start_limit_active && !start_limit_was_active)
      return stop_and_fail(LiftError::SENSOR,
                           "The lift moved toward the other limit. Check the motor direction and the sensor wiring.");
    start_limit_was_active = start_limit_active;

    if (check_cancel())
    {
      if (!stop())
        return fail(LiftError::COMMUNICATION, "Canceled. Failed to stop the lift.");

      out_error = LiftError::CANCELED;
      out_message = "Canceled.";
      return LiftStatus::CANCELED;
    }

    const auto now = std::chrono::steady_clock::now();

    if (now - last_drive_check >= std::chrono::milliseconds(MOVE_DRIVE_CHECK_INTERVAL_MS))
    {
      last_drive_check = now;

      uint16_t status = 0;
      bool read_ok = false;
      {
        std::unique_lock lock(mutex_);
        read_ok = read_u16(reg::STATUS_WORD, status, "read status word") &&
                  read_u32(reg::ACTUAL_POSITION, position, "read actual position");
      }

      // The limit sensors stop the lift only through the bus, so a lost drive ends the move
      if (!read_ok && ++drive_read_failures >= DRIVE_READ_FAILURES_UNTIL_LOST)
        return stop_and_fail(LiftError::COMMUNICATION, "Lost communication with the drive during the move.");

      if (read_ok)
      {
        drive_read_failures = 0;
        last_status_word_.store(status, std::memory_order_relaxed);
        last_position_.store(static_cast<int32_t>(position), std::memory_order_relaxed);

        if (status & status_bits::FAULT)
          return fail(LiftError::ALARM, read_alarm());

        if ((status & drive_state::MASK) != drive_state::OPERATION_ENABLED)
          return fail(LiftError::NOT_READY, describe_stop(status));

        // The bit may still be left from before the trigger, so the position is checked too
        const int64_t remaining = std::abs(travel_end - static_cast<int64_t>(static_cast<int32_t>(position)));
        if ((status & status_bits::TARGET_REACHED) &&
            remaining <= std::llround(TRAVEL_END_WINDOW_REVOLUTIONS * unit::ENCODER_RESOLUTION))
        {
          char message[160];
          std::snprintf(message, sizeof(message), "Travelled %.1f rev without reaching the %s limit.",
                        max_travel_revolutions_, limit_name);
          return stop_and_fail(LiftError::TRAVEL, message);
        }
      }
    }

    if (now - started > std::chrono::duration<double>(timeout_s))
      return stop_and_fail(LiftError::TIMEOUT, std::string("The ") + limit_name + " limit was not reached in time.");

    rclcpp::sleep_for(std::chrono::milliseconds(MOVE_POLL_INTERVAL_MS));
  }

  if (!stopped)
  {
    out_error = LiftError::CANCELED;
    out_message = "The node is shutting down.";
    return LiftStatus::CANCELED;
  }

  // Logged to check that max_travel_revolutions covers the stroke
  {
    std::unique_lock lock(mutex_);
    read_u32(reg::ACTUAL_POSITION, position, "read actual position");
  }

  const double travelled =
      std::abs(static_cast<double>(static_cast<int32_t>(position)) - start_position) / unit::ENCODER_RESOLUTION;
  RCLCPP_INFO(this->get_logger(), "Reached the %s limit. Travel: %.2f rev, Position: %d inc", limit_name, travelled,
              static_cast<int32_t>(position));

  return LiftStatus::SUCCESS;
}

rclcpp_action::GoalResponse R600LiftDriver::handle_lift_goal([[maybe_unused]] const rclcpp_action::GoalUUID& uuid,
                                                             std::shared_ptr<const ControlLiftAction::Goal> goal)
{
  if (goal->command != ControlLiftAction::Goal::UP && goal->command != ControlLiftAction::Goal::DOWN)
  {
    RCLCPP_WARN(this->get_logger(), "Rejected lift command. %u is not UP (1) or DOWN (2).", goal->command);
    return rclcpp_action::GoalResponse::REJECT;
  }

  RCLCPP_INFO(this->get_logger(), "Received lift command. Command: %s",
              goal->command == ControlLiftAction::Goal::UP ? "UP" : "DOWN");

  if (shutdown_requested_.load(std::memory_order_relaxed))
  {
    RCLCPP_WARN(this->get_logger(), "Rejected lift command. The node is shutting down.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  bool expected = false;
  if (!is_running_.compare_exchange_strong(expected, true, std::memory_order_acq_rel))
  {
    RCLCPP_WARN(this->get_logger(), "Rejected lift command. Another command is currently running.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse R600LiftDriver::handle_lift_cancel(
    [[maybe_unused]] const std::shared_ptr<rclcpp_action::ServerGoalHandle<ControlLiftAction>> goal_handle)
{
  RCLCPP_INFO(this->get_logger(), "Received request to cancel lift command.");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void R600LiftDriver::handle_lift_accepted(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ControlLiftAction>> goal_handle)
{
  try
  {
    launch_worker([this, goal_handle]() { execute_lift(goal_handle); });
  }
  catch (const std::system_error& e)
  {
    is_running_.store(false, std::memory_order_relaxed);
    RCLCPP_ERROR(this->get_logger(), "Failed to launch lift worker thread: %s", e.what());

    auto result = std::make_shared<ControlLiftAction::Result>();
    result->success = false;
    result->error = LiftError::COMMUNICATION;
    result->message = std::string("Failed to launch lift worker thread: ") + e.what();
    goal_handle->abort(result);
  }
}

void R600LiftDriver::execute_lift(const std::shared_ptr<rclcpp_action::ServerGoalHandle<ControlLiftAction>> goal_handle)
{
  auto clear_running_on_exit =
      std::shared_ptr<void>(nullptr, [this](void*) { is_running_.store(false, std::memory_order_relaxed); });

  auto result = std::make_shared<ControlLiftAction::Result>();
  result->success = false;
  result->error = LiftError::NONE;

  auto check_cancel = [this, goal_handle]() {
    return goal_handle->is_canceling() || shutdown_requested_.load(std::memory_order_relaxed);
  };

  const bool up = goal_handle->get_goal()->command == ControlLiftAction::Goal::UP;
  const auto status = move_lift(up, check_cancel, result->error, result->message);

  if (status == LiftStatus::CANCELED && !goal_handle->is_canceling())
  {
    result->message = "The node is shutting down.";
    RCLCPP_WARN(this->get_logger(), "Lift command dropped. %s", result->message.c_str());

    if (rclcpp::ok())
      goal_handle->abort(result);

    return;
  }

  if (status == LiftStatus::CANCELED)
  {
    RCLCPP_INFO(this->get_logger(), "Lift command canceled.");
    goal_handle->canceled(result);
    return;
  }

  if (status == LiftStatus::SUCCESS && goal_handle->is_canceling())
    RCLCPP_INFO(this->get_logger(), "The cancel arrived too late to stop the move.");

  if (status == LiftStatus::FAILED)
    RCLCPP_ERROR(this->get_logger(), "Lift command failed: %s", result->message.c_str());

  result->success = status == LiftStatus::SUCCESS;
  goal_handle->succeed(result);
}

void R600LiftDriver::clear_alarm([[maybe_unused]] const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                 std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (shutdown_requested_.load(std::memory_order_relaxed))
  {
    response->success = false;
    response->message = "The node is shutting down.";
    return;
  }

  if (estop_.load(std::memory_order_relaxed))
  {
    response->success = false;
    response->message = "The emergency stop is pressed.";
    return;
  }

  bool expected = false;
  if (!is_running_.compare_exchange_strong(expected, true, std::memory_order_acq_rel))
  {
    response->success = false;
    response->message = "Another command is currently running.";
    return;
  }

  auto clear_running_on_exit =
      std::shared_ptr<void>(nullptr, [this](void*) { is_running_.store(false, std::memory_order_relaxed); });

  std::unique_lock lock(mutex_);

  std::string message;
  if (enable_servo(message) != LiftError::NONE)
  {
    release_servo();

    RCLCPP_WARN(this->get_logger(), "Failed to clear the alarm: %s", message.c_str());
    response->success = false;
    response->message = message;
    return;
  }

  // Coming on proves the drive is clear, and the lift then goes back on the brake until the next command
  if (!release_servo())
  {
    response->success = false;
    response->message = "Cleared the alarm but failed to switch the servo off.";
    RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Cleared the alarm.");

  response->success = true;
  response->message = "Cleared the alarm.";
}

void R600LiftDriver::poll_status()
{
  if (shutdown_requested_.load(std::memory_order_relaxed))
    return;

  const uint8_t motion = motion_.load(std::memory_order_relaxed);

  // While the lift moves, the move reads the drive itself
  if (motion == LiftFeedbackMsg::STOPPED)
  {
    std::unique_lock lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock())
      return;

    uint16_t status_word = 0, error_state = 0, extended_error = 0, overload_level = 0;
    uint32_t position = 0;

    if (!read_u16(reg::STATUS_WORD, status_word, "read status word") ||
        !read_u16(reg::ERROR_STATE, error_state, "read error state") ||
        !read_u16(reg::EXTENDED_ERROR, extended_error, "read extended error") ||
        !read_u32(reg::ACTUAL_POSITION, position, "read actual position") ||
        !read_u16(reg::MOTOR_OVERLOAD_LEVEL, overload_level, "read overload level"))
    {
      if (++modbus_read_failures_ >= MODBUS_FATAL_FAILURES)
      {
        RCLCPP_FATAL(this->get_logger(), "The drive did not answer %d polls in a row. Shutting down.",
                     MODBUS_FATAL_FAILURES);
        lock.unlock();
        rclcpp::shutdown();
      }

      return;
    }

    modbus_read_failures_ = 0;

    const uint16_t previous_status = last_status_word_.exchange(status_word, std::memory_order_relaxed);
    const uint16_t previous_error = last_error_state_;

    last_position_.store(static_cast<int32_t>(position), std::memory_order_relaxed);
    last_error_state_ = error_state;
    last_extended_error_ = extended_error;
    last_overload_level_ = overload_level;

    if (status_word != previous_status)
      RCLCPP_DEBUG(this->get_logger(), "Status word changed. From: 0x%04X, To: 0x%04X, Position: %d inc",
                   previous_status, status_word, static_cast<int32_t>(position));

    if (error_state != previous_error)
    {
      if (error_state != 0)
        RCLCPP_ERROR(
            this->get_logger(), "Drive alarm raised (%s). Error: 0x%04X, Extended error: 0x%04X, Status: 0x%04X",
            alarm_bits::describe(error_state, extended_error).c_str(), error_state, extended_error, status_word);
      else
        RCLCPP_INFO(this->get_logger(), "Drive alarm cleared. Status: 0x%04X", status_word);
    }
  }

  if (rp_lift_->trylock())
  {
    const uint16_t status_word = last_status_word_.load(std::memory_order_relaxed);

    rp_lift_->msg_.stamp = this->now();
    rp_lift_->msg_.motion = motion;
    rp_lift_->msg_.lower_limit = lower_limit_.load(std::memory_order_relaxed);
    rp_lift_->msg_.upper_limit = upper_limit_.load(std::memory_order_relaxed);
    rp_lift_->msg_.loaded = loaded_.load(std::memory_order_relaxed);
    rp_lift_->msg_.estop = estop_.load(std::memory_order_relaxed);
    rp_lift_->msg_.operation_enabled = (status_word & status_bits::OPERATION_ENABLED) != 0;
    rp_lift_->msg_.fault = (status_word & status_bits::FAULT) != 0;
    rp_lift_->msg_.error = last_error_state_;
    rp_lift_->msg_.extended_error = last_extended_error_;
    rp_lift_->msg_.position = last_position_.load(std::memory_order_relaxed);
    rp_lift_->msg_.overload_level = static_cast<uint8_t>(last_overload_level_);
    rp_lift_->unlockAndPublish();
  }
}

void R600LiftDriver::poll_gpio()
{
  int lower = 0, upper = 0, load_1 = 0, load_2 = 0;

  try
  {
    lower = lower_line_.get_value();
    upper = upper_line_.get_value();
    load_1 = load_line_1_.get_value();
    load_2 = load_line_2_.get_value();
  }
  catch (const std::exception& e)
  {
    if (++gpio_read_failures_ >= GPIO_FAILURES_UNTIL_LOST && gpio_ok_.exchange(false, std::memory_order_relaxed))
      RCLCPP_ERROR(this->get_logger(), "Failed to read GPIO chip [%s]: %s", GPIO_CHIP_LABEL, e.what());

    return;
  }

  gpio_read_failures_ = 0;
  if (!gpio_ok_.exchange(true, std::memory_order_relaxed))
    RCLCPP_INFO(this->get_logger(), "GPIO sensors restored.");

  debounce_input(lower != 0, lower_debounce_count_, lower_limit_, "Lower limit active.", "Lower limit released.");
  debounce_input(upper != 0, upper_debounce_count_, upper_limit_, "Upper limit active.", "Upper limit released.");
  debounce_input(load_1 != 0 || load_2 != 0, load_debounce_count_, loaded_, "Load detected.", "Load removed.");

  // The OR hides a failed sensor, so a lasting mismatch is reported
  if (load_1 != load_2)
  {
    if (!load_mismatch_reported_ && ++load_mismatch_samples_ >= LOAD_SENSOR_MISMATCH_MS / GPIO_POLL_INTERVAL_MS)
    {
      load_mismatch_reported_ = true;
      RCLCPP_WARN(this->get_logger(), "Load sensors disagree, so one of them may be faulty. GPIO %u: %s, GPIO %u: %s",
                  LOAD_SENSOR_1_LINE, load_1 != 0 ? "detected" : "none", LOAD_SENSOR_2_LINE,
                  load_2 != 0 ? "detected" : "none");
    }
  }
  else
  {
    load_mismatch_samples_ = 0;

    if (load_mismatch_reported_)
    {
      load_mismatch_reported_ = false;
      RCLCPP_INFO(this->get_logger(), "Load sensor mismatch cleared.");
    }
  }
}

void R600LiftDriver::debounce_input(bool raw, int& count, std::atomic<bool>& state, const char* on_message,
                                    const char* off_message)
{
  if (raw == state.load(std::memory_order_relaxed))
  {
    count = 0;
    return;
  }

  if (++count < GPIO_DEBOUNCE_SAMPLES)
    return;

  count = 0;
  state.store(raw, std::memory_order_relaxed);
  RCLCPP_INFO(this->get_logger(), "%s", raw ? on_message : off_message);
}

bool R600LiftDriver::stop_motion()
{
  uint16_t status = 0;
  if (write_u16(reg::CONTROL_WORD, control_word::SHUTDOWN, "stop the lift") &&
      wait_for_state([](uint16_t state) { return !(state & status_bits::OPERATION_ENABLED); },
                     std::chrono::milliseconds(RELEASE_TIMEOUT_MS), status))
    return true;

  return release_servo();
}

std::string R600LiftDriver::read_alarm()
{
  std::unique_lock lock(mutex_);

  uint16_t error = 0, extended_error = 0;
  read_u16(reg::ERROR_STATE, error, "read error state");
  read_u16(reg::EXTENDED_ERROR, extended_error, "read extended error");

  return alarm_bits::describe(error, extended_error);
}

std::string R600LiftDriver::describe_stop(uint16_t status) const
{
  char message[96];

  if (!(status & status_bits::QUICK_STOP))
    std::snprintf(message, sizeof(message), "The drive went into quick stop. Status: 0x%04X", status);
  else
    std::snprintf(message, sizeof(message), "The servo switched off unexpectedly. Status: 0x%04X", status);

  return message;
}

uint8_t R600LiftDriver::enable_servo(std::string& out_message)
{
  uint16_t status = 0;

  auto with_status = [&status](const char* text) {
    char message[96];
    std::snprintf(message, sizeof(message), "%s Status: 0x%04X", text, status);
    return std::string(message);
  };

  auto wait_until = [this, &status](const std::function<bool(uint16_t)>& reached) {
    return wait_for_state(reached, std::chrono::milliseconds(ENABLE_TIMEOUT_MS), status);
  };

  if (!read_u16(reg::STATUS_WORD, status, "read status word"))
  {
    out_message = "Failed to read the drive state.";
    return LiftError::COMMUNICATION;
  }

  if ((status & drive_state::MASK) == drive_state::OPERATION_ENABLED)
    return LiftError::NONE;

  if (status & status_bits::FAULT)
  {
    // A reset needs a rising edge on bit 7, so the bit is lowered first
    if (!write_u16(reg::CONTROL_WORD, control_word::SHUTDOWN, "lower the reset bit") ||
        !write_u16(reg::CONTROL_WORD, control_word::FAULT_RESET, "reset fault"))
    {
      out_message = "Failed to reset the fault.";
      return LiftError::COMMUNICATION;
    }

    if (!wait_until([](uint16_t state) { return !(state & status_bits::FAULT); }))
    {
      uint16_t error_state = 0, extended_error = 0;
      read_u16(reg::ERROR_STATE, error_state, "read error state");
      read_u16(reg::EXTENDED_ERROR, extended_error, "read extended error");

      out_message = "Alarm still active: " + alarm_bits::describe(error_state, extended_error);
      return LiftError::ALARM;
    }
  }

  if (!write_u16_verified(reg::OPERATION_MODE, operation_mode::POSITION, "select position mode"))
  {
    out_message = "Failed to select position mode.";
    return LiftError::COMMUNICATION;
  }

  // A quick stop ignores 0x06 and only leaves through disable voltage
  if ((status & drive_state::MASK) == drive_state::QUICK_STOP_ACTIVE)
  {
    if (!write_u16(reg::CONTROL_WORD, control_word::DISABLE_VOLTAGE, "leave the quick stop"))
    {
      out_message = "Failed to leave the quick stop.";
      return LiftError::COMMUNICATION;
    }

    if (!wait_until([](uint16_t state) {
          return (state & drive_state::SWITCH_ON_DISABLED_MASK) == drive_state::SWITCH_ON_DISABLED;
        }))
    {
      out_message = with_status("The drive did not leave the quick stop.");
      return LiftError::NOT_READY;
    }
  }

  // 0x06 makes the drive ready, and only then does 0x0F switch it on
  if (!write_u16(reg::CONTROL_WORD, control_word::SHUTDOWN, "ready the servo"))
  {
    out_message = "Failed to make the servo ready.";
    return LiftError::COMMUNICATION;
  }

  if (!wait_until([](uint16_t state) { return (state & drive_state::MASK) == drive_state::READY_TO_SWITCH_ON; }))
  {
    out_message = with_status("The servo did not become ready.");
    return LiftError::NOT_READY;
  }

  if (!write_u16(reg::CONTROL_WORD, control_word::ENABLE, "enable servo"))
  {
    out_message = "Failed to enable the servo.";
    return LiftError::COMMUNICATION;
  }

  if (!wait_until([](uint16_t state) { return (state & drive_state::MASK) == drive_state::OPERATION_ENABLED; }))
  {
    out_message = with_status("The servo did not switch on.");
    return LiftError::NOT_READY;
  }

  // The drive may still hold the target of a move that a stop cut short
  if (!hold_current_position())
  {
    out_message = "Failed to hold the current position.";
    return LiftError::COMMUNICATION;
  }

  return LiftError::NONE;
}

double R600LiftDriver::expected_travel_time(int64_t distance) const
{
  const double d = std::abs(static_cast<double>(distance));
  const double speed = lift_speed_ * unit::ENCODER_RESOLUTION / 60.0;         // inc per second
  const double accel = lift_acceleration_ * unit::ENCODER_RESOLUTION / 60.0;  // inc per second squared

  if (speed <= 0.0 || accel <= 0.0)
    return 0.0;

  // A short move never reaches the profile speed, so it is two ramps and no cruise
  const double ramp_distance = speed * speed / accel;
  return d <= ramp_distance ? 2.0 * std::sqrt(d / accel) : d / speed + speed / accel;
}

bool R600LiftDriver::release_servo()
{
  uint16_t status = 0;

  if (!read_u16(reg::STATUS_WORD, status, "read status word"))
    return false;

  // Already off, which covers a fault as well
  if (!(status & status_bits::OPERATION_ENABLED))
    return true;

  // A quick stop that holds the shaft ignores 0x06 and only lets go through disable voltage
  const uint16_t command = (status & drive_state::MASK) == drive_state::QUICK_STOP_ACTIVE ?
                               control_word::DISABLE_VOLTAGE :
                               control_word::SHUTDOWN;

  if (!write_u16(reg::CONTROL_WORD, command, "release the servo"))
    return false;

  if (!wait_for_state([](uint16_t state) { return !(state & status_bits::OPERATION_ENABLED); },
                      std::chrono::milliseconds(RELEASE_TIMEOUT_MS), status))
  {
    RCLCPP_ERROR(this->get_logger(), "The servo did not switch off. Status: 0x%04X", status);
    return false;
  }

  return true;
}

bool R600LiftDriver::wait_for_state(const std::function<bool(uint16_t)>& reached, std::chrono::milliseconds timeout,
                                    uint16_t& status)
{
  const auto requested = std::chrono::steady_clock::now();

  while (std::chrono::steady_clock::now() - requested < timeout)
  {
    if (read_u16(reg::STATUS_WORD, status, "read status word") && reached(status))
      return true;

    rclcpp::sleep_for(std::chrono::milliseconds(MODBUS_COMMAND_DELAY_MS));
  }

  return false;
}

bool R600LiftDriver::hold_current_position()
{
  uint32_t position = 0;

  if (!read_u32(reg::ACTUAL_POSITION, position, "read actual position") ||
      !write_u32(reg::TARGET_POSITION, position, "aim at the current position") ||
      !write_u16(reg::CONTROL_WORD, control_word::ABSOLUTE_ARMED, "arm the hold") ||
      !write_u16(reg::CONTROL_WORD, control_word::ABSOLUTE_TRIGGER, "hold the position") ||
      !write_u16(reg::CONTROL_WORD, control_word::ABSOLUTE_ARMED, "finish the setpoint handshake"))
    return false;

  rclcpp::sleep_for(std::chrono::milliseconds(SERVO_SETTLE_MS));
  return true;
}

void R600LiftDriver::launch_worker(std::function<void()> fn)
{
  std::unique_lock lock(worker_mutex_);

  if (worker_thread_.joinable())
    worker_thread_.join();

  worker_thread_ = std::thread(std::move(fn));
}

bool R600LiftDriver::read_u16(int addr, uint16_t& out, const char* desc)
{
  uint16_t value = 0;

  for (int attempt = 1; attempt <= MODBUS_ATTEMPTS; ++attempt)
  {
    if (modbus_read_registers(ctx_, addr, 1, &value) != -1)
    {
      out = value;
      return true;
    }

    modbus_flush(ctx_);
    rclcpp::sleep_for(std::chrono::milliseconds(MODBUS_COMMAND_DELAY_MS));
  }

  RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Failed to %s [0x%04X]: %s", desc, addr,
                        modbus_strerror(errno));
  return false;
}

bool R600LiftDriver::read_u32(int addr, uint32_t& out, const char* desc)
{
  uint16_t values[2] = { 0, 0 };

  for (int attempt = 1; attempt <= MODBUS_ATTEMPTS; ++attempt)
  {
    if (modbus_read_registers(ctx_, addr, 2, values) != -1)
    {
      out = (static_cast<uint32_t>(values[1]) << 16) | static_cast<uint32_t>(values[0]);
      return true;
    }

    modbus_flush(ctx_);
    rclcpp::sleep_for(std::chrono::milliseconds(MODBUS_COMMAND_DELAY_MS));
  }

  RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Failed to %s [0x%04X]: %s", desc, addr,
                        modbus_strerror(errno));
  return false;
}

bool R600LiftDriver::write_u16(int addr, uint16_t value, const char* desc)
{
  rclcpp::sleep_for(std::chrono::milliseconds(MODBUS_COMMAND_DELAY_MS));

  for (int attempt = 1; attempt <= MODBUS_ATTEMPTS; ++attempt)
  {
    if (modbus_write_register(ctx_, addr, value) != -1)
    {
      rclcpp::sleep_for(std::chrono::milliseconds(MODBUS_COMMAND_DELAY_MS));
      return true;
    }

    modbus_flush(ctx_);
    rclcpp::sleep_for(std::chrono::milliseconds(MODBUS_COMMAND_DELAY_MS));
  }

  RCLCPP_ERROR(this->get_logger(), "Failed to %s [0x%04X]: %s", desc, addr, modbus_strerror(errno));
  return false;
}

bool R600LiftDriver::write_u32(int addr, uint32_t value, const char* desc)
{
  rclcpp::sleep_for(std::chrono::milliseconds(MODBUS_COMMAND_DELAY_MS));

  uint16_t values[2] = { static_cast<uint16_t>(value & 0xFFFF), static_cast<uint16_t>(value >> 16) };

  for (int attempt = 1; attempt <= MODBUS_ATTEMPTS; ++attempt)
  {
    if (modbus_write_registers(ctx_, addr, 2, values) != -1)
    {
      rclcpp::sleep_for(std::chrono::milliseconds(MODBUS_COMMAND_DELAY_MS));
      return true;
    }

    modbus_flush(ctx_);
    rclcpp::sleep_for(std::chrono::milliseconds(MODBUS_COMMAND_DELAY_MS));
  }

  RCLCPP_ERROR(this->get_logger(), "Failed to %s [0x%04X]: %s", desc, addr, modbus_strerror(errno));
  return false;
}

bool R600LiftDriver::write_u16_verified(int addr, uint16_t value, const char* desc)
{
  if (!write_u16(addr, value, desc))
    return false;

  uint16_t read_back = 0;
  if (!read_u16(addr, read_back, desc))
    return false;

  if (read_back != value)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to %s [0x%04X]: wrote 0x%04X, read back 0x%04X", desc, addr, value,
                 read_back);
    return false;
  }

  return true;
}

bool R600LiftDriver::write_u32_verified(int addr, uint32_t value, const char* desc)
{
  if (!write_u32(addr, value, desc))
    return false;

  uint32_t read_back = 0;
  if (!read_u32(addr, read_back, desc))
    return false;

  if (read_back != value)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to %s [0x%04X]: wrote 0x%08X, read back 0x%08X", desc, addr, value,
                 read_back);
    return false;
  }

  return true;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<R600LiftDriver>("r600_lift_driver_node");
  auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();

  executor->add_node(node);
  executor->spin();

  rclcpp::shutdown();
  return 0;
}
