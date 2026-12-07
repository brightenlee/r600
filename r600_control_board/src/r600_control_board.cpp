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

#include "r600_control_board/r600_control_board.hpp"

constexpr uint8_t HEADER_1 = 0xFE;
constexpr uint8_t HEADER_2 = 0xFF;
constexpr uint8_t RESP_HEADER_1 = 0xFC;
constexpr uint8_t RESP_HEADER_2 = 0xFD;

constexpr uint8_t CMD_LED = 0x01;
constexpr uint8_t CMD_CHARGING = 0x05;
constexpr uint8_t CMD_BMS_STATUS = 0x07;
constexpr uint8_t CMD_BMS_CELL = 0x08;
constexpr uint8_t CMD_CONTROL_BOARD = 0x09;

constexpr uint8_t BMS_RESP_HEADER_1 = 0x7F;
constexpr uint8_t BMS_RESP_HEADER_2 = 0x10;
constexpr uint8_t BMS_VERSION = 0x02;
constexpr uint8_t BMS_STATUS_LEN = 0x1B;
constexpr uint8_t BMS_STATUS_FUNC = 0x11;
constexpr uint8_t BMS_CELL_LEN = 0x3B;
constexpr uint8_t BMS_CELL_FUNC = 0x12;

constexpr int RESPONSE_TIMEOUT_MS = 50;
constexpr int TIMER_PERIOD_MS = 200;
constexpr int PENDING_WAIT_TIMEOUT = 2;
constexpr size_t MAX_PENDING_COMMANDS = 8;
constexpr size_t MAX_COMMANDS_PER_TICK = 1;

constexpr size_t SHORT_FRAME_SIZE = 9;
constexpr size_t CONTROL_BOARD_RESP_SIZE = 28;
constexpr size_t BMS_STATUS_RESP_SIZE = 27;
constexpr size_t BMS_CELL_RESP_SIZE = 59;
constexpr size_t NUM_BATTERY_CELLS = 16;

R600ControlBoard::R600ControlBoard(const std::string& node) : Node(node)
{
  this->declare_parameter<std::string>("port", "/dev/ttyS0");
  this->declare_parameter<bool>("use_internal_led_control", false);

  this->get_parameter("port", port_);
  this->get_parameter("use_internal_led_control", use_internal_led_control_);

  RCLCPP_INFO(this->get_logger(), "LED control mode: %s", use_internal_led_control_ ? "internal" : "external");

  timer_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  service_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = service_callback_group_;

  srv_set_charging_ = this->create_service<ChargingService>(
      "control_board/set_charging",
      std::bind(&R600ControlBoard::set_charging, this, std::placeholders::_1, std::placeholders::_2),
      rclcpp::ServicesQoS(), service_callback_group_);

  if (use_internal_led_control_)
    sub_robot_feedback_ = this->create_subscription<RobotFeedbackMsg>(
        "robot/feedback", rclcpp::QoS(10),
        std::bind(&R600ControlBoard::robot_feedback_callback, this, std::placeholders::_1), sub_options);
  else
    srv_set_led_ = this->create_service<LEDService>(
        "control_board/set_led",
        std::bind(&R600ControlBoard::set_led, this, std::placeholders::_1, std::placeholders::_2),
        rclcpp::ServicesQoS(), service_callback_group_);

  pub_battery_ = this->create_publisher<BatteryFeedbackMsg>("battery/feedback", 10);
  pub_control_board_ = this->create_publisher<ControlBoardFeedbackMsg>("control_board/feedback", 10);
  pub_fault_reset_ = this->create_publisher<std_msgs::msg::Empty>("robot/fault_reset", 1);

  rp_battery_ = std::make_shared<realtime_tools::RealtimePublisher<BatteryFeedbackMsg>>(pub_battery_);
  rp_control_board_ = std::make_shared<realtime_tools::RealtimePublisher<ControlBoardFeedbackMsg>>(pub_control_board_);

  rp_battery_->msg_.cell_voltage.resize(NUM_BATTERY_CELLS, 0.0);

  if (!ensure_serial_open())
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to open serial port [%s] at startup. Will retry on first transaction.",
                 port_.c_str());
  }

  rclcpp::sleep_for(std::chrono::milliseconds(100));

  timer_ = this->create_wall_timer(std::chrono::milliseconds(TIMER_PERIOD_MS),
                                   std::bind(&R600ControlBoard::timer_callback, this), timer_callback_group_);
}

R600ControlBoard::~R600ControlBoard()
{
  shutting_down_.store(true, std::memory_order_release);

  if (timer_)
    timer_->cancel();

  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    while (!pending_commands_.empty())
    {
      auto& cmd = pending_commands_.front();

      if (cmd.result)
        cmd.result->set_value(false);

      pending_commands_.pop();
    }
  }

  {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    try
    {
      if (serial_.IsOpen())
        serial_.Close();
    }
    catch (...)
    {
    }
  }
}

void R600ControlBoard::robot_feedback_callback(const RobotFeedbackMsg::ConstSharedPtr& msg)
{
  bool estop_actived =
      std::any_of(msg->estop_switch.begin(), msg->estop_switch.end(), [](bool estop) { return estop; });
  bool motor_error =
      std::any_of(msg->error_code.begin(), msg->error_code.end(), [](uint16_t error_code) { return error_code != 0; });
  bool motor_disabled = std::any_of(msg->motor_enabled.begin(), msg->motor_enabled.end(),
                                    [](bool motor_enabled) { return !motor_enabled; });

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_error_ = motor_error || motor_disabled;
    latest_estop_ = estop_actived;
  }

  update_led_state();
}

void R600ControlBoard::set_charging(const std::shared_ptr<ChargingService::Request> req,
                                    std::shared_ptr<ChargingService::Response> resp)
{
  PendingCommand cmd;
  cmd.type = PendingCommand::Type::CHARGING;
  cmd.charging_enable = req->charging;
  cmd.result = std::make_shared<std::promise<bool>>();
  auto future = cmd.result->get_future();
  enqueue_command(std::move(cmd));

  const auto status = future.wait_for(std::chrono::seconds(PENDING_WAIT_TIMEOUT));
  const bool success = (status == std::future_status::ready) && future.get();

  if (success)
  {
    resp->success = true;
    resp->message = std::string("Succeeded to set charging (") + (req->charging ? "enabled" : "disabled") + ").";
    RCLCPP_INFO(this->get_logger(), "%s", resp->message.c_str());
  }
  else
  {
    resp->success = false;
    resp->message = (status == std::future_status::ready) ? "Failed to set charging. No/invalid response." :
                                                            "Failed to set charging. Timeout.";
    RCLCPP_WARN(this->get_logger(), "%s", resp->message.c_str());
  }
}

void R600ControlBoard::set_led(const std::shared_ptr<LEDService::Request> req,
                               std::shared_ptr<LEDService::Response> resp)
{
  if (req->color > 7 || (req->mode != 1 && req->mode != 2 && req->mode != 4 && req->mode != 8))
  {
    resp->success = false;
    resp->message = "Invalid LED color or mode.";
    RCLCPP_WARN(this->get_logger(), "%s", resp->message.c_str());
    return;
  }

  PendingCommand cmd;
  cmd.type = PendingCommand::Type::LED;
  cmd.led.mode = req->mode;
  cmd.led.color = req->color;
  cmd.result = std::make_shared<std::promise<bool>>();
  auto future = cmd.result->get_future();
  enqueue_command(std::move(cmd));

  const auto status = future.wait_for(std::chrono::seconds(PENDING_WAIT_TIMEOUT));
  const bool success = (status == std::future_status::ready) && future.get();

  resp->success = success;
  resp->message = success ? "Succeeded to set LED." :
                            (status == std::future_status::ready ? "Failed to set LED. No/invalid response." :
                                                                   "Failed to set LED. Timeout.");
}

bool R600ControlBoard::send_led_command(const LedCommand& command)
{
  std::lock_guard<std::mutex> lock(serial_mutex_);

  uint16_t time = 0;
  switch (command.mode)
  {
    case LEDService::Request::BLINK:
      time = 1000;
      break;
    case LEDService::Request::DIMMING:
      time = 3000;
      break;
    default:
      time = 0;
      break;
  }

  LibSerial::DataBuffer resp_buffer;
  return exchange_short_command(CMD_LED, static_cast<uint8_t>(0xF0 + command.mode), command.color,
                                static_cast<uint8_t>(time >> 8), static_cast<uint8_t>(time), resp_buffer, CMD_LED,
                                "Set LED");
}

void R600ControlBoard::get_control_board_feedback()
{
  LibSerial::DataBuffer recv_buffer(CONTROL_BOARD_RESP_SIZE, 0);

  // Request control board feedback
  {
    std::lock_guard<std::mutex> lock(serial_mutex_);

    if (!ensure_serial_open())
      return;

    LibSerial::DataBuffer send_buffer = { HEADER_1, HEADER_2, CMD_CONTROL_BOARD, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xF7 };
    wait_for_gap();
    try
    {
      serial_.Write(send_buffer);
      serial_.DrainWriteBuffer();
      serial_.Read(recv_buffer, CONTROL_BOARD_RESP_SIZE, RESPONSE_TIMEOUT_MS);
      mark_tx();
    }
    catch (const LibSerial::ReadTimeout& e)
    {
      mark_tx();
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Control board read timeout: %s", e.what());

      if (serial_.IsOpen())
        serial_.FlushIOBuffers();
      return;
    }
    catch (const std::exception& e)
    {
      mark_tx();
      RCLCPP_WARN(this->get_logger(), "Control board serial error: %s", e.what());
      try
      {
        if (serial_.IsOpen())
          serial_.Close();
      }
      catch (...)
      {
      }
      return;
    }

    if (!(recv_buffer[0] == RESP_HEADER_1 && recv_buffer[1] == RESP_HEADER_2 && recv_buffer[2] == CMD_CONTROL_BOARD))
    {
      if (serial_.IsOpen())
        serial_.FlushIOBuffers();
      return;
    }
  }

  const uint16_t calc_checksum = compute_checksum(recv_buffer, 2, 26);
  const uint16_t recv_checksum =
      static_cast<uint16_t>((static_cast<uint16_t>(recv_buffer[26]) << 8) | static_cast<uint16_t>(recv_buffer[27]));
  if (calc_checksum != recv_checksum)
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "Control board status checksum mismatch: calc=0x%04X recv=0x%04X",
                         static_cast<unsigned>(calc_checksum), static_cast<unsigned>(recv_checksum));
    return;
  }

  ControlBoardFeedbackMsg local_msg;
  local_msg.stamp = this->now();
  local_msg.estop_switch = static_cast<bool>(recv_buffer[9]);
  local_msg.button_pressed[0] = static_cast<bool>(recv_buffer[4]);
  local_msg.button_pressed[1] = static_cast<bool>(recv_buffer[6]);
  const std::bitset<8> power_control_state(recv_buffer[11]);
  local_msg.power_converter_activated[0] = power_control_state[0];
  local_msg.power_converter_activated[1] = power_control_state[1];
  local_msg.power_converter_activated[2] = power_control_state[2];
  local_msg.power_relay_activated[0] = power_control_state[3];
  local_msg.power_relay_activated[1] = power_control_state[4];
  local_msg.mode = static_cast<bool>(recv_buffer[21]);

  // Publish a fault reset once on the RESET button rising edge
  const bool reset_button = local_msg.button_pressed[1];
  if (reset_button && !prev_reset_button_)
    pub_fault_reset_->publish(std_msgs::msg::Empty());
  prev_reset_button_ = reset_button;

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_control_board_snapshot_ = local_msg;
  }

  if (rp_control_board_->trylock())
  {
    rp_control_board_->msg_ = local_msg;
    rp_control_board_->unlockAndPublish();
  }
}

void R600ControlBoard::get_battery_feedback()
{
  LibSerial::DataBuffer status_buffer(BMS_STATUS_RESP_SIZE, 0);
  LibSerial::DataBuffer cell_buffer(BMS_CELL_RESP_SIZE, 0);

  {
    std::lock_guard<std::mutex> lock(serial_mutex_);

    if (!ensure_serial_open())
      return;

    auto serial_error = [&](const char* msg, const char* what) {
      mark_tx();
      RCLCPP_WARN(this->get_logger(), "%s: %s", msg, what);
      try
      {
        if (serial_.IsOpen())
          serial_.Close();
      }
      catch (...)
      {
      }
    };

    // Request BMS status
    LibSerial::DataBuffer status_req = { HEADER_1, HEADER_2, CMD_BMS_STATUS, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xF9 };
    wait_for_gap();
    try
    {
      serial_.Write(status_req);
      serial_.DrainWriteBuffer();
      serial_.Read(status_buffer, BMS_STATUS_RESP_SIZE, RESPONSE_TIMEOUT_MS);
      mark_tx();
    }
    catch (const LibSerial::ReadTimeout& e)
    {
      mark_tx();
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "BMS status read timeout: %s", e.what());

      if (serial_.IsOpen())
        serial_.FlushIOBuffers();

      return;
    }
    catch (const std::exception& e)
    {
      serial_error("BMS status serial error", e.what());
      return;
    }

    if (!(status_buffer[0] == BMS_RESP_HEADER_1 && status_buffer[1] == BMS_RESP_HEADER_2 &&
          status_buffer[2] == BMS_VERSION && status_buffer[3] == BMS_STATUS_LEN && status_buffer[4] == BMS_STATUS_FUNC))
    {
      if (serial_.IsOpen())
        serial_.FlushIOBuffers();

      return;
    }

    // Request BMS cell data
    LibSerial::DataBuffer cell_req = { HEADER_1, HEADER_2, CMD_BMS_CELL, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xF8 };
    wait_for_gap();
    try
    {
      serial_.Write(cell_req);
      serial_.DrainWriteBuffer();
      serial_.Read(cell_buffer, BMS_CELL_RESP_SIZE, RESPONSE_TIMEOUT_MS);
      mark_tx();
    }
    catch (const LibSerial::ReadTimeout& e)
    {
      mark_tx();
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "BMS cell read timeout: %s", e.what());

      if (serial_.IsOpen())
        serial_.FlushIOBuffers();

      return;
    }
    catch (const std::exception& e)
    {
      serial_error("BMS cell serial error", e.what());
      return;
    }

    if (!(cell_buffer[0] == BMS_RESP_HEADER_1 && cell_buffer[1] == BMS_RESP_HEADER_2 && cell_buffer[2] == BMS_VERSION &&
          cell_buffer[3] == BMS_CELL_LEN && cell_buffer[4] == BMS_CELL_FUNC))
    {
      if (serial_.IsOpen())
        serial_.FlushIOBuffers();

      return;
    }
  }

  const uint8_t status_calc_checksum =
      static_cast<uint8_t>(compute_checksum(status_buffer, 0, BMS_STATUS_RESP_SIZE - 1));
  const uint8_t status_recv_checksum = status_buffer[BMS_STATUS_RESP_SIZE - 1];
  if (status_calc_checksum != status_recv_checksum)
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "BMS status checksum mismatch: calc=0x%02X recv=0x%02X",
                         static_cast<unsigned>(status_calc_checksum), static_cast<unsigned>(status_recv_checksum));
    return;
  }

  const uint8_t cell_calc_checksum = static_cast<uint8_t>(compute_checksum(cell_buffer, 0, BMS_CELL_RESP_SIZE - 1));
  const uint8_t cell_recv_checksum = cell_buffer[BMS_CELL_RESP_SIZE - 1];
  if (cell_calc_checksum != cell_recv_checksum)
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "BMS cell checksum mismatch: calc=0x%02X recv=0x%02X",
                         static_cast<unsigned>(cell_calc_checksum), static_cast<unsigned>(cell_recv_checksum));
    return;
  }

  // Parse BMS data
  double voltage =
      static_cast<int16_t>((static_cast<uint16_t>(status_buffer[16]) << 8) | static_cast<uint16_t>(status_buffer[15])) /
      100.0;
  double current =
      static_cast<int16_t>((static_cast<uint16_t>(status_buffer[10]) << 8) | static_cast<uint16_t>(status_buffer[9])) /
      10.0;
  double remaining_capacity =
      static_cast<int16_t>((static_cast<uint16_t>(status_buffer[22]) << 8) | static_cast<uint16_t>(status_buffer[21])) /
      10.0;
  double total_capacity =
      static_cast<int16_t>((static_cast<uint16_t>(status_buffer[24]) << 8) | static_cast<uint16_t>(status_buffer[23])) /
      10.0;
  uint16_t cycle_life = (static_cast<uint16_t>(status_buffer[20]) << 8) | static_cast<uint16_t>(status_buffer[19]);

  if (total_capacity <= 0.0)
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Invalid BMS total capacity: %.1f Ah",
                         total_capacity);
    return;
  }

  std::array<double, NUM_BATTERY_CELLS> cell_voltage{};
  for (size_t i = 0; i < NUM_BATTERY_CELLS; ++i)
    cell_voltage[i] = static_cast<int16_t>((static_cast<uint16_t>(cell_buffer[12 + (i * 2 + 1)] << 8)) |
                                           static_cast<uint16_t>(cell_buffer[12 + (i * 2)])) /
                      1000.0;

  BatteryFeedbackMsg local_msg;
  local_msg.cell_voltage.assign(cell_voltage.begin(), cell_voltage.end());

  local_msg.stamp = this->now();
  local_msg.voltage = voltage;
  local_msg.current = current;
  local_msg.remaining_capacity = remaining_capacity;
  local_msg.total_capacity = total_capacity;
  local_msg.cycle_life = cycle_life;
  local_msg.soc =
      static_cast<uint8_t>(std::lround(std::clamp(remaining_capacity / total_capacity * 100.0, 0.0, 100.0)));
  local_msg.charging = (current >= 0.0);

  const std::array<std::bitset<8>, 3> protection_status_flags = { status_buffer[5], status_buffer[6],
                                                                  status_buffer[7] };
  local_msg.protection_status.over_voltage = protection_status_flags[1][6];
  local_msg.protection_status.under_voltage = protection_status_flags[1][7];
  local_msg.protection_status.charging_over_temperature = protection_status_flags[2][2];
  local_msg.protection_status.charging_low_temperature = protection_status_flags[2][4];
  local_msg.protection_status.discharging_over_temperature = protection_status_flags[2][3];
  local_msg.protection_status.discharging_low_temperature = protection_status_flags[2][5];
  local_msg.protection_status.charging_over_current = protection_status_flags[0][1];
  local_msg.protection_status.discharging_over_current = protection_status_flags[0][5];
  local_msg.protection_status.short_circuit = protection_status_flags[0][6];

  // Always update snapshot and LED state flags
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_battery_snapshot_ = local_msg;
    latest_charging_ = local_msg.charging;
    latest_warning_ = (local_msg.soc < 20);
  }

  if (rp_battery_->trylock())
  {
    rp_battery_->msg_ = local_msg;
    rp_battery_->unlockAndPublish();
  }

  if (use_internal_led_control_)
    update_led_state();

  std::optional<ControlBoardFeedbackMsg> control_board_snapshot;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    control_board_snapshot = latest_control_board_snapshot_;
  }

  // For debugging
  RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 30000,
                              "[Battery] Voltage: " << local_msg.voltage << "V"
                                                    << " / Current: " << local_msg.current << "A"
                                                    << " / SOC: " << static_cast<unsigned>(local_msg.soc) << "%"
                                                    << " / Cycle life: " << static_cast<unsigned>(local_msg.cycle_life)
                                                    << " times"
                                                    << " / Charging: " << (local_msg.charging ? "Y" : "N"));
}

LedCommand R600ControlBoard::create_led_command(LedState state) const
{
  LedCommand command;

  switch (state)
  {
    case LedState::Estop:
      command.color = LEDService::Request::RED;
      command.mode = LEDService::Request::BLINK;
      break;
    case LedState::Error:
      command.color = LEDService::Request::YELLOW;
      command.mode = LEDService::Request::BLINK;
      break;

    case LedState::Charging:
      command.color = LEDService::Request::CYAN;
      command.mode = LEDService::Request::DIMMING;
      break;
    case LedState::Warning:
      command.color = LEDService::Request::YELLOW;
      command.mode = LEDService::Request::DIMMING;
      break;
    case LedState::Normal:
    default:
      command.color = LEDService::Request::GREEN;
      command.mode = LEDService::Request::DIMMING;
      break;
  }

  return command;
}

void R600ControlBoard::update_led_state()
{
  std::lock_guard<std::mutex> update_lock(update_mutex_);

  LedState desired_state;
  LedCommand desired_command;

  {
    std::lock_guard<std::mutex> state_lock(state_mutex_);

    // Priority: Estop > Error > Charging > Normal
    if (latest_estop_)
      desired_state = LedState::Estop;
    else if (latest_error_)
      desired_state = LedState::Error;
    else if (latest_charging_)
      desired_state = LedState::Charging;
    else if (latest_warning_)
      desired_state = LedState::Warning;
    else
      desired_state = LedState::Normal;

    desired_command = create_led_command(desired_state);

    if (last_led_command_ && *last_led_command_ == desired_command)
      return;

    last_led_command_ = desired_command;
  }

  PendingCommand cmd;
  cmd.type = PendingCommand::Type::LED;
  cmd.led = desired_command;
  enqueue_command(std::move(cmd));
}

void R600ControlBoard::timer_callback()
{
  if (shutting_down_.load(std::memory_order_acquire))
    return;

  get_control_board_feedback();
  get_battery_feedback();
  drain_pending_commands();
}

void R600ControlBoard::wait_for_gap()
{
  if (last_tx_time_ == std::chrono::steady_clock::time_point::min())
    return;

  const auto now = std::chrono::steady_clock::now();
  const auto elapsed = now - last_tx_time_;

  if (elapsed < inter_tx_gap_)
    rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(inter_tx_gap_ - elapsed));
}

void R600ControlBoard::mark_tx()
{
  last_tx_time_ = std::chrono::steady_clock::now();
}

void R600ControlBoard::drain_pending_commands()
{
  for (size_t executed = 0; executed < MAX_COMMANDS_PER_TICK; ++executed)
  {
    PendingCommand cmd;
    {
      std::lock_guard<std::mutex> lock(pending_mutex_);

      if (pending_commands_.empty())
        return;

      cmd = std::move(pending_commands_.front());
      pending_commands_.pop();
    }

    const bool success = execute_pending(cmd);
    if (cmd.result)
      cmd.result->set_value(success);
  }
}

bool R600ControlBoard::execute_pending(const PendingCommand& cmd)
{
  switch (cmd.type)
  {
    case PendingCommand::Type::LED:
      return send_led_command(cmd.led);
    case PendingCommand::Type::CHARGING: {
      std::lock_guard<std::mutex> lock(serial_mutex_);
      LibSerial::DataBuffer resp_buffer;
      return exchange_short_command(CMD_CHARGING, cmd.charging_enable ? 0x01 : 0x00, 0x00, 0x00, 0x00, resp_buffer,
                                    CMD_CHARGING, "Set Charging");
    }
  }

  return false;
}

void R600ControlBoard::enqueue_command(PendingCommand&& cmd)
{
  std::lock_guard<std::mutex> lock(pending_mutex_);

  if (pending_commands_.size() >= MAX_PENDING_COMMANDS)
  {
    RCLCPP_WARN(this->get_logger(), "Pending command queue full. Dropping command.");

    if (cmd.result)
      cmd.result->set_value(false);

    return;
  }

  pending_commands_.push(std::move(cmd));
}

bool R600ControlBoard::ensure_serial_open()
{
  if (serial_.IsOpen())
    return true;

  try
  {
    serial_.Open(port_);
    serial_.SetBaudRate(LibSerial::BaudRate::BAUD_115200);
    serial_.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
    serial_.SetFlowControl(LibSerial::FlowControl::FLOW_CONTROL_NONE);
    serial_.SetParity(LibSerial::Parity::PARITY_NONE);
    serial_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
    serial_.FlushIOBuffers();
    RCLCPP_INFO(this->get_logger(), "Serial port [%s] opened.", port_.c_str());
    return true;
  }
  catch (const std::exception& e)
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Failed to open serial port [%s]: %s",
                         port_.c_str(), e.what());
    return false;
  }
}

uint16_t R600ControlBoard::compute_checksum(const LibSerial::DataBuffer& buf, size_t start, size_t end)
{
  uint16_t sum = 0;
  for (size_t i = start; i < end; ++i)
    sum = static_cast<uint16_t>(sum + static_cast<uint16_t>(buf[i]));
  return static_cast<uint16_t>(~sum + 1U);
}

bool R600ControlBoard::exchange_short_command(uint8_t cmd_id, uint8_t payload0, uint8_t payload1, uint8_t payload2,
                                              uint8_t payload3, LibSerial::DataBuffer& resp_buffer,
                                              uint8_t expected_resp_cmd, const char* ctx)
{
  if (!ensure_serial_open())
    return false;

  LibSerial::DataBuffer buffer(SHORT_FRAME_SIZE, 0);
  buffer[0] = HEADER_1;
  buffer[1] = HEADER_2;
  buffer[2] = cmd_id;
  buffer[3] = payload0;
  buffer[4] = payload1;
  buffer[5] = payload2;
  buffer[6] = payload3;

  const uint16_t checksum = compute_checksum(buffer, 2, 7);
  buffer[7] = static_cast<uint8_t>(checksum >> 8);
  buffer[8] = static_cast<uint8_t>(checksum & 0xFF);

  wait_for_gap();
  try
  {
    serial_.Write(buffer);
    serial_.DrainWriteBuffer();
  }
  catch (const std::exception& e)
  {
    mark_tx();
    RCLCPP_WARN(this->get_logger(), "[%s] Serial write failed: %s", ctx, e.what());
    try
    {
      if (serial_.IsOpen())
        serial_.Close();
    }
    catch (...)
    {
    }
    return false;
  }

  resp_buffer.assign(SHORT_FRAME_SIZE, 0);
  try
  {
    serial_.Read(resp_buffer, SHORT_FRAME_SIZE, RESPONSE_TIMEOUT_MS);
    mark_tx();
  }
  catch (const LibSerial::ReadTimeout&)
  {
    mark_tx();
    if (serial_.IsOpen())
      serial_.FlushIOBuffers();
    return false;
  }
  catch (const std::exception& e)
  {
    mark_tx();
    RCLCPP_WARN(this->get_logger(), "[%s] Serial read failed: %s", ctx, e.what());
    try
    {
      if (serial_.IsOpen())
        serial_.Close();
    }
    catch (...)
    {
    }
    return false;
  }

  if (resp_buffer[0] != RESP_HEADER_1 || resp_buffer[1] != RESP_HEADER_2 || resp_buffer[2] != expected_resp_cmd)
  {
    RCLCPP_WARN(this->get_logger(), "[%s] Unexpected response header: %02X %02X %02X", ctx,
                static_cast<unsigned>(resp_buffer[0]), static_cast<unsigned>(resp_buffer[1]),
                static_cast<unsigned>(resp_buffer[2]));
    if (serial_.IsOpen())
      serial_.FlushIOBuffers();
    return false;
  }

  return true;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<R600ControlBoard>("r600_control_board_node");
  auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();

  executor->add_node(node);
  executor->spin();

  rclcpp::shutdown();
  return 0;
}
