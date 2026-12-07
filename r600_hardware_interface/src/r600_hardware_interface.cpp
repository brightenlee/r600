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

#include "r600_hardware_interface/r600_hardware_interface.hpp"

namespace r600_hardware_interface
{
// Drive motor: Kinco iWMC10409-02222-A165-MADT
constexpr double ENCODER_RESOLUTION = 10000.0;
constexpr double INTERNAL_SCALE = ENCODER_RESOLUTION * 512.0 / 1875.0;
constexpr double GEAR_RATIO = 9.0;
constexpr double WHEEL_RADIUS = 0.0825;
constexpr int32_t MAX_ENCODER_VALUE = static_cast<int32_t>(ENCODER_RESOLUTION * GEAR_RATIO);
constexpr double WHEEL_DIRECTION[2] = { 1.0, -1.0 };
constexpr double CURRENT_DEC_PER_ARMS = 2048.0 / 40.0;

constexpr uint16_t CW_FAULT_RESET = 0x86;
constexpr uint16_t CW_QUICK_STOP = 0x0B;
constexpr uint16_t CW_DISABLE_OPERATION = 0x06;
constexpr uint16_t CW_ENABLE_OPERATION = 0x2F;

constexpr uint8_t SDO_QUICK_RETRIES = 1;
constexpr uint8_t SDO_MAX_RETRIES = 3;
constexpr useconds_t SDO_RETRY_US = 50000;  // 50ms
constexpr uint8_t PDO_TRANSMISSION_TYPE = 0x01;

constexpr uint16_t SW_OPERATION_ENABLED_MASK = 0x0004;
constexpr uint32_t ESTOP_DI_MASK = 0x10000;
constexpr uint32_t SAFETY_SENSOR_MASK = 0x20000;

constexpr uint16_t RPDO1_BASE_ID = 0x200;
constexpr uint8_t RPDO1_DLC = 6;
constexpr uint16_t TPDO1_BASE_ID = 0x180;
constexpr uint8_t TPDO1_DLC = 6;
constexpr uint16_t TPDO2_BASE_ID = 0x280;
constexpr uint8_t TPDO2_DLC = 8;

constexpr uint8_t HEARTBEAT_MASTER_ID = 127;
constexpr uint16_t HEARTBEAT_TIMEOUT_MS = 1000;  // 1000ms

hardware_interface::CallbackReturn
R600SystemHardwareInterface::on_init(const hardware_interface::HardwareComponentInterfaceParams& params)
{
  if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(get_logger(), "Name: %s", info_.name.c_str());
  RCLCPP_INFO(get_logger(), "Number of joints: %zu", info_.joints.size());

  for (const hardware_interface::ComponentInfo& joint : info_.joints)
  {
    if (joint.command_interfaces.size() != 1)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s' has %zu command interfaces found. 1 expected.", joint.name.c_str(),
                   joint.command_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s' has %s command interfaces found. '%s' expected.", joint.name.c_str(),
                   joint.command_interfaces[0].name.c_str(), hardware_interface::HW_IF_VELOCITY);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() != 3)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s' has %zu state interfaces. 3 expected.", joint.name.c_str(),
                   joint.state_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s' has %s state interface. '%s' expected.", joint.name.c_str(),
                   joint.state_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s' has %s state interface. '%s' expected.", joint.name.c_str(),
                   joint.state_interfaces[1].name.c_str(), hardware_interface::HW_IF_VELOCITY);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[2].name != hardware_interface::HW_IF_EFFORT)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s' has %s state interface. '%s' expected.", joint.name.c_str(),
                   joint.state_interfaces[2].name.c_str(), hardware_interface::HW_IF_EFFORT);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  interface_name_ = info_.hardware_parameters["interface_name"];
  if (interface_name_.empty())
  {
    RCLCPP_ERROR(get_logger(), "CAN interface name is empty.");
    return hardware_interface::CallbackReturn::ERROR;
  }

  try
  {
    acceleration_ = std::stof(info_.hardware_parameters["acceleration"]);
    deceleration_ = std::stof(info_.hardware_parameters["deceleration"]);

    RCLCPP_INFO(get_logger(), "Acceleration: %.2f m/s^2, Deceleration: %.2f m/s^2", acceleration_, deceleration_);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(get_logger(), "Invalid acceleration/deceleration parameter: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  tpdo1_received_.resize(info_.joints.size(), 0);
  tpdo2_received_.resize(info_.joints.size(), 0);

  status_word_.resize(info_.joints.size(), 0);
  error_code_.resize(info_.joints.size(), 0);
  digital_inputs_.resize(info_.joints.size(), 0);

  fault_reset_state_.store(FaultResetState::IDLE);
  first_read_.resize(info_.joints.size(), true);
  previous_encoder_values_.resize(info_.joints.size(), 0);

  position_state_keys_.reserve(info_.joints.size());
  velocity_state_keys_.reserve(info_.joints.size());
  effort_state_keys_.reserve(info_.joints.size());
  velocity_command_keys_.reserve(info_.joints.size());

  for (const auto& joint : info_.joints)
  {
    position_state_keys_.emplace_back(joint.name + "/" + std::string(hardware_interface::HW_IF_POSITION));
    velocity_state_keys_.emplace_back(joint.name + "/" + std::string(hardware_interface::HW_IF_VELOCITY));
    effort_state_keys_.emplace_back(joint.name + "/" + std::string(hardware_interface::HW_IF_EFFORT));
    velocity_command_keys_.emplace_back(joint.name + "/" + std::string(hardware_interface::HW_IF_VELOCITY));
  }

  RCLCPP_INFO(get_logger(), "Successfully initialized.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
R600SystemHardwareInterface::on_configure([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  auto close_sockets = [this]() {
    if (can_sock_ >= 0)
    {
      close(can_sock_);
      can_sock_ = -1;
    }

    if (sdo_sock_ >= 0)
    {
      close(sdo_sock_);
      sdo_sock_ = -1;
    }
  };

  can_sock_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (can_sock_ < 0)
  {
    RCLCPP_ERROR(get_logger(), "SocketCAN create error: %s", strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  struct ifreq ifr{};
  std::snprintf(ifr.ifr_name, IFNAMSIZ, "%s", interface_name_.c_str());

  if (ioctl(can_sock_, SIOCGIFINDEX, &ifr) < 0)
  {
    close_sockets();
    RCLCPP_ERROR(get_logger(), "SocketCAN ioctl error: %s", strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  timeval tv_can{};
  tv_can.tv_sec = 0;
  tv_can.tv_usec = 1000;  // 1ms

  if (setsockopt(can_sock_, SOL_SOCKET, SO_RCVTIMEO, &tv_can, sizeof(tv_can)) < 0)
  {
    close_sockets();
    RCLCPP_ERROR(get_logger(), "SocketCAN setsockopt error: %s", strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  struct can_filter can_filters[2]{};
  can_filters[0].can_id = 0x180;
  can_filters[0].can_mask = 0x780;
  can_filters[1].can_id = 0x280;
  can_filters[1].can_mask = 0x780;

  if (setsockopt(can_sock_, SOL_CAN_RAW, CAN_RAW_FILTER, &can_filters, sizeof(can_filters)) < 0)
  {
    close_sockets();
    RCLCPP_ERROR(get_logger(), "SocketCAN CAN_RAW_FILTER error: %s", strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  struct sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (bind(can_sock_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
  {
    close_sockets();
    RCLCPP_ERROR(get_logger(), "SocketCAN bind error: %s", strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  sdo_sock_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (sdo_sock_ < 0)
  {
    close_sockets();
    RCLCPP_ERROR(get_logger(), "SocketCAN(SDO) create error: %s", strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (ioctl(sdo_sock_, SIOCGIFINDEX, &ifr) < 0)
  {
    close_sockets();
    RCLCPP_ERROR(get_logger(), "SocketCAN(SDO) ioctl error: %s", strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  timeval tv_sdo{};
  tv_sdo.tv_sec = 0;
  tv_sdo.tv_usec = 20000;  // 20ms

  if (setsockopt(sdo_sock_, SOL_SOCKET, SO_RCVTIMEO, &tv_sdo, sizeof(tv_sdo)) < 0)
  {
    close_sockets();
    RCLCPP_ERROR(get_logger(), "SocketCAN(SDO) setsockopt error: %s", strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  struct can_filter sdo_filter{};
  sdo_filter.can_id = 0x580;
  sdo_filter.can_mask = 0x780;

  if (setsockopt(sdo_sock_, SOL_CAN_RAW, CAN_RAW_FILTER, &sdo_filter, sizeof(sdo_filter)) < 0)
  {
    close_sockets();
    RCLCPP_ERROR(get_logger(), "SocketCAN(SDO) CAN_RAW_FILTER error: %s", strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (bind(sdo_sock_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
  {
    close_sockets();
    RCLCPP_ERROR(get_logger(), "SocketCAN(SDO) bind error: %s", strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (uint8_t node_id = 1; node_id <= info_.joints.size(); node_id++)
  {
    if (!nmt_command(0x81, node_id))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  for (uint8_t node_id = 1; node_id <= info_.joints.size(); node_id++)
  {
    // Stop the node
    if (!nmt_command(0x02, node_id))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Enter pre-operational state
    if (!nmt_command(0x80, node_id))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    usleep(100000);  // 100ms

    if (!set_sdo(node_id, 0x2010, 0x03, 0x0000, 2, "Digital Input 1 Function - None"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!set_sdo(node_id, 0x2010, 0x04, 0x0000, 2, "Digital Input 2 Function - None"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!set_sdo(node_id, 0x6040, 0x00, CW_FAULT_RESET, 2, "Control Word - Fault Reset"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Set SDO parameters
    if (!set_sdo(node_id, 0x2010, 0x03, 0x0001, 2, "Digital Input 1 Function - Enable"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!set_sdo(node_id, 0x2010, 0x04, 0x1000, 2, "Digital Input 2 Function - Quick Stop"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!set_sdo(node_id, 0x6060, 0x00, 3, 1, "Operating Mode"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    const double accel_rpss = (acceleration_ / WHEEL_RADIUS) / (2.0 * M_PI) * GEAR_RATIO;
    const double decel_rpss = (deceleration_ / WHEEL_RADIUS) / (2.0 * M_PI) * GEAR_RATIO;

    // 1 rps/s = ENCODER_RESOLUTION * 16.384 / 1000
    const uint32_t accel_iu = static_cast<uint32_t>(std::lround(std::max(0.0, accel_rpss * INTERNAL_SCALE * 0.06)));
    const uint32_t decel_iu = static_cast<uint32_t>(std::lround(std::max(0.0, decel_rpss * INTERNAL_SCALE * 0.06)));

    if (!set_sdo(node_id, 0x6083, 0x00, accel_iu, 4, "Acceleration"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!set_sdo(node_id, 0x6084, 0x00, decel_iu, 4, "Deceleration"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!set_sdo(node_id, 0x60F9, 0x01, 300, 2, "Proportional Velocity Loop Gain"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!set_sdo(node_id, 0x60F9, 0x02, 0, 2, "Integral Velocity Loop Gain"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!set_sdo(node_id, 0x60F9, 0x07, 64, 2, "Integral Velocity Loop Gain - Smaller Unit"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!set_sdo(node_id, 0x60FB, 0x01, 7, 2, "Proportional Position Loop Gain"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    // if (!set_sdo(node_id, 0x60F9, 0x05, 7, 1, "Velocity Feedback Filter Bandwidth"))
    // {
    //   close_sockets();
    //   return hardware_interface::CallbackReturn::ERROR;
    // }

    if (!set_sdo(node_id, 0x1005, 0x00, 0x00000080, 4, "Synchronization ID"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!set_sdo(node_id, 0x6007, 0x00, 0x0001, 2, "Communication Abort Mode"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    const uint32_t heartbeat =
        (static_cast<uint32_t>(HEARTBEAT_MASTER_ID) << 16) | static_cast<uint32_t>(HEARTBEAT_TIMEOUT_MS);
    if (!set_sdo(node_id, 0x1016, 0x01, heartbeat, 4, "Heartbeat"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!set_sdo(node_id, 0x1017, 0x00, 0x0000, 2, "Producer Heartbeat"))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    // if (!set_sdo(node_id, 0x60F7, 0x01, 0x000A, 2, "Brake Resistor Resistance"))
    // {
    //   close_sockets();
    //   return hardware_interface::CallbackReturn::ERROR;
    // }

    // if (!set_sdo(node_id, 0x60F7, 0x02, 0x0064, 2, "Brake Resistor Nominal Power"))
    // {
    //   close_sockets();
    //   return hardware_interface::CallbackReturn::ERROR;
    // }

    // RPDO1 mapping
    std::vector<uint32_t> rpdo1_entries = {
      pdo_map_entry(0x6040, 0x00, 16),  // Control Word (0x6040:00, 16bit)
      pdo_map_entry(0x60FF, 0x00, 32)   // Target Velocity (0x60FF:00, 32bit)
    };
    if (!map_pdo(node_id, 0x1400, 0x1600, 0x200, rpdo1_entries, std::nullopt))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    // TPDO1 mapping
    std::vector<uint32_t> tpdo1_entries = {
      pdo_map_entry(0x6064, 0x00, 32),  // Actual Position (0x6064:00, 32bit)
      // pdo_map_entry(0x606C, 0x00, 32),  // Actual Velocity (0x606C:00, 32bit)
      pdo_map_entry(0x6078, 0x00, 16)  // Actual Current (0x6078:00, 16bit)
    };
    if (!map_pdo(node_id, 0x1800, 0x1A00, 0x180, tpdo1_entries, PDO_TRANSMISSION_TYPE))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    // TPDO2 mapping
    std::vector<uint32_t> tpdo2_entries = {
      pdo_map_entry(0x6041, 0x00, 16),  // Status Word (0x6041:00, 16bit)
      pdo_map_entry(0x2601, 0x00, 16),  // Error State (0x2601:00, 16bit)
      pdo_map_entry(0x60FD, 0x00, 32)   // Digital Inputs (0x60FD:00, 32bit)
    };
    if (!map_pdo(node_id, 0x1801, 0x1A01, 0x280, tpdo2_entries, PDO_TRANSMISSION_TYPE))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Start the node
    if (!nmt_command(0x01, node_id))
    {
      close_sockets();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  for (const auto& [name, description] : joint_state_interfaces_)
    set_state(name, 0.0);

  for (const auto& [name, description] : joint_command_interfaces_)
    set_command(name, 0.0);

  if (get_node())
  {
    std::lock_guard<std::mutex> lock(publisher_mutex_);
    sub_fault_reset_ = get_node()->create_subscription<std_msgs::msg::Empty>(
        "robot/fault_reset", 10, [this]([[maybe_unused]] const std_msgs::msg::Empty::SharedPtr msg) {
          fault_reset_requested_.store(true, std::memory_order_relaxed);
        });
    pub_robot_ = get_node()->create_publisher<RobotFeedbackMsg>("robot/feedback", rclcpp::SystemDefaultsQoS());
    rp_robot_ = std::make_shared<realtime_tools::RealtimePublisher<RobotFeedbackMsg>>(pub_robot_);

    rp_robot_->msg_.motor_enabled.resize(info_.joints.size());
    rp_robot_->msg_.status_word.resize(info_.joints.size());
    rp_robot_->msg_.status_word_hex.resize(info_.joints.size());
    rp_robot_->msg_.error_code.resize(info_.joints.size());
    rp_robot_->msg_.error_code_hex.resize(info_.joints.size());
    rp_robot_->msg_.digital_inputs.resize(info_.joints.size());
    rp_robot_->msg_.estop_switch.resize(info_.joints.size());
    rp_robot_->msg_.safety_sensor.resize(info_.joints.size());

    timer_ = get_node()->create_wall_timer(std::chrono::milliseconds(20),
                                           std::bind(&R600SystemHardwareInterface::publish_feedback, this));
  }

  RCLCPP_INFO(get_logger(), "Successfully configured.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
R600SystemHardwareInterface::on_activate([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  const size_t joints = info_.joints.size();

  struct can_frame sync{};
  sync.can_id = 0x080;
  sync.can_dlc = 0;

  if (::write(can_sock_, &sync, sizeof(sync)) != sizeof(sync))
  {
    RCLCPP_ERROR(get_logger(), "Failed to send SYNC: %s", strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  std::vector<uint32_t> digital_inputs_snapshot(joints, 0);
  std::vector<bool> tpdo2_received(joints, false);
  int remaining = static_cast<int>(joints);

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
  while (remaining > 0 && std::chrono::steady_clock::now() < deadline)
  {
    struct can_frame frame{};
    ssize_t nbytes = ::read(can_sock_, &frame, sizeof(frame));

    if (nbytes < 0)
    {
      if (errno == EAGAIN || errno == EWOULDBLOCK)
        continue;

      if (errno == EINTR)
        continue;

      RCLCPP_ERROR(get_logger(), "SocketCAN read error: %s", strerror(errno));
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (nbytes != sizeof(frame))
      continue;

    const canid_t can_id = (frame.can_id & 0x7FF);

    if (can_id >= static_cast<canid_t>(TPDO2_BASE_ID + 1) &&
        can_id < static_cast<canid_t>(TPDO2_BASE_ID + 1 + joints) && frame.can_dlc == TPDO2_DLC)
    {
      const size_t i = static_cast<size_t>(can_id - TPDO2_BASE_ID - 1);

      if (!tpdo2_received[i])
      {
        digital_inputs_snapshot[i] =
            (static_cast<uint32_t>(frame.data[4])) | (static_cast<uint32_t>(frame.data[5]) << 8) |
            (static_cast<uint32_t>(frame.data[6]) << 16) | (static_cast<uint32_t>(frame.data[7]) << 24);
        tpdo2_received[i] = true;
        remaining--;
      }
    }
  }

  for (size_t i = 0; i < joints; i++)
  {
    if (!tpdo2_received[i])
      RCLCPP_WARN(get_logger(), "Node %u: TPDO2 not received, E-STOP state unknown.", static_cast<unsigned>(i + 1));
  }

  // Enable sequence
  for (uint16_t node_id = 1; node_id <= info_.joints.size(); node_id++)
  {
    const size_t i = static_cast<size_t>(node_id - 1);
    const bool estop_unknown = (i >= tpdo2_received.size()) || !tpdo2_received[i];
    const bool estop_active =
        estop_unknown || ((i < digital_inputs_snapshot.size()) && (digital_inputs_snapshot[i] & ESTOP_DI_MASK) == 0);

    if (estop_active)
    {
      RCLCPP_WARN(get_logger(), "Node %u: E-STOP active%s during activation. Skipping enable sequence.",
                  static_cast<unsigned>(node_id), estop_unknown ? " (assumed)" : "");
      continue;
    }

    if (!set_sdo(node_id, 0x6040, 0x00, CW_FAULT_RESET, 2, "Control Word - Fault Reset"))
    {
      RCLCPP_ERROR(get_logger(), "Node %u: Fault Reset SDO failed during activation.", static_cast<unsigned>(node_id));
      return hardware_interface::CallbackReturn::ERROR;
    }

    usleep(100000);  // 100ms

    if (!set_sdo(node_id, 0x6040, 0x00, CW_DISABLE_OPERATION, 2, "Control Word - Disable Operation"))
    {
      RCLCPP_ERROR(get_logger(), "Node %u: Disable Operation SDO failed during activation.",
                   static_cast<unsigned>(node_id));
      return hardware_interface::CallbackReturn::ERROR;
    }

    usleep(100000);  // 100ms

    if (!set_sdo(node_id, 0x6040, 0x00, CW_ENABLE_OPERATION, 2, "Control Word - Enable Operation"))
    {
      RCLCPP_ERROR(get_logger(), "Node %u: Enable Operation SDO failed during activation.",
                   static_cast<unsigned>(node_id));
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  struct can_frame heartbeat{};
  heartbeat.can_id = 0x700 + HEARTBEAT_MASTER_ID;
  heartbeat.can_dlc = 0;

  if (::write(can_sock_, &heartbeat, sizeof(heartbeat)) != sizeof(heartbeat))
  {
    RCLCPP_ERROR(get_logger(), "Heartbeat write failed: %s", strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }
  last_heartbeat_time_ = std::chrono::steady_clock::now();

  RCLCPP_INFO(get_logger(), "Successfully activated.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
R600SystemHardwareInterface::on_deactivate([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  {
    std::lock_guard<std::mutex> lock(publisher_mutex_);
    timer_.reset();
    sub_fault_reset_.reset();
    rp_robot_.reset();
    pub_robot_.reset();
  }

  fault_reset_state_.store(FaultResetState::IDLE);
  fault_reset_node_id_ = 1;

  std::fill(first_read_.begin(), first_read_.end(), true);
  time_initialized_ = false;
  max_elapsed_time_ = 0.0;
  warmup_time_ = std::chrono::steady_clock::time_point::min();
  last_read_time_ = std::chrono::steady_clock::time_point::min();
  last_heartbeat_time_ = std::chrono::steady_clock::time_point::min();

  for (uint16_t node_id = 1; node_id <= info_.joints.size(); node_id++)
  {
    struct can_frame frame{};
    frame.can_id = RPDO1_BASE_ID + node_id;
    frame.can_dlc = RPDO1_DLC;
    frame.data[0] = static_cast<uint8_t>(CW_DISABLE_OPERATION & 0xFF);
    frame.data[1] = static_cast<uint8_t>((CW_DISABLE_OPERATION >> 8) & 0xFF);
    frame.data[2] = 0;
    frame.data[3] = 0;
    frame.data[4] = 0;
    frame.data[5] = 0;

    if (can_sock_ >= 0)
    {
      if (::write(can_sock_, &frame, sizeof(frame)) != sizeof(frame))
        RCLCPP_WARN(get_logger(), "on_deactivate: RPDO1 disable write failed (node %u): %s",
                    static_cast<unsigned>(node_id), strerror(errno));
    }
  }

  if (can_sock_ >= 0)
  {
    close(can_sock_);
    can_sock_ = -1;
  }

  if (sdo_sock_ >= 0)
  {
    close(sdo_sock_);
    sdo_sock_ = -1;
  }

  RCLCPP_INFO(get_logger(), "Successfully deactivated.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
R600SystemHardwareInterface::on_cleanup([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  {
    std::lock_guard<std::mutex> lock(publisher_mutex_);
    timer_.reset();
    sub_fault_reset_.reset();
    rp_robot_.reset();
    pub_robot_.reset();
  }

  if (can_sock_ >= 0)
  {
    close(can_sock_);
    can_sock_ = -1;
  }

  if (sdo_sock_ >= 0)
  {
    close(sdo_sock_);
    sdo_sock_ = -1;
  }

  RCLCPP_INFO(get_logger(), "Successfully cleaned up.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type R600SystemHardwareInterface::read([[maybe_unused]] const rclcpp::Time& time,
                                                                  const rclcpp::Duration& period)
{
  if (can_sock_ < 0)
    return hardware_interface::return_type::ERROR;

  struct can_frame sync{};
  sync.can_id = 0x080;
  sync.can_dlc = 0;

  if (::write(can_sock_, &sync, sizeof(sync)) != sizeof(sync))
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Failed to send SYNC: %s", strerror(errno));
    return hardware_interface::return_type::OK;
  }

  const size_t joints = info_.joints.size();
  int remaining_tpdo1 = static_cast<int>(joints);
  int remaining_tpdo2 = static_cast<int>(joints);
  std::fill(tpdo1_received_.begin(), tpdo1_received_.end(), 0);
  std::fill(tpdo2_received_.begin(), tpdo2_received_.end(), 0);

  const auto start = std::chrono::steady_clock::now();
  const int64_t period_ns = period.nanoseconds();
  const auto min_budget = std::chrono::milliseconds(5 + static_cast<int>(2 * joints));
  const auto raw_budget = (period_ns > 0) ?
                              std::max<std::chrono::nanoseconds>(
                                  std::chrono::nanoseconds(period_ns) + std::chrono::milliseconds(1), min_budget) :
                              min_budget;
  const std::chrono::nanoseconds budget =
      std::min(raw_budget, std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::milliseconds(15)));
  const auto deadline = start + budget;

  while (remaining_tpdo1 > 0 || remaining_tpdo2 > 0)
  {
    if (std::chrono::steady_clock::now() >= deadline)
      break;

    struct can_frame frame{};
    ssize_t nbytes = ::read(can_sock_, &frame, sizeof(frame));

    if (nbytes < 0)
    {
      if (errno == EAGAIN || errno == EWOULDBLOCK)
        continue;

      if (errno == EINTR)
        continue;

      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "SocketCAN read error: %s", strerror(errno));
      return hardware_interface::return_type::OK;
    }

    if (nbytes != sizeof(frame))
      continue;

    const canid_t can_id = (frame.can_id & 0x7FF);

    // TPDO1: Actual Position, Actual Current
    if (can_id >= static_cast<canid_t>(TPDO1_BASE_ID + 1) &&
        can_id < static_cast<canid_t>(TPDO1_BASE_ID + 1 + joints) && frame.can_dlc == TPDO1_DLC)
    {
      const size_t i = static_cast<size_t>(can_id - TPDO1_BASE_ID - 1);

      if (tpdo1_received_[i] == 0)
      {
        const uint32_t encoder_raw =
            (static_cast<uint32_t>(frame.data[0])) | (static_cast<uint32_t>(frame.data[1]) << 8) |
            (static_cast<uint32_t>(frame.data[2]) << 16) | (static_cast<uint32_t>(frame.data[3]) << 24);
        const int32_t encoder = static_cast<int32_t>(encoder_raw);

        const uint16_t current_raw = static_cast<uint16_t>(frame.data[4]) | (static_cast<uint16_t>(frame.data[5]) << 8);
        const int16_t current = static_cast<int16_t>(current_raw);

        double delta = 0.0;
        if (first_read_[i])
        {
          previous_encoder_values_[i] = encoder;
          first_read_[i] = false;
        }
        else
        {
          int32_t diff = encoder - previous_encoder_values_[i];
          if (diff > MAX_ENCODER_VALUE / 2)
            diff -= MAX_ENCODER_VALUE;
          else if (diff < -MAX_ENCODER_VALUE / 2)
            diff += MAX_ENCODER_VALUE;

          delta = static_cast<double>(diff) / ENCODER_RESOLUTION / GEAR_RATIO * (2.0 * M_PI) * WHEEL_DIRECTION[i];
          previous_encoder_values_[i] = encoder;
        }

        double position = get_state(position_state_keys_[i]);
        if (std::isnan(position))
          position = 0.0;

        set_state(position_state_keys_[i], position + delta);
        set_state(velocity_state_keys_[i], 0.0);
        set_state(effort_state_keys_[i], static_cast<double>(current) / CURRENT_DEC_PER_ARMS * WHEEL_DIRECTION[i]);

        tpdo1_received_[i] = 1;
        remaining_tpdo1--;
      }
    }

    // TPDO2: Status Word, Error State, Digital Inputs
    if (can_id >= static_cast<canid_t>(TPDO2_BASE_ID + 1) &&
        can_id < static_cast<canid_t>(TPDO2_BASE_ID + 1 + joints) && frame.can_dlc == TPDO2_DLC)
    {
      const size_t i = static_cast<size_t>(can_id - TPDO2_BASE_ID - 1);

      if (tpdo2_received_[i] == 0)
      {
        std::lock_guard<std::mutex> lock(feedback_mutex_);
        status_word_[i] =
            static_cast<uint16_t>(static_cast<uint16_t>(frame.data[0]) | (static_cast<uint16_t>(frame.data[1]) << 8));
        error_code_[i] =
            static_cast<uint16_t>(static_cast<uint16_t>(frame.data[2]) | (static_cast<uint16_t>(frame.data[3]) << 8));
        digital_inputs_[i] = (static_cast<uint32_t>(frame.data[4])) | (static_cast<uint32_t>(frame.data[5]) << 8) |
                             (static_cast<uint32_t>(frame.data[6]) << 16) |
                             (static_cast<uint32_t>(frame.data[7]) << 24);

        tpdo2_received_[i] = 1;
        remaining_tpdo2--;
      }
    }
  }

  const bool all_received = (remaining_tpdo1 == 0 && remaining_tpdo2 == 0);

  for (auto i = 0u; i < joints; i++)
  {
    if (tpdo1_received_[i] == 0)
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "TPDO1 not received (joint=%u).",
                           static_cast<unsigned>(i));

    if (tpdo2_received_[i] == 0)
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "TPDO2 not received (joint=%u).",
                           static_cast<unsigned>(i));
  }

  if (all_received)
  {
    if (!time_initialized_)
    {
      if (warmup_time_ == std::chrono::steady_clock::time_point::min())
        warmup_time_ = std::chrono::steady_clock::now();
      else
      {
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::milliseconds>(now - warmup_time_).count() > 3000)
          time_initialized_ = true;
      }

      last_read_time_ = std::chrono::steady_clock::now();
    }
    else
    {
      auto now = std::chrono::steady_clock::now();
      auto elapsed = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(now - last_read_time_);
      last_read_time_ = now;
      max_elapsed_time_ = std::max(max_elapsed_time_, elapsed.count());

      RCLCPP_INFO_STREAM_THROTTLE(get_logger(), *get_clock(), 60000,
                                  std::fixed << std::setprecision(2)
                                             << "Elapsed time since last read: " << elapsed.count()
                                             << " ms, max elapsed time: " << max_elapsed_time_ << " ms");
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type R600SystemHardwareInterface::write([[maybe_unused]] const rclcpp::Time& time,
                                                                   [[maybe_unused]] const rclcpp::Duration& period)
{
  if (can_sock_ < 0)
    return hardware_interface::return_type::ERROR;

  auto now = std::chrono::steady_clock::now();
  if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_heartbeat_time_).count() >= 100)
  {
    struct can_frame heartbeat{};
    heartbeat.can_id = 0x700 + HEARTBEAT_MASTER_ID;
    heartbeat.can_dlc = 0;

    if (::write(can_sock_, &heartbeat, sizeof(heartbeat)) != sizeof(heartbeat))
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Heartbeat write failed: %s", strerror(errno));
    else
      last_heartbeat_time_ = now;
  }

  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    status_word_snapshot_ = status_word_;
    digital_inputs_snapshot_ = digital_inputs_;
  }

  const bool reset_requested = fault_reset_requested_.exchange(false, std::memory_order_relaxed);

  if (reset_requested && fault_reset_state_.load() == FaultResetState::IDLE)
  {
    bool any_motor_disabled = false;
    bool any_safety_sensor_activated = false;

    const size_t joints = std::min(status_word_snapshot_.size(), digital_inputs_snapshot_.size());
    for (size_t i = 0; i < joints; ++i)
    {
      const bool motor_enabled = (status_word_snapshot_[i] & SW_OPERATION_ENABLED_MASK) != 0;
      const bool safety_sensor = (digital_inputs_snapshot_[i] & SAFETY_SENSOR_MASK) != 0;

      any_motor_disabled |= !motor_enabled;
      any_safety_sensor_activated |= safety_sensor;
    }

    if (any_motor_disabled && !any_safety_sensor_activated)
    {
      fault_reset_state_.store(FaultResetState::DISABLE_DI);
      RCLCPP_INFO(get_logger(), "Received fault reset command.");
    }
    else
    {
      RCLCPP_WARN(get_logger(), "Fault reset ignored.");
    }
  }

  switch (fault_reset_state_.load())
  {
    case FaultResetState::IDLE:
      break;
    case FaultResetState::DISABLE_DI: {
      if (!set_sdo(fault_reset_node_id_, 0x2010, 0x03, 0x0000, 2, "Digital Input 1 Function - None",
                   SDO_QUICK_RETRIES) ||
          !set_sdo(fault_reset_node_id_, 0x2010, 0x04, 0x0000, 2, "Digital Input 2 Function - None", SDO_QUICK_RETRIES))
      {
        fault_reset_state_.store(FaultResetState::IDLE);
        fault_reset_node_id_ = 1;
        RCLCPP_WARN(get_logger(), "Disable DI SDO failed. Retry next cycle.");
        return hardware_interface::return_type::OK;
      }

      fault_reset_node_id_++;
      if (fault_reset_node_id_ > info_.joints.size())
      {
        fault_reset_node_id_ = 1;
        fault_reset_state_.store(FaultResetState::FAULT_RESET);
      }

      break;
    }
    case FaultResetState::FAULT_RESET: {
      if (!set_sdo(fault_reset_node_id_, 0x6040, 0x00, CW_FAULT_RESET, 2, "Control Word - Fault Reset",
                   SDO_QUICK_RETRIES))
      {
        fault_reset_state_.store(FaultResetState::IDLE);
        fault_reset_node_id_ = 1;
        RCLCPP_WARN(get_logger(), "Fault Reset SDO failed. Retry next cycle.");
        return hardware_interface::return_type::OK;
      }

      fault_reset_node_id_++;
      if (fault_reset_node_id_ > info_.joints.size())
      {
        fault_reset_node_id_ = 1;
        fault_reset_state_.store(FaultResetState::RESTORE_DI);
      }

      break;
    }
    case FaultResetState::RESTORE_DI: {
      if (!set_sdo(fault_reset_node_id_, 0x2010, 0x03, 0x0001, 2, "Digital Input 1 Function - Enable",
                   SDO_QUICK_RETRIES) ||
          !set_sdo(fault_reset_node_id_, 0x2010, 0x04, 0x1000, 2, "Digital Input 2 Function - Quick Stop",
                   SDO_QUICK_RETRIES))
      {
        fault_reset_state_.store(FaultResetState::IDLE);
        fault_reset_node_id_ = 1;
        RCLCPP_WARN(get_logger(), "Restore DI SDO failed. Retry next cycle.");
        return hardware_interface::return_type::OK;
      }

      fault_reset_node_id_++;
      if (fault_reset_node_id_ > info_.joints.size())
      {
        fault_reset_node_id_ = 1;
        fault_reset_state_.store(FaultResetState::ENABLE_OPERATION);
      }

      break;
    }
    case FaultResetState::ENABLE_OPERATION: {
      if (!set_sdo(fault_reset_node_id_, 0x6040, 0x00, CW_ENABLE_OPERATION, 2, "Control Word - Enable Operation",
                   SDO_QUICK_RETRIES))
      {
        fault_reset_state_.store(FaultResetState::IDLE);
        fault_reset_node_id_ = 1;
        RCLCPP_WARN(get_logger(), "Enable Operation SDO failed. Retry next cycle.");
        return hardware_interface::return_type::OK;
      }

      fault_reset_node_id_++;
      if (fault_reset_node_id_ > info_.joints.size())
      {
        fault_reset_node_id_ = 1;
        fault_reset_state_.store(FaultResetState::IDLE);
        RCLCPP_INFO(get_logger(), "Fault reset completed.");
      }

      break;
    }
  }

  const bool fault_resetting = (fault_reset_state_.load() != FaultResetState::IDLE);
  const bool feedback_valid = (digital_inputs_snapshot_.size() == info_.joints.size());
  const bool status_valid = (status_word_snapshot_.size() == info_.joints.size());

  bool any_disabled = fault_resetting || !feedback_valid || !status_valid;
  if (!any_disabled)
  {
    for (auto i = 0u; i < info_.joints.size(); i++)
    {
      const bool estop_active = (digital_inputs_snapshot_[i] & ESTOP_DI_MASK) == 0;
      const bool status_disabled = (status_word_snapshot_[i] & SW_OPERATION_ENABLED_MASK) == 0;

      if (estop_active || status_disabled)
      {
        any_disabled = true;
        break;
      }
    }
  }

  for (auto i = 0u; i < info_.joints.size(); i++)
  {
    uint16_t node_id = static_cast<uint16_t>(i + 1);
    int32_t vel = 0;

    if (!any_disabled)
    {
      double command = get_command(velocity_command_keys_[i]);
      if (std::isnan(command))
        command = 0.0;

      double rpm = command * 60.0 / (2.0 * M_PI);
      double iu = rpm * INTERNAL_SCALE * GEAR_RATIO * WHEEL_DIRECTION[i];
      vel = static_cast<int32_t>(std::clamp(iu, static_cast<double>(INT32_MIN), static_cast<double>(INT32_MAX)));
    }

    struct can_frame frame{};
    frame.can_id = RPDO1_BASE_ID + node_id;
    frame.can_dlc = RPDO1_DLC;
    frame.data[0] = static_cast<uint8_t>(CW_ENABLE_OPERATION & 0xFF);
    frame.data[1] = static_cast<uint8_t>((CW_ENABLE_OPERATION >> 8) & 0xFF);
    frame.data[2] = static_cast<uint8_t>(vel & 0xFF);
    frame.data[3] = static_cast<uint8_t>((vel >> 8) & 0xFF);
    frame.data[4] = static_cast<uint8_t>((vel >> 16) & 0xFF);
    frame.data[5] = static_cast<uint8_t>((vel >> 24) & 0xFF);

    if (::write(can_sock_, &frame, sizeof(frame)) != sizeof(frame))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "RPDO1 write failed (node %u): %s",
                           static_cast<unsigned>(node_id), strerror(errno));
      continue;
    }
  }

  return hardware_interface::return_type::OK;
}

void R600SystemHardwareInterface::publish_feedback()
{
  std::lock_guard<std::mutex> publisher_lock(publisher_mutex_);
  if (!rp_robot_)
    return;

  std::vector<uint16_t> status_word_snapshot;
  std::vector<uint16_t> error_code_snapshot;
  std::vector<uint32_t> digital_inputs_snapshot;

  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    status_word_snapshot = status_word_;
    error_code_snapshot = error_code_;
    digital_inputs_snapshot = digital_inputs_;
  }

  if (!rp_robot_->trylock())
    return;

  rp_robot_->msg_.stamp = get_node()->now();

  char hex_buf[8];
  for (size_t i = 0; i < info_.joints.size(); i++)
  {
    const uint16_t status_word = (i < status_word_snapshot.size()) ? status_word_snapshot[i] : 0;
    const uint16_t error_state = (i < error_code_snapshot.size()) ? error_code_snapshot[i] : 0;
    const uint32_t digital_inputs = (i < digital_inputs_snapshot.size()) ? digital_inputs_snapshot[i] : 0;

    rp_robot_->msg_.motor_enabled[i] = (status_word & SW_OPERATION_ENABLED_MASK) != 0;
    rp_robot_->msg_.status_word[i] = status_word;
    rp_robot_->msg_.error_code[i] = error_state;
    rp_robot_->msg_.digital_inputs[i] = digital_inputs;
    rp_robot_->msg_.estop_switch[i] = (digital_inputs & ESTOP_DI_MASK) == 0;
    rp_robot_->msg_.safety_sensor[i] = (digital_inputs & SAFETY_SENSOR_MASK) != 0;

    std::snprintf(hex_buf, sizeof(hex_buf), "0x%04X", static_cast<unsigned>(status_word));
    rp_robot_->msg_.status_word_hex[i] = hex_buf;

    std::snprintf(hex_buf, sizeof(hex_buf), "0x%04X", static_cast<unsigned>(error_state));
    rp_robot_->msg_.error_code_hex[i] = hex_buf;
  }

  rp_robot_->unlockAndPublish();
}

bool R600SystemHardwareInterface::nmt_command(uint8_t command, uint8_t node_id)
{
  if (can_sock_ < 0)
    return false;

  struct can_frame frame{};
  frame.can_id = 0x000;
  frame.can_dlc = 2;
  frame.data[0] = command;  // 0x01=start, 0x02=stop, 0x80=pre-op, 0x81=reset node, 0x82=reset comm
  frame.data[1] = node_id;  // 0=all nodes

  if (::write(can_sock_, &frame, sizeof(frame)) != sizeof(frame))
  {
    RCLCPP_ERROR(get_logger(), "Failed to send NMT command: %s", strerror(errno));
    return false;
  }

  usleep(10000);  // 10ms
  return true;
}

bool R600SystemHardwareInterface::send_sdo(uint16_t node_id, uint16_t index, uint8_t sub_index, uint32_t data,
                                           uint8_t data_len, uint8_t max_retries)
{
  if (sdo_sock_ < 0)
    return false;

  if (max_retries == 0)
    max_retries = 1;
  if (max_retries > SDO_MAX_RETRIES)
    max_retries = SDO_MAX_RETRIES;

  struct can_frame frame{};
  frame.can_id = 0x600 + node_id;
  frame.can_dlc = 8;

  switch (data_len)
  {
    case 1:
      frame.data[0] = 0x2F;
      break;
    case 2:
      frame.data[0] = 0x2B;
      break;
    case 4:
      frame.data[0] = 0x23;
      break;
    default:
      RCLCPP_ERROR(get_logger(), "Unsupported data length (%u).", static_cast<unsigned>(data_len));
      return false;
  }

  frame.data[1] = static_cast<uint8_t>(index & 0xFF);
  frame.data[2] = static_cast<uint8_t>((index >> 8) & 0xFF);
  frame.data[3] = sub_index;

  frame.data[4] = static_cast<uint8_t>(data & 0xFF);
  frame.data[5] = static_cast<uint8_t>((data >> 8) & 0xFF);
  frame.data[6] = static_cast<uint8_t>((data >> 16) & 0xFF);
  frame.data[7] = static_cast<uint8_t>((data >> 24) & 0xFF);

  for (int attempt = 0; attempt < max_retries; attempt++)
  {
    if (::write(sdo_sock_, &frame, sizeof(frame)) != sizeof(frame))
    {
      if (attempt + 1 < max_retries)
      {
        usleep(SDO_RETRY_US);
        continue;
      }

      RCLCPP_ERROR(get_logger(), "CAN write failed: %s", strerror(errno));
      return false;
    }

    while (true)
    {
      struct can_frame resp{};
      ssize_t nbytes = ::read(sdo_sock_, &resp, sizeof(resp));

      if (nbytes < 0)
      {
        if (errno == EAGAIN || errno == EWOULDBLOCK)
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "SDO response timeout.");
          break;
        }

        if (errno == EINTR)
          continue;

        RCLCPP_ERROR(get_logger(), "CAN read error: %s", strerror(errno));
        return false;
      }

      if (nbytes != sizeof(resp))
        continue;

      if (resp.can_id == static_cast<canid_t>(0x580 + node_id))
      {
        uint8_t cmd = resp.data[0];
        uint16_t resp_idx = static_cast<uint16_t>(resp.data[1]) | (static_cast<uint16_t>(resp.data[2]) << 8);
        uint8_t resp_sub = resp.data[3];

        if (cmd == 0x60 && resp_idx == index && resp_sub == sub_index)
          return true;
        else if (cmd == 0x80)
        {
          const uint32_t abort_code =
              (static_cast<uint32_t>(resp.data[4])) | (static_cast<uint32_t>(resp.data[5]) << 8) |
              (static_cast<uint32_t>(resp.data[6]) << 16) | (static_cast<uint32_t>(resp.data[7]) << 24);

          RCLCPP_ERROR(get_logger(), "SDO abort: idx=0x%04X sub=0x%02X code=0x%08X", static_cast<unsigned>(resp_idx),
                       static_cast<unsigned>(resp_sub), abort_code);
          return false;
        }
        else
        {
          RCLCPP_WARN(get_logger(), "Unexpected SDO: cmd=0x%02X idx=0x%04X sub=0x%02X", static_cast<unsigned>(cmd),
                      static_cast<unsigned>(resp_idx), static_cast<unsigned>(resp_sub));
          continue;
        }
      }
    }

    usleep(SDO_RETRY_US);
  }

  RCLCPP_ERROR(get_logger(), "SDO write failed.");
  return false;
}

bool R600SystemHardwareInterface::set_sdo(uint16_t node_id, uint16_t index, uint8_t sub_index, uint32_t data,
                                          uint8_t data_len, std::string_view name, uint8_t max_retries)
{
  if (!send_sdo(node_id, index, sub_index, data, data_len, max_retries))
  {
    RCLCPP_ERROR(get_logger(), "SDO set failed: %.*s (index=0x%04X, sub=0x%02X, value=0x%X)",
                 static_cast<int>(name.size()), name.data(), static_cast<unsigned>(index),
                 static_cast<unsigned>(sub_index), data);
    return false;
  }
  return true;
}

bool R600SystemHardwareInterface::map_pdo(uint16_t node_id, uint16_t comm_index, uint16_t map_index, uint32_t cob_base,
                                          const std::vector<uint32_t>& entries,
                                          std::optional<uint8_t> transmission_type)
{
  // Disable
  if (!set_sdo(node_id, comm_index, 0x01, 0x80000000 | (cob_base + node_id), 4, "PDO COB-ID disable"))
    return false;

  // Clear count
  if (!set_sdo(node_id, map_index, 0x00, 0, 1, "PDO clear count"))
    return false;

  // Map entries
  for (size_t i = 0; i < entries.size(); ++i)
  {
    if (!set_sdo(node_id, map_index, static_cast<uint8_t>(i + 1), entries[i], 4, "PDO map entry"))
      return false;
  }

  // Set count
  if (!set_sdo(node_id, map_index, 0x00, static_cast<uint32_t>(entries.size()), 1, "PDO map count"))
    return false;

  // Set transmission type
  if (transmission_type && !set_sdo(node_id, comm_index, 0x02, *transmission_type, 1, "PDO transmission type"))
    return false;

  // Enable
  if (!set_sdo(node_id, comm_index, 0x01, cob_base + node_id, 4, "PDO COB-ID enable"))
    return false;

  return true;
}
}  // namespace r600_hardware_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(r600_hardware_interface::R600SystemHardwareInterface, hardware_interface::SystemInterface)
