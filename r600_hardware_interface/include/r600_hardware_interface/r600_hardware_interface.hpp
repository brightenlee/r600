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

#ifndef R600_HARDWARE_INTERFACE__R600_HARDWARE_INTERFACE_HPP_
#define R600_HARDWARE_INTERFACE__R600_HARDWARE_INTERFACE_HPP_

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/types.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/empty.hpp"
#include "r600_interfaces/msg/robot_feedback.hpp"

using RobotFeedbackMsg = r600_interfaces::msg::RobotFeedback;

namespace r600_hardware_interface
{
class R600SystemHardwareInterface : public hardware_interface::SystemInterface
{
  enum class FaultResetState : uint8_t
  {
    IDLE = 0,
    DISABLE_DI,
    FAULT_RESET,
    RESTORE_DI,
    ENABLE_OPERATION
  };

public:
  RCLCPP_SHARED_PTR_DEFINITIONS(R600SystemHardwareInterface)

  hardware_interface::CallbackReturn
  on_init(const hardware_interface::HardwareComponentInterfaceParams& params) override;

  hardware_interface::CallbackReturn
  on_configure([[maybe_unused]] const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::CallbackReturn
  on_activate([[maybe_unused]] const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::CallbackReturn
  on_deactivate([[maybe_unused]] const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::CallbackReturn
  on_cleanup([[maybe_unused]] const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::return_type read([[maybe_unused]] const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;

  hardware_interface::return_type write([[maybe_unused]] const rclcpp::Time& time,
                                        [[maybe_unused]] const rclcpp::Duration& period) override;

  /**
   * \brief Publish the latest status / error / digital-input snapshot
   */
  void publish_feedback();

  /**
   * \brief Send a CANopen NMT command on COB-ID 0x000
   * \param command 0x01=start, 0x02=stop, 0x80=pre-op, 0x81=reset node, 0x82=reset comm
   * \param node_id target node (0 = all nodes)
   * \return true on socket write success
   */
  bool nmt_command(uint8_t command, uint8_t node_id);

  /**
   * \brief Send an expedited SDO download (write) and wait for the matching response or abort
   * \param node_id target CANopen node
   * \param index object dictionary index
   * \param sub_index object dictionary sub-index
   * \param data value to write (1 / 2 / 4 bytes used per data_len)
   * \param data_len 1, 2, or 4 bytes
   * \param max_retries clamped to [1, SDO_MAX_RETRIES]
   * \return true on confirmed write (0x60 response); false on abort, mismatch, or retries exhausted
   */
  bool send_sdo(uint16_t node_id, uint16_t index, uint8_t sub_index, uint32_t data, uint8_t data_len,
                uint8_t max_retries = 3);

  /**
   * \brief send_sdo wrapper that emits a descriptive label on failure
   * \param node_id target CANopen node
   * \param index object dictionary index
   * \param sub_index object dictionary sub-index
   * \param data value to write
   * \param data_len 1, 2, or 4 bytes
   * \param name human-readable label for error logs (e.g., "Acceleration")
   * \param max_retries clamped to [1, SDO_MAX_RETRIES]
   * \return true on confirmed write
   */
  bool set_sdo(uint16_t node_id, uint16_t index, uint8_t sub_index, uint32_t data, uint8_t data_len,
               std::string_view name, uint8_t max_retries = 3);

  /**
   * \brief Configure a PDO via the standard CANopen sequence
   * \param node_id target CANopen node
   * \param comm_index Communication Parameter object (e.g., 0x1400 RPDO1, 0x1800 TPDO1)
   * \param map_index Mapping Parameter object (e.g., 0x1600 RPDO1, 0x1A00 TPDO1)
   * \param cob_base COB-ID base; OR'd with node_id to form the PDO COB-ID
   * \param entries 32-bit mapping entries built via pdo_map_entry()
   * \param transmission_type PDO transmission type (e.g., 0x01 = sync, 0xFF = async); std::nullopt keeps the
   *        drive's current value
   * \return true if every SDO in the sequence succeeded
   */
  bool map_pdo(uint16_t node_id, uint16_t comm_index, uint16_t map_index, uint32_t cob_base,
               const std::vector<uint32_t>& entries, std::optional<uint8_t> transmission_type);

  /**
   * \brief Pack a PDO mapping entry: idx(16) | sub(8) | bits(8)
   * \param idx OD index of the mapped object
   * \param sub OD sub-index of the mapped object
   * \param bits bit-length of the entry (e.g., 16, 32)
   * \return packed 32-bit mapping word
   */
  static inline uint32_t pdo_map_entry(uint16_t idx, uint8_t sub, uint8_t bits)
  {
    return (static_cast<uint32_t>(idx) << 16) | (static_cast<uint32_t>(sub) << 8) | (static_cast<uint32_t>(bits));
  }

private:
  // ROS2 interfaces
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_fault_reset_;
  rclcpp::Publisher<RobotFeedbackMsg>::SharedPtr pub_robot_;
  std::shared_ptr<realtime_tools::RealtimePublisher<RobotFeedbackMsg>> rp_robot_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex publisher_mutex_;

  // SocketCAN interface
  int can_sock_{ -1 };
  int sdo_sock_{ -1 };
  std::string interface_name_;
  std::vector<uint8_t> tpdo1_received_, tpdo2_received_;

  // Cached state/command interface keys
  std::vector<std::string> position_state_keys_;
  std::vector<std::string> velocity_state_keys_;
  std::vector<std::string> effort_state_keys_;
  std::vector<std::string> velocity_command_keys_;

  // Robot parameters
  double acceleration_{ 0.0 };
  double deceleration_{ 0.0 };

  // Feedback interfaces
  std::mutex feedback_mutex_;
  std::vector<uint16_t> status_word_;
  std::vector<uint16_t> error_code_;
  std::vector<uint32_t> digital_inputs_;
  std::vector<uint16_t> status_word_snapshot_;
  std::vector<uint32_t> digital_inputs_snapshot_;

  std::atomic<bool> fault_reset_requested_{ false };
  std::atomic<FaultResetState> fault_reset_state_;
  uint16_t fault_reset_node_id_{ 1 };

  std::vector<bool> first_read_;
  std::vector<int32_t> previous_encoder_values_;
  bool time_initialized_{ false };
  double max_elapsed_time_{ 0.0 };
  std::chrono::steady_clock::time_point warmup_time_{ std::chrono::steady_clock::time_point::min() };
  std::chrono::steady_clock::time_point last_read_time_{ std::chrono::steady_clock::time_point::min() };
  std::chrono::steady_clock::time_point last_heartbeat_time_{ std::chrono::steady_clock::time_point::min() };
};
}  // namespace r600_hardware_interface

#endif  // R600_HARDWARE_INTERFACE__R600_HARDWARE_INTERFACE_HPP_
