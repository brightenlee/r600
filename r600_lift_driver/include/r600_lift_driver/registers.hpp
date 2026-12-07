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

#ifndef R600_LIFT_DRIVER__REGISTERS_HPP_
#define R600_LIFT_DRIVER__REGISTERS_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

/**
 * \brief Protocol definitions of the Kinco iSMK integrated servo taken from the user manual
 */

// Modbus register map of the drive
// A Modbus address is a 4 digit hex number
// A 32 bit object takes two consecutive registers and the low word comes first
namespace reg
{
// Identity and diagnostics
inline constexpr int DEVICE_TYPE = 0x0400;         // U32, read only
inline constexpr int ENCODER_RESOLUTION = 0x7030;  // U32, holds 6410.03
inline constexpr int ERROR_STATE = 0x1F00;         // U16, read only
inline constexpr int EXTENDED_ERROR = 0x2000;      // U16, read only

// Control and status
inline constexpr int CONTROL_WORD = 0x3100;    // U16
inline constexpr int STATUS_WORD = 0x3200;     // U16
inline constexpr int OPERATION_MODE = 0x3500;  // I8

// Motion profile
inline constexpr int TARGET_POSITION = 0x4000;          // I32, inc
inline constexpr int PROFILE_SPEED = 0x4A00;            // U32, DEC
inline constexpr int PROFILE_ACCELERATION = 0x4B00;     // U32, DEC
inline constexpr int PROFILE_DECELERATION = 0x4C00;     // U32, DEC
inline constexpr int QUICK_STOP_DECELERATION = 0x3300;  // U32, DEC
inline constexpr int MAX_SPEED_RPM = 0x4900;            // U16, rpm

// Stop modes
inline constexpr int QUICK_STOP_MODE = 0x3400;     // I16
inline constexpr int SHUTDOWN_STOP_MODE = 0x3410;  // I16
inline constexpr int DISABLE_STOP_MODE = 0x3420;   // I16
inline constexpr int HALT_MODE = 0x3430;           // I16
inline constexpr int FAULT_STOP_MODE = 0x3440;     // I16

// Digital inputs
inline constexpr int DIN1_FUNCTION = 0x0830;  // U16
inline constexpr int DIN2_FUNCTION = 0x0840;  // U16
inline constexpr int DIN3_FUNCTION = 0x0850;  // U16
inline constexpr int DIN4_FUNCTION = 0x0860;  // U16
inline constexpr int DIN5_FUNCTION = 0x0870;  // U16
inline constexpr int DIN6_FUNCTION = 0x0880;  // U16
inline constexpr int DIN7_FUNCTION = 0x0890;  // U16

// Holding brake
inline constexpr int DOUT5_FUNCTION = 0x0930;     // U16, holds 2010.13
inline constexpr int ADDITIONAL_DEVICE = 0x7170;  // U8, holds 6410.17

// Velocity loop gains
inline constexpr int KVP = 0x6310;     // U16, velocity loop proportional
inline constexpr int KVI = 0x6320;     // U16, velocity loop integral
inline constexpr int KVI_32 = 0x6370;  // U16, a thirty second of KVI for fine steps

// Position loop gains
inline constexpr int KPP = 0x6810;  // I16, position loop proportional

// Feedback
inline constexpr int ACTUAL_POSITION = 0x3700;  // I32, inc

// Load
inline constexpr int MOTOR_OVERLOAD_LEVEL = 0x2A00;  // U8, motor I2t utilization in percent
}  // namespace reg

// Control word bits
namespace control_word
{
inline constexpr uint16_t DISABLE_VOLTAGE = 0x0000;  // Switch off from any state, the quick stop included
inline constexpr uint16_t SHUTDOWN = 0x0006;         // Release the shaft
inline constexpr uint16_t ENABLE = 0x000F;           // Lock the shaft
inline constexpr uint16_t FAULT_RESET = 0x0086;      // A rising edge on bit 7 clears the fault
inline constexpr uint16_t ABSOLUTE_ARMED = 0x002F;
inline constexpr uint16_t ABSOLUTE_TRIGGER = 0x003F;  // A rising edge on bit 4 starts the move
}  // namespace control_word

// Values of OPERATION_MODE
namespace operation_mode
{
inline constexpr uint16_t POSITION = 1;
}  // namespace operation_mode

// Values of the stop mode registers
namespace stop_mode
{
inline constexpr uint16_t WITHOUT_CONTROL = 0;      // With a brake, close it at once while the speed is brought to zero
inline constexpr uint16_t QUICK_RAMP_THEN_OFF = 2;  // Decelerate at the quick stop rate, then the brake holds
}  // namespace stop_mode

// Values of HALT_MODE
namespace halt_mode
{
inline constexpr uint16_t QUICK_RAMP = 2;  // Decelerate at the quick stop rate, the servo stays on
}  // namespace halt_mode

// Status word bits
namespace status_bits
{
inline constexpr uint16_t OPERATION_ENABLED = 1u << 2;
inline constexpr uint16_t FAULT = 1u << 3;
inline constexpr uint16_t QUICK_STOP = 1u << 5;
inline constexpr uint16_t TARGET_REACHED = 1u << 10;
}  // namespace status_bits

// Drive states in the status word under MASK, SWITCH_ON_DISABLED uses its own mask
namespace drive_state
{
inline constexpr uint16_t MASK = 0x006F;
inline constexpr uint16_t SWITCH_ON_DISABLED_MASK = 0x004F;
inline constexpr uint16_t SWITCH_ON_DISABLED = 0x0040;
inline constexpr uint16_t READY_TO_SWITCH_ON = 0x0021;
inline constexpr uint16_t OPERATION_ENABLED = 0x0027;
inline constexpr uint16_t QUICK_STOP_ACTIVE = 0x0007;
}  // namespace drive_state

// Functions that can be given to a digital input
namespace din_function
{
inline constexpr uint16_t NONE = 0x0000;  // No function
}  // namespace din_function

// Functions that can be given to a digital output
namespace dout_function
{
inline constexpr uint16_t MOTOR_BRAKE = 0x0010;
}  // namespace dout_function

// Values of ADDITIONAL_DEVICE
namespace additional_device
{
inline constexpr uint16_t BRAKE = 1;  // The drive keeps the shaft powered until the brake has closed
}  // namespace additional_device

// What every bit of the two alarm words means
namespace alarm_bits
{
inline constexpr const char* ERROR_BITS[16] = {
  nullptr,  // extended error is in the other word
  "encoder communication",
  "encoder internal",
  "encoder crc",
  "driver temperature",
  "overvoltage",
  "undervoltage",
  "overcurrent",
  "chop resistor",
  "following error",
  "low logic voltage",
  "motor or driver iit",
  "overfrequency",
  "motor temperature",
  "encoder information",
  "eeprom data",
};

inline constexpr const char* EXTENDED_ERROR_BITS[16] = {
  "current sensor",
  "watchdog",
  "wrong interrupt",
  "mcu id",
  "motor configuration",
  nullptr,
  nullptr,
  nullptr,
  "external enable",
  "positive limit",
  "negative limit",
  "spi internal",
  "can abort connection",
  "closed loop direction",
  "master abz",
  "master counting",
};

/**
 * \brief Turn the two alarm words into something that can be read in a log or a result message
 * \param error contents of ERROR_STATE
 * \param extended_error contents of EXTENDED_ERROR
 * \return comma separated alarm names, or a note that nothing is raised
 */
inline std::string describe(uint16_t error, uint16_t extended_error)
{
  std::string text;

  auto append = [&text](const char* name) {
    if (name == nullptr)
      return;

    if (!text.empty())
      text += ", ";

    text += name;
  };

  for (int bit = 0; bit < 16; ++bit)
  {
    if (error & (1u << bit))
      append(ERROR_BITS[bit]);
  }

  for (int bit = 0; bit < 16; ++bit)
  {
    if (extended_error & (1u << bit))
      append(EXTENDED_ERROR_BITS[bit]);
  }

  if (!text.empty())
    return text;

  return (error != 0 || extended_error != 0) ? "unknown alarm" : "no alarm";
}
}  // namespace alarm_bits

// Conversion between engineering units and the internal DEC units of the drive
namespace unit
{
inline constexpr int32_t ENCODER_RESOLUTION = 10000;

// Largest value that fits in a 32 bit register
inline constexpr double DEC_MAX = 4294967295.0;

/**
 * \brief Convert a motor shaft speed into the internal DEC units of the drive
 * \param rpm speed at the motor shaft
 * \return rpm x 512 x encoder resolution / 1875, clamped to what a 32 bit register holds
 */
inline uint32_t rpm_to_dec(double rpm)
{
  const double dec = rpm * 512.0 * static_cast<double>(ENCODER_RESOLUTION) / 1875.0;
  return static_cast<uint32_t>(std::llround(std::clamp(dec, 0.0, DEC_MAX)));
}

/**
 * \brief Convert a motor shaft acceleration into the internal DEC units of the drive
 * \param rps2 acceleration at the motor shaft in revolutions per second squared
 * \return rps2 x 65536 x encoder resolution / 4000000, clamped to what a 32 bit register holds
 */
inline uint32_t rps2_to_dec(double rps2)
{
  const double dec = rps2 * 65536.0 * static_cast<double>(ENCODER_RESOLUTION) / 4000000.0;
  return static_cast<uint32_t>(std::llround(std::clamp(dec, 0.0, DEC_MAX)));
}

/**
 * \brief Convert a motor shaft acceleration into the internal DEC units of the drive
 * \param rpm_s acceleration at the motor shaft in rpm per second
 * \return the same ramp in DEC, clamped to what a 32 bit register holds
 */
inline uint32_t rpm_s_to_dec(double rpm_s)
{
  return rps2_to_dec(rpm_s / 60.0);
}
}  // namespace unit

#endif  // R600_LIFT_DRIVER__REGISTERS_HPP_
