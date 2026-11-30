// RobstrideMotor implementation. See robstride.h.

#include "internal/robstride.h"

#include <cstring>
#include <linux/can.h>
#include <sstream>

namespace xyber {

// Constructor

RobstrideMotor::RobstrideMotor(ActuatorType   type,
                               const std::string& name,
                               uint8_t            can_id)
    : type_(type), name_(name), can_id_(can_id) {
  // default MIT params, override with SetMitParam()
  if (type_ == ActuatorType::Robstride_00) {
    mit_param_ = MitParam ROBSTRIDE_00_MIT_MODE_DEFAULT_PARAM;
  } else if (type_ == ActuatorType::Robstride_02) {
    mit_param_ = MitParam ROBSTRIDE_02_MIT_MODE_DEFAULT_PARAM;
  } else if (type_ == ActuatorType::Robstride_05) {
    mit_param_ = MitParam ROBSTRIDE_05_MIT_MODE_DEFAULT_PARAM;
  }
}

// Buffer registration

void RobstrideMotor::SetDataFiled(uint8_t* send_base, uint8_t* recv_base) {
  const size_t offset = sizeof(CanFrame) * static_cast<size_t>(can_id_ - 1);
  send_slot_ = reinterpret_cast<CanFrame*>(send_base + offset);
  recv_slot_ = reinterpret_cast<CanFrame*>(recv_base + offset);

  // zero slots so TransmitAll() skips until first command
  std::memset(send_slot_, 0, sizeof(CanFrame));
  std::memset(recv_slot_, 0, sizeof(CanFrame));
}

// Motor limits per type

const RobstrideMotor::Limits& RobstrideMotor::GetLimits() const {
  // MIT encode ranges per model. Velocity ranges verified on hardware
  // against d(pos)/dt. RS05 torque range not re-measured.
  static const Limits kLimits00 = {
      .position = 4.0f * static_cast<float>(M_PI),
      .velocity = 33.0f,
      .torque   = 14.0f,
      .kp       = 500.0f,
      .kd       = 5.0f,
  };
  static const Limits kLimits02 = {
      .position = 4.0f * static_cast<float>(M_PI),
      .velocity = 44.0f,
      .torque   = 17.0f,
      .kp       = 500.0f,
      .kd       = 5.0f,
  };
  static const Limits kLimits05 = {
      .position = 4.0f * static_cast<float>(M_PI),
      .velocity = 50.0f,
      .torque   = 6.0f,
      .kp       = 500.0f,
      .kd       = 5.0f,
  };
  return (type_ == ActuatorType::Robstride_00) ? kLimits00 : (type_ == ActuatorType::Robstride_02) ? kLimits02 : kLimits05;
}

// Quantisation helpers

uint16_t RobstrideMotor::FloatToUint16(float x, float x_min, float x_max) {
  if (x < x_min) x = x_min;
  if (x > x_max) x = x_max;
  return static_cast<uint16_t>(((x - x_min) / (x_max - x_min)) * 65535.0f);
}

float RobstrideMotor::Uint16ToFloat(uint16_t x, float x_min, float x_max) {
  return x_min + (static_cast<float>(x) / 65535.0f) * (x_max - x_min);
}

// Low-level frame writers

void RobstrideMotor::WriteFrame(uint8_t        comm_type,
                                uint16_t       extra,
                                const uint8_t* data) {
  if (!send_slot_) return;

  send_slot_->can_id = (static_cast<uint32_t>(comm_type) << 24) |
                       (static_cast<uint32_t>(extra)      <<  8) |
                        static_cast<uint32_t>(can_id_)           |
                        CAN_EFF_FLAG;

  if (data) {
    std::memcpy(send_slot_->data, data, 8);
  } else {
    std::memset(send_slot_->data, 0, 8);
  }
}

void RobstrideMotor::WriteSetParamFloat(uint16_t index, float value) {
  uint8_t d[8] = {};
  d[0] = static_cast<uint8_t>(index & 0xFF);
  d[1] = static_cast<uint8_t>(index >> 8);
  /* d[2:3] = 0x00 (reserved) */
  std::memcpy(&d[4], &value, sizeof(float)); /* little-endian float */

  WriteFrame(COMM_SET_PARAM,
             static_cast<uint16_t>(MASTER_ID),   /* extra = master_id */
             d);
}

void RobstrideMotor::WriteSetParamInt(uint16_t index, uint8_t value) {
  uint8_t d[8] = {};
  d[0] = static_cast<uint8_t>(index & 0xFF);
  d[1] = static_cast<uint8_t>(index >> 8);
  d[4] = value;

  WriteFrame(COMM_SET_PARAM,
             static_cast<uint16_t>(MASTER_ID),
             d);
}

// One-shot command writers

void RobstrideMotor::RequestState(ActuatorState state) {
  if (state == ActuatorState::STATE_ENABLE) {
    WriteFrame(COMM_ENABLE,
               static_cast<uint16_t>(MASTER_ID));
  } else {
    // data[0] = 0: do not clear error
    uint8_t d[8] = {};
    WriteFrame(COMM_STOP,
               static_cast<uint16_t>(MASTER_ID),
               d);
  }
}

void RobstrideMotor::ClearError() {
  uint8_t d[8] = {};
  d[0] = 1;
  WriteFrame(COMM_STOP,
             static_cast<uint16_t>(MASTER_ID),
             d);
}

void RobstrideMotor::SetHomingPosition() {
  // set current position as zero
  uint8_t d[8] = {};
  d[0] = 1;
  WriteFrame(COMM_SET_ZERO,
             static_cast<uint16_t>(MASTER_ID),
             d);
}

void RobstrideMotor::SaveConfig() {
  // No flash-save command, config persists on the motor.
  if (send_slot_) std::memset(send_slot_, 0, sizeof(CanFrame));
}

void RobstrideMotor::SetMode(ActuatorMode mode) {
  // Motor must be disabled before changing mode.
  static constexpr uint8_t kModeMap[] = {
      RUN_MIT,       // MODE_MIT      = 0
      RUN_POS_PP,    // MODE_POSITION = 1
      RUN_VEL,       // MODE_VELOCITY = 2
      RUN_CURRENT,   // MODE_CURRENT  = 3
      RUN_SET_ZERO,  // MODE_ZERO     = 4
  };

  const uint8_t idx = static_cast<uint8_t>(mode);
  if (idx >= sizeof(kModeMap)) return;

  WriteSetParamInt(PARAM_RUN_MODE, kModeMap[idx]);

  /* Track internally so GetMode() returns the new mode immediately. */
  current_mode_ = mode;
}

// Periodic command writers

void RobstrideMotor::SetMitParam(MitParam param) {
  mit_param_ = param;
}

void RobstrideMotor::SetMitCmd(float pos, float vel,
                               float effort, float kp, float kd) {
  // torque in CAN ID [23:8], data = pos, vel, kp, kd (u16)
  const Limits& lim = GetLimits();

  const uint16_t toq_u16 = FloatToUint16(effort, -lim.torque,   lim.torque);
  const uint16_t pos_u16 = FloatToUint16(pos,    -lim.position, lim.position);
  const uint16_t vel_u16 = FloatToUint16(vel,    -lim.velocity, lim.velocity);
  const uint16_t kp_u16  = FloatToUint16(kp,     0.0f,          lim.kp);
  const uint16_t kd_u16  = FloatToUint16(kd,     0.0f,          lim.kd);

  uint8_t d[8];
  d[0] = static_cast<uint8_t>(pos_u16 >> 8);
  d[1] = static_cast<uint8_t>(pos_u16 & 0xFF);
  d[2] = static_cast<uint8_t>(vel_u16 >> 8);
  d[3] = static_cast<uint8_t>(vel_u16 & 0xFF);
  d[4] = static_cast<uint8_t>(kp_u16  >> 8);
  d[5] = static_cast<uint8_t>(kp_u16  & 0xFF);
  d[6] = static_cast<uint8_t>(kd_u16  >> 8);
  d[7] = static_cast<uint8_t>(kd_u16  & 0xFF);

  WriteFrame(COMM_MIT_CONTROL, toq_u16, d);
}

void RobstrideMotor::SetVelocity(float vel) {
  WriteSetParamFloat(PARAM_SPD_REF, vel);
}

void RobstrideMotor::SetPosition(float pos) {
  WriteSetParamFloat(PARAM_LOC_REF, pos);
}

void RobstrideMotor::SetEffort(float cur) {
  WriteSetParamFloat(PARAM_IQ_REF, cur);
}

// Feedback decoder

void RobstrideMotor::ParseFeedback() const {
  if (!recv_slot_) return;

  const uint32_t raw_id = recv_slot_->can_id;

  /* Skip if no valid EFF feedback has arrived yet (slot is zero-init). */
  if (!(raw_id & CAN_EFF_FLAG)) return;

  const uint32_t id_val   = raw_id & CAN_EFF_MASK;
  const uint8_t  comm     = static_cast<uint8_t>((id_val >> 24) & 0xFF);

  if (comm != COMM_FEEDBACK) return;   /* only decode type-2 feedback */

  // status: [15:14] mode, [13:8] fault flags
  const uint16_t extra       = static_cast<uint16_t>((id_val >> 8) & 0xFFFF);
  const uint8_t  status_mode = static_cast<uint8_t>((extra >> 14) & 0x03);
  error_flags_ = static_cast<uint8_t>((extra >> 8) & 0x3F); /* bits[13:8] */

  power_state_ = (status_mode == 2)
                     ? ActuatorState::STATE_ENABLE
                     : ActuatorState::STATE_DISABLE;

  const uint8_t* d = recv_slot_->data;
  const uint16_t pos_u16  = static_cast<uint16_t>((d[0] << 8) | d[1]);
  const uint16_t vel_u16  = static_cast<uint16_t>((d[2] << 8) | d[3]);
  const uint16_t toq_u16  = static_cast<uint16_t>((d[4] << 8) | d[5]);
  const uint16_t temp_u16 = static_cast<uint16_t>((d[6] << 8) | d[7]);

  const Limits& lim = GetLimits();
  position_    = Uint16ToFloat(pos_u16, -lim.position, lim.position);
  velocity_    = Uint16ToFloat(vel_u16, -lim.velocity, lim.velocity);
  torque_      = Uint16ToFloat(toq_u16, -lim.torque,   lim.torque);
  temperature_ = static_cast<float>(temp_u16) * 0.1f;
}

// State readers

ActuatorState RobstrideMotor::GetPowerState() const {
  ParseFeedback();
  return power_state_;
}

ActuatorMode RobstrideMotor::GetMode() const {
  return current_mode_;
}

float RobstrideMotor::GetTempure() const {
  ParseFeedback();
  return temperature_;
}

float RobstrideMotor::GetEffort() const {
  ParseFeedback();
  return torque_;
}

float RobstrideMotor::GetVelocity() const {
  ParseFeedback();
  return velocity_;
}

float RobstrideMotor::GetPosition() const {
  ParseFeedback();
  return position_;
}

std::string RobstrideMotor::GetErrorString() const {
  ParseFeedback();
  if (error_flags_ == 0) return "OK";

  std::ostringstream oss;
  if (error_flags_ & (1 << 5)) oss << "uncalibrated ";
  if (error_flags_ & (1 << 4)) oss << "hall_encoder_fault ";
  if (error_flags_ & (1 << 3)) oss << "magnetic_encoder_fault ";
  if (error_flags_ & (1 << 2)) oss << "over_temperature ";
  if (error_flags_ & (1 << 1)) oss << "over_current ";
  if (error_flags_ & (1 << 0)) oss << "under_voltage ";

  std::string result = oss.str();
  if (!result.empty() && result.back() == ' ') result.pop_back();
  return result;
}

}  // namespace xyber