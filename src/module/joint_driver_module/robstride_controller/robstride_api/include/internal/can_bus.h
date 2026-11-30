// One SocketCAN interface, up to 3 Robstride actuators (29-bit EFF IDs).
// Feedback motor_id is at bits [15:8] of the CAN ID.
// Periodic commands are sent every cycle by TransmitAll().
// One-shot commands go through SendOnce() and are sent once.

#pragma once

#include <array>
#include <functional>
#include <linux/can.h>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

#include "actuator_base.h"
#include "common_type.h"
#include "internal/common_utils.h"
#include "socket_can.h"

namespace xyber {

inline constexpr uint8_t MAX_ACTUATORS_PER_BUS = 4;

// Each slot must be sizeof(CanFrame) = 12 bytes.
static_assert(sizeof(CanFrame) == 12,
              "CanFrame must be exactly 12 bytes (#pragma pack(1)).");

class CanBus {
 public:
  explicit CanBus(const std::string& interface);
  ~CanBus();

  CanBus(const CanBus&)            = delete;
  CanBus& operator=(const CanBus&) = delete;

  /* Registration */
  bool RegisterActuator(Actuator* actr);
  Actuator*          GetActuator(const std::string& name);
  bool               HasActuator(const std::string& name) const;
  const std::string& GetInterface() const { return interface_; }

  /* Control-loop interface */
  void TransmitAll();

  /* Actuator API (all thread-safe) */
  bool EnableAll();
  bool DisableAll();
  bool EnableActuator(const std::string& name);
  bool DisableActuator(const std::string& name);

  void          ClearError(const std::string& name);
  void          SetHomingPosition(const std::string& name);
  void          SaveConfig(const std::string& name);

  float         GetTempure(const std::string& name);
  std::string   GetErrorString(const std::string& name);
  ActuatorState GetPowerState(const std::string& name);

  bool          SetMode(const std::string& name, ActuatorMode mode);
  ActuatorMode  GetMode(const std::string& name);

  void  SetEffort(const std::string& name, float cur);
  float GetEffort(const std::string& name);
  void  SetVelocity(const std::string& name, float vel);
  float GetVelocity(const std::string& name);
  void  SetPosition(const std::string& name, float pos);
  float GetPosition(const std::string& name);

  void SetMitParam(const std::string& name, MitParam param);
  void SetMitCmd(const std::string& name, float pos, float vel,
                 float effort, float kp, float kd);

 private:
  void SendOnce(Actuator* actr, const std::function<void()>& cmd_fn);

  std::string                interface_;
  std::shared_ptr<SocketCAN> socket_can_;

  // 3 slots x 12 bytes
  alignas(8) std::array<uint8_t, MAX_ACTUATORS_PER_BUS * sizeof(CanFrame)> send_buf_{};
  alignas(8) std::array<uint8_t, MAX_ACTUATORS_PER_BUS * sizeof(CanFrame)> recv_buf_{};

  std::unordered_map<std::string, Actuator*> actuator_by_name_;
  std::unordered_map<uint8_t,     Actuator*> actuator_by_id_;

  mutable std::mutex send_mtx_;
  mutable std::mutex recv_mtx_;
};

}  // namespace xyber