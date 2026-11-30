// XyberController: singleton facade over CanDevice (SocketCAN).

#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <string>

#include "common_type.h"

namespace xyber {

inline constexpr uint8_t CONTROLLER_MAX_CAN_BUSES = 4;

class XyberController {
 public:
  /* Singleton – non-copyable, non-assignable */
  XyberController(const XyberController&) = delete;
  void operator=(const XyberController&) = delete;
  virtual ~XyberController();

  /** @brief Get (or lazily create) the singleton instance. */
  static XyberController* GetInstance();

  /** @brief Return version string "major.minor.patch". */
  std::string GetVersion();

  /* Configuration (call before Start()) */

  // interfaces: 4 names, "" for unused buses.
  bool CreateDevice(const std::string& name,
                    std::array<std::string, CONTROLLER_MAX_CAN_BUSES> interfaces);

  // bus_idx: 0..3, can_id: 1..3
  bool AttachActuator(const std::string& device_name,
                      uint8_t            bus_idx,
                      ActuatorType       type,
                      const std::string& actr_name,
                      uint8_t            can_id);

  // Call before Start(). -1 to skip.
  bool SetRealtime(int rt_priority, int bind_cpu);

  /**
   * @brief Start all device control loops.
   * @param cycle_ns  TX period in nanoseconds (default 1 ms).
   */
  bool Start(uint64_t cycle_ns = 1'000'000);

  /** @brief Stop all device control loops and join threads. */
  void Stop();

 public: /* Actuator API  */

  bool EnableAllActuator();
  bool EnableActuator(const std::string& name);
  bool DisableAllActuator();
  bool DisableActuator(const std::string& name);

  // Temperature in deg C.
  float GetTempure(const std::string& name);

  ActuatorState GetPowerState(const std::string& name);
  ActuatorMode  GetMode(const std::string& name);

  /** @return Torque in Nm. */
  float GetEffort(const std::string& name);

  /** @return Angular velocity in rad/s. */
  float GetVelocity(const std::string& name);

  /** @return Position in rad. */
  float GetPosition(const std::string& name);

  /** @brief Set the homing position for an actuator. */
  void SetHomingPosition(const std::string& name);

  /** @brief Override the MIT parameter set for an actuator. */
  void SetMitParam(const std::string& name, MitParam param);

  // MIT command: pos (rad), vel (rad/s), effort (Nm), kp, kd.
  void SetMitCmd(const std::string& name,
                 float pos, float vel, float effort, float kp, float kd);

 protected:
  XyberController();

 private:
  std::atomic_bool is_running_{false};
  int rt_priority_ = -1;
  int bind_cpu_    = -1;

  static XyberController* instance_;
};

using XyberControllerPtr = std::shared_ptr<XyberController>;

}  // namespace xyber