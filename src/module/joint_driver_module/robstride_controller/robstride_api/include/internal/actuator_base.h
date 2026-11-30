// Abstract actuator. Each actuator owns a 12-byte CanFrame slot in the
// CanBus send/recv buffers at offset (id-1)*sizeof(CanFrame).
// No internal locking: CanBus holds send_mtx_ / recv_mtx_.

#pragma once

#include <cstdint>
#include <string>

#include "common_type.h"

namespace xyber {

class Actuator {
 public:
  virtual ~Actuator() = default;

  /* Identity */
  virtual uint8_t           GetId()   const = 0;
  virtual const std::string& GetName() const = 0;
  virtual ActuatorType       GetType() const = 0;

  /* Buffer registration (called once by CanBus::RegisterActuator) */
  // Point send/recv slots into CanBus buffers.
  virtual void SetDataFiled(uint8_t* send_base, uint8_t* recv_base) = 0;

  /* One-shot command writers (called by CanBus via SendOnce) */
  virtual void RequestState(ActuatorState state) = 0;  ///< Enable / Disable
  virtual void ClearError()                      = 0;
  virtual void SetHomingPosition()               = 0;
  virtual void SaveConfig()                      = 0;
  virtual void SetMode(ActuatorMode mode)        = 0;

  /* Periodic command writers (called under send_mtx_) */
  virtual void SetMitParam(MitParam param)                                  = 0;
  virtual void SetMitCmd(float pos, float vel,
                         float effort, float kp, float kd)                 = 0;
  virtual void SetEffort(float cur)                                         = 0;
  virtual void SetVelocity(float vel)                                       = 0;
  virtual void SetPosition(float pos)                                       = 0;

  /* State readers (called under recv_mtx_) */
  virtual ActuatorState GetPowerState() const = 0;
  virtual ActuatorMode  GetMode()       const = 0;
  virtual float         GetTempure()    const = 0;  ///< °C
  virtual std::string   GetErrorString() const = 0;
  virtual float         GetEffort()     const = 0;  ///< Nm
  virtual float         GetVelocity()   const = 0;  ///< rad/s
  virtual float         GetPosition()   const = 0;  ///< rad
};

}  // namespace xyber