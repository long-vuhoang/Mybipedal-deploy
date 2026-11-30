#pragma once

// SSD1306 OLED module: UI loop on AimRT executor, GPIO and stats on low-priority threads.

#include <atomic>
#include <memory>
#include <thread>
#include <vector>

#include "aimrt_module_cpp_interface/module_base.h"

#include "event_queue.h"
#include "shared_data.h"
#include "ui_renderer.h"
#include "oled_driver.hpp"

namespace mybipedal_deploy::oled_module {

class OledModule : public aimrt::ModuleBase {
 public:
  OledModule()           = default;
  ~OledModule() override = default;

  [[nodiscard]] aimrt::ModuleInfo Info() const override {
    return aimrt::ModuleInfo{.name = "OledModule"};
  }

  bool Initialize(aimrt::CoreRef core) override;
  bool Start() override;
  void Shutdown() override;

 private:
  // AimRT main loop (runs on executor)
  bool MainLoop();
  auto GetLogger() { return core_.GetLogger(); }
  // Background thread bodies
  void GpioThreadFunc();   ///< encoder + buttons → EventQueue
  void StatsThreadFunc();  ///< SBC stats → SharedData

  // Helpers
  void SetThreadLowestPriority(std::thread& t);

 private:
  // AimRT handles
  aimrt::CoreRef             core_;
  aimrt::executor::ExecutorRef executor_;
  std::vector<aimrt::channel::SubscriberRef> subs_;

  // OLED hardware
  std::unique_ptr<OledDriver> oled_;

  // Shared state
  SharedData  shared_data_;
  EventQueue  event_queue_;
  UIContext   ui_ctx_;

  // Background threads (lowest OS priority)
  std::thread gpio_thread_;
  std::thread stats_thread_;
  std::atomic<bool> run_flag_{true};

  // Config (loaded from YAML)
  std::string i2c_device_;
  uint8_t     oled_addr_{0x3C};
  std::chrono::seconds sleep_timeout_{30};

  // GPIO pin config (loaded from YAML or defaulting to Radxa 5B+ layout)
  std::string gpio_chip_encoder_{"gpiochip3"};
  unsigned    gpio_clk_{13};
  unsigned    gpio_dt_{15};
  unsigned    gpio_sw_{16};
  std::string gpio_chip_back_{"gpiochip4"};
  unsigned    gpio_back_{20};

  // Topic names (loaded from YAML)
  std::string sub_joint_state_topic_;
  std::string sub_imu_topic_;
  std::string sub_joy_topic_;
};

}  // namespace mybipedal_deploy::oled_module
