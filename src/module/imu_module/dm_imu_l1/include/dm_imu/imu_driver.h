#pragma once

#include "imu_types.h"

#include <string>
#include <thread>
#include <atomic>
#include <vector>
#include <cstdint>
#include <functional>

namespace dm_imu {

// DM-IMU-L1 serial driver.
// Push: setObsCallback() then open(). Pull: getObs() (seqlock, non-blocking).

class ImuDriver {
public:
    using ObsCallback = std::function<void(const ImuObservation&)>;

    explicit ImuDriver(const std::string& port = "/dev/ttyACM0",
                       int                baud = 921600);
    ~ImuDriver();

    // Lifecycle

    // configure_imu: enable all channels at 1 kHz
    // rt_name / rt_priority / bind_cpu: reader thread settings, empty or -1 to skip
    bool open(bool configure_imu,
              const std::string& rt_name,
              int                rt_priority,
              int                bind_cpu);
    void close();
    bool isOpen() const;

    // Must be set before open(). Called from reader thread every `every_n` ticks.
    void setObsCallback(ObsCallback cb, uint32_t every_n = 1);


    bool           getObs(ImuObservation& out) const noexcept;
    ImuObservation getObs()                    const noexcept;

    // Shortcuts
    float pitchRad()  const noexcept;
    float rollRad()   const noexcept;
    float yawRad()    const noexcept;
    float pitchRate() const noexcept;
    float rollRate()  const noexcept;
    float yawRate()   const noexcept;
    
    // Stats
    struct Stats {
        uint64_t ticks_total    {0};
        uint64_t ticks_published{0};
        uint64_t frames_crc_err {0};
        uint64_t frames_dropped {0};
    };
    Stats getStats() const noexcept;

    // IMU configuration
    void configureForLocomotion(int hz = 1000, uint8_t temp_c = 0);
    void enterSettingMode();   void exitSettingMode();
    void turnOnAccel();        void turnOffAccel();
    void turnOnGyro();         void turnOffGyro();
    void turnOnEuler();        void turnOffEuler();
    void turnOnQuat();         void turnOffQuat();
    void setOutputHz(int hz);  void setOutput1000Hz();
    void enableTempControl();  void disableTempControl();
    void setTargetTemp(uint8_t c);
    void saveParams();
    void zeroAngle();
    void restartImu();
    void calibrateGyro();
    void calibrateAccel6Face();

private:
    bool openSerial();
    void closeSerial();
    void writeBytes(const uint8_t* buf, size_t len);
    void sendCmd(const uint8_t* cmd, size_t len, int n = 5, int ms = 10);

    void readerLoop();
    void processBuffer();
    static uint16_t frameLen(uint8_t rid) noexcept;
    bool  parseFrame(const uint8_t* frame, uint16_t len) noexcept;
    void  commitTick() noexcept;

    static uint64_t monotonicNs() noexcept;

    // Seqlock (cache line 1)
    alignas(64) mutable std::atomic<uint32_t> obs_ver_{0};

    // Published observation (cache line 2 = 64B)
    ImuObservation obs_{};

    // Pending tick, reader thread only (cache line 3)
    alignas(64) struct {
        float acc_x, acc_y, acc_z;
        float gyr_x, gyr_y, gyr_z;
        float qw, qx, qy, qz;
        bool  has_accel : 1;
        bool  has_gyro  : 1;
        bool  has_quat  : 1;
    } pending_{};

    uint32_t tick_counter_{0};
    uint32_t seq_counter_ {0};

    // Stats (cache line 4)
    alignas(64) mutable std::atomic<uint64_t> stat_ticks_total_{0};
    std::atomic<uint64_t> stat_ticks_pub_{0};
    std::atomic<uint64_t> stat_crc_err_  {0};
    std::atomic<uint64_t> stat_dropped_  {0};

    ObsCallback obs_cb_;
    uint32_t    cb_every_n_{1};

    std::string port_;
    int         baud_;
    int         fd_{-1};
    std::thread       reader_thread_;
    std::atomic<bool> stop_flag_{false};
    std::vector<uint8_t> buf_;
};

} // namespace dm_imu