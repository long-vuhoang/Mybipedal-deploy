#pragma once
#include <cstdint>
#include <cmath>
#include <chrono>

namespace dm_imu {

// ImuObservation: 64 bytes, one cache line.
// First 10 floats: [qw qx qy qz | gyr_xyz | acc_xyz]

struct alignas(64) ImuObservation {
    // EKF quaternion
    float qw{1.f};
    float qx{0.f};
    float qy{0.f};
    float qz{0.f};

    // Angular velocity (rad/s)
    float gyr_x{0.f};   // roll-rate  (body X)
    float gyr_y{0.f};   // pitch-rate (body Y)
    float gyr_z{0.f};   // yaw-rate   (body Z)

    // Linear acceleration (m/s^2)
    float acc_x{0.f};
    float acc_y{0.f};
    float acc_z{0.f};

    uint64_t timestamp_ns{0};   // CLOCK_MONOTONIC_RAW

    uint32_t seq{0};   // seq != prev+1 means dropped tick

    uint8_t valid{0};

    uint8_t _pad[11]{};   // pad to 64 bytes

    // Euler angles from quaternion
    float pitch_rad() const noexcept {
        float s = 2.f * (qw*qy - qz*qx);
        if (s >=  1.f) return  1.5707963f;
        if (s <= -1.f) return -1.5707963f;
        return std::asin(s);
    }
    float roll_rad() const noexcept {
        return std::atan2(2.f*(qw*qx + qy*qz),
                          1.f - 2.f*(qx*qx + qy*qy));
    }
    float yaw_rad() const noexcept {
        return std::atan2(2.f*(qw*qz + qx*qy),
                          1.f - 2.f*(qy*qy + qz*qz));
    }
    float accel_norm() const noexcept {
        return std::sqrt(acc_x*acc_x + acc_y*acc_y + acc_z*acc_z);
    }
};
static_assert(sizeof(ImuObservation)  == 64);
static_assert(alignof(ImuObservation) == 64);

// Protocol constants

inline constexpr uint8_t  FRAME_HDR0     = 0x55;
inline constexpr uint8_t  FRAME_HDR1     = 0xAA;
inline constexpr uint8_t  FRAME_TAIL     = 0x0A;
inline constexpr uint16_t FRAME_LEN_STD  = 19;
inline constexpr uint16_t FRAME_LEN_QUAT = 23;
inline constexpr uint8_t  RID_ACCEL      = 0x01;
inline constexpr uint8_t  RID_GYRO       = 0x02;
inline constexpr uint8_t  RID_EULER      = 0x03;   // received but discarded
inline constexpr uint8_t  RID_QUAT       = 0x04;

} // namespace dm_imu