// IMU demo and getObs() latency benchmark.
// Usage: sudo ./dm_imu_demo [port] [baud] [--no-config] [--bench]
// #include "dm_imu/imu_driver.h"

// #include <iostream>
// #include <iomanip>
// #include <csignal>
// #include <atomic>
// #include <thread>
// #include <chrono>
// #include <string>
// #include <cstring>
// #include <cmath>
// #include <numeric>
// #include <algorithm>
// #include <vector>
// #include <time.h>

// static std::atomic<bool> g_running{true};
// static void sigHandler(int) { g_running.store(false); }

// static uint64_t nowNs() noexcept {
//     struct timespec t{};
//     ::clock_gettime(CLOCK_MONOTONIC_RAW, &t);
//     return static_cast<uint64_t>(t.tv_sec)*1'000'000'000ULL + t.tv_nsec;
// }

// // Wait for a new tick (poll until seq changes)
// // Returns wait time in ns
// static uint64_t waitForNewObs(dm_imu::ImuDriver& imu,
//                                dm_imu::ImuObservation& out) noexcept
// {
//     dm_imu::ImuObservation cur{};
//     imu.getObs(cur);
//     uint32_t old_seq = cur.seq;

//     uint64_t t0 = nowNs();
//     do {
//         imu.getObs(out);
//     } while (out.seq == old_seq);
//     return nowNs() - t0;
// }

// static void printStats(std::vector<double>& v, const char* label,
//                        const char* unit = "ns")
// {
//     if (v.empty()) return;
//     std::sort(v.begin(), v.end());
//     double sum  = std::accumulate(v.begin(), v.end(), 0.0);
//     double mean = sum / v.size();
//     double var  = 0;
//     for (auto x : v) var += (x-mean)*(x-mean);
//     double sd   = std::sqrt(var / v.size());
//     double p50  = v[v.size()*50/100];
//     double p99  = v[v.size()*99/100];
//     double p999 = v[v.size()*999/1000 < v.size() ? v.size()*999/1000 : v.size()-1];

//     std::cout << std::fixed << std::setprecision(1);
//     std::cout << "  " << label << ":\n"
//               << "    mean=" << mean << unit
//               << "  sd=" << sd
//               << "  p50=" << p50
//               << "  p99=" << p99
//               << "  p99.9=" << p999
//               << "  min=" << v.front()
//               << "  max=" << v.back()
//               << "  n=" << v.size() << "\n";
// }

// static void runBench(dm_imu::ImuDriver& imu)
// {
//     constexpr int N = 2000;
//     std::cout << "Benchmarking " << N << " samples...\n\n";

//     // Test A: getObs() copy latency
//     std::vector<double> getobs_ns;
//     getobs_ns.reserve(N);
//     for (int i = 0; i < N; ++i) {
//         dm_imu::ImuObservation obs{};
//         uint64_t t0 = nowNs();
//         imu.getObs(obs);
//         uint64_t t1 = nowNs();
//         getobs_ns.push_back(static_cast<double>(t1 - t0));
//         (void)obs;
//     }

//     // Test B: wait-for-new-tick latency
//     std::vector<double> wait_ns, interval_ns;
//     wait_ns.reserve(1000);
//     interval_ns.reserve(1000);
//     uint64_t prev_ts = 0;

//     for (int i = 0; i < 1000 && g_running.load(); ++i) {
//         dm_imu::ImuObservation obs{};
//         uint64_t w = waitForNewObs(imu, obs);
//         wait_ns.push_back(static_cast<double>(w));

//         if (prev_ts && obs.timestamp_ns > prev_ts) {
//             interval_ns.push_back(static_cast<double>(obs.timestamp_ns - prev_ts));
//         }
//         prev_ts = obs.timestamp_ns;
//     }

//     // Test C: seqlock under writer contention
//     std::atomic<bool> bench_stop{false};
//     volatile uint64_t sink = 0;   // prevent dead-code elimination

//     std::vector<double> contended_ns;
//     contended_ns.reserve(N);

//     // 2 reader threads to create contention
//     std::thread r1([&](){
//         dm_imu::ImuObservation o{};
//         while (!bench_stop.load(std::memory_order_relaxed)) {
//             imu.getObs(o); sink = o.seq;
//         }
//     });
//     std::thread r2([&](){
//         dm_imu::ImuObservation o{};
//         while (!bench_stop.load(std::memory_order_relaxed)) {
//             imu.getObs(o); sink = o.seq;
//         }
//     });

//     for (int i = 0; i < N; ++i) {
//         dm_imu::ImuObservation obs{};
//         uint64_t t0 = nowNs();
//         imu.getObs(obs);
//         uint64_t t1 = nowNs();
//         contended_ns.push_back(static_cast<double>(t1 - t0));
//     }
//     bench_stop.store(true);
//     r1.join(); r2.join();

//     // Print results
//     std::cout << "A. getObs() copy (no contention):\n";
//     printStats(getobs_ns, "latency");

//     std::cout << "\nB. wait-for-new-tick (USB+OS delivery latency):\n";
//     printStats(wait_ns,      "wait time");
//     printStats(interval_ns,  "tick interval (ideal=1000000ns)");

//     std::cout << "\nC. getObs() under 2-reader contention:\n";
//     printStats(contended_ns, "latency");

//     auto st = imu.getStats();
//     std::cout << "\nStats: ticks=" << st.ticks_total
//               << "  crc_err=" << st.frames_crc_err
//               << "  dropped=" << st.frames_dropped << "\n";
// }

// static void printObs(const dm_imu::ImuObservation& obs, uint64_t n)
// {
//     std::cout << std::fixed << std::setprecision(4);
//     std::cout << "  #" << n << " (seq=" << obs.seq << ")  \n";
//     std::cout << "  Quat    │ w=" << std::setw(8) << obs.qw
//               << " x=" << std::setw(8) << obs.qx
//               << " y=" << std::setw(8) << obs.qy
//               << " z=" << std::setw(8) << obs.qz << '\n';
//     std::cout << "  Gyro r/s│ x=" << std::setw(8) << obs.gyr_x
//               << " y=" << std::setw(8) << obs.gyr_y
//               << " z=" << std::setw(8) << obs.gyr_z << '\n';
//     std::cout << "  Accel   │ x=" << std::setw(8) << obs.acc_x
//               << " y=" << std::setw(8) << obs.acc_y
//               << " z=" << std::setw(8) << obs.acc_z << '\n';
//     std::cout << std::setprecision(2);
//     std::cout << "  pitch=" << std::setw(6) << obs.pitch_rad() * 57.2958f << "\xb0"
//               << "  roll="  << std::setw(6) << obs.roll_rad()  * 57.2958f << "\xb0"
//               << "  yaw="   << std::setw(7) << obs.yaw_rad()   * 57.2958f << "\xb0\n";
// }

// int main(int argc, char** argv)
// {
//     std::string port      = "/dev/ttyACM0";
//     int         baud      = 921600;
//     bool        do_config = true;
//     bool        do_bench  = false;

//     for (int i = 1; i < argc; ++i) {
//         if      (!std::strcmp(argv[i], "--no-config")) do_config = false;
//         else if (!std::strcmp(argv[i], "--bench"))     do_bench  = true;
//         else if (i == 1) port = argv[i];
//         else if (i == 2) baud = std::stoi(argv[i]);
//     }

//     std::signal(SIGINT, sigHandler);

//     std::cout << "DM-IMU [AimRT-optimized]  port=" << port
//               << "  baud=" << baud
//               << "  config=" << (do_config ? "yes" : "no") << "\n\n";

//     dm_imu::ImuDriver imu(port, baud);

//     if (!imu.open(do_config)) {
//         std::cerr << "[error] Cannot open " << port << "\n";
//         return 1;
//     }

//     while (g_running.load()) {
//         auto now = std::chrono::steady_clock::now();
//         if (now >= next_print) {
//             dm_imu::ImuObservation obs{};
//             imu.getObs(obs);
//             printObs(obs, ++count);
//             auto st = imu.getStats();
//             std::cout << "  ticks="    << st.ticks_total
//                       << "  crc_err="  << st.frames_crc_err << "\n\n";
//             next_print = now + std::chrono::milliseconds(100);
//         }
//         std::this_thread::sleep_for(std::chrono::milliseconds(1));
//     }

//     auto st = imu.getStats();
//     std::cout << "\nFinal: ticks=" << st.ticks_total
//               << "  crc_err=" << st.frames_crc_err
//               << "\n";
//     imu.close();
//     return 0;
// }