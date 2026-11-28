// simulator.hpp — packet-level discrete-event simulator of the CH tier.
//
// What is modelled
//   * Each CH has ONE radio, served first-come-first-served. A packet holds the
//     radio for its airtime (radio.hpp). Queueing is exact (Lindley recursion on
//     time-ordered arrivals), not a formula.
//   * Devices: mobile robots (A + B + C flows), static sensors (B), static
//     cameras (C). Class A/B flows are periodic (TS 22.104 "transfer interval"),
//     C flows are Poisson.
//   * A handover interrupts a device for tau seconds; its packets are buffered
//     and released to the new CH when the interruption ends.
//   * Latency measured = generation -> end of transmission at the CH
//     (access + CH queue + handover buffering). The TSN segment is bounded by
//     design and is not simulated.
//
// What is NOT modelled (stated in the report): radio fading/interference,
// MAC contention details, the TSN and the shim, the predictive planner.
#pragma once
#include <array>
#include <cstdint>
#include <random>
#include <string>
#include <vector>
#include "controller.hpp"

namespace laca {

struct Config {
    CtrlParams ctrl;                     // includes radio parameters
    // floor and cluster heads (6 CHs, 3 x 2 grid)
    double floor_w = 120, floor_h = 60;
    std::vector<std::array<double, 2>> ch_pos = {{20, 15}, {60, 15}, {100, 15}, {20, 45}, {60, 45}, {100, 45}};
    // population
    int n_robots = 80, n_sensors = 60, n_cameras = 12;
    double speed = 1.5, pause_max = 3.0;          // robot random waypoint
    // traffic (packets/s); A and B are periodic, C is Poisson
    double robot_rate[NCLS]  = {100.0, 10.0, 30.0}; // A: 10 ms transfer interval, B: 100 ms, C: uploads
    double sensor_rate_B = 10.0;
    double camera_rate_C = 150.0;
    // per-class latency budget on the access + CH segment (s); C has none
    double budget[NCLS] = {0.005, 0.050, 1e9};
    // timing
    double epoch = 0.5, mob_tick = 0.1, fail_detect = 0.050, pingpong_window = 5.0, ewma = 0.5;
    double t_end = 240, win_start = 80, win_end = 200;
    // scenario: "uniform", "hotspot", "chfail"
    std::string scenario = "hotspot";
    double hot_start = 40, hot_end = 200, hot_x = 55, hot_y = 20, hot_r = 6, hot_frac = 0.6;
    int fail_ch = 1; double fail_time = 80;
    std::string policy = "laca";
    uint64_t seed = 1;
    // single-CH queue experiments (validation / budget sweep)
    bool single_ch = false; double single_dist = 20.0; bool all_poisson = false;
    std::string trace;                   // optional: per-epoch CH utilisation written to this CSV file
};

struct Result {
    std::array<long, NCLS> sent{}, late{}, lost{};
    std::array<double, NCLS> mean{}, p99{}, p999{};
    double mean_wait = 0;                 // mean time waiting in CH queues (validation)
    double ho_per_robot_min = 0, pp_per_robot_min = 0;
    long   ho_static = 0, balancing_moves = 0;
    double busiest_util_mean = 0, busiest_util_max = 0, jain_mean = 0, util_mean = 0;
    double ctrl_us_mean = 0;
    double eta_p99 = 0, eta_max = 0; long eta_n = 0;
};

class Simulator {
public:
    explicit Simulator(Config cfg);
    Result run();
private:
    struct Flow { int cls; bool periodic; double rate; };
    struct Dev {
        bool robot = false, is_static = true;
        double x = 0, y = 0;
        std::vector<Flow> flows;
        int ch = -1;
        double ho_until = 0, last_move = -1e9;
        int prev_ch = -1; double prev_ho = -1e9;
        double wx = 0, wy = 0, pause_until = 0; bool hot = false;
        std::array<double, NCLS> cnt{}, est{}, nominal{};
    };
    struct CH { double x, y; bool alive = true; double busy_until = 0, fail_at = 1e18, air = 0; };
    struct Ev {
        double t; int type; int dev; int a; double tg; double s; int ch;
        bool operator>(const Ev& o) const { return t > o.t; }
    };
    enum { GEN, ARR, EPOCH, MOB, FAIL };

    Config cfg_;
    std::mt19937_64 rng_;
    std::vector<Dev> devs_;
    std::vector<CH> chs_;
    std::unique_ptr<Policy> pol_;
    double now_ = 0;

    // measurements
    std::array<std::vector<float>, NCLS> lat_;
    Result res_;
    double wait_sum_ = 0; long wait_n_ = 0;
    long ho_robot_ = 0, pp_robot_ = 0;
    std::vector<double> busiest_, jain_, ctrl_us_, util_all_;

    double U(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng_); }
    double Exp(double rate) { return std::exponential_distribution<double>(rate)(rng_); }
    bool inWin(double t) const { return t >= cfg_.win_start && t < cfg_.win_end; }

    void build();
    void newWaypoint(Dev& d);
    void moveRobots(double dt);
    void snapshot(std::vector<CHInfo>& c, std::vector<DevInfo>& d) const;
    void handover(int d, int to, double interruption, bool balancing);
    void forcedCheck();
    void finish();
};

}  // namespace laca
