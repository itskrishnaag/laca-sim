// main.cpp — command-line entry point.
//
//   ./laca_sim [key=value ...]          one run, prints one CSV row
//   ./laca_sim header=1 ...             print the CSV header first
//
// Examples
//   ./laca_sim scenario=hotspot policy=laca seed=3
//   ./laca_sim scenario=chfail  policy=nearest seed=1
//   ./laca_sim single_ch=1 all_poisson=1 n_robots=40 n_sensors=40 n_cameras=8 t_end=120 win_start=10 win_end=120
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <map>
#include <string>
#include "simulator.hpp"

using namespace laca;

static void header() {
    std::printf("scenario,policy,seed,margin,rho_max,n_robots,n_sensors,n_cameras");
    for (int k = 0; k < NCLS; ++k)
        std::printf(",sent_%s,mean_ms_%s,p99_ms_%s,p999_ms_%s,miss_%s,lost_%s",
                    cls_name(k), cls_name(k), cls_name(k), cls_name(k), cls_name(k), cls_name(k));
    std::printf(",mean_wait_ms,util_mean,busiest_util_mean,busiest_util_max,jain_mean,"
                "ho_per_robot_min,ho_static,pingpong,balancing_moves,ctrl_us,eta_p99,eta_max,eta_n\n");
}

int main(int argc, char** argv) {
    std::map<std::string, std::string> kv;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto p = a.find('=');
        if (p == std::string::npos) { std::cerr << "bad argument: " << a << "\n"; return 1; }
        kv[a.substr(0, p)] = a.substr(p + 1);
    }
    Config c;
    auto num = [&](const char* k, double& v) { if (kv.count(k)) v = std::atof(kv[k].c_str()); };
    auto inum = [&](const char* k, int& v) { if (kv.count(k)) v = std::atoi(kv[k].c_str()); };
    auto flag = [&](const char* k, bool& v) { if (kv.count(k)) v = kv[k] == "1"; };
    if (kv.count("scenario")) c.scenario = kv["scenario"];
    if (kv.count("policy"))   c.policy = kv["policy"];
    if (kv.count("seed"))     c.seed = std::strtoull(kv["seed"].c_str(), nullptr, 10);
    inum("n_robots", c.n_robots); inum("n_sensors", c.n_sensors); inum("n_cameras", c.n_cameras);
    num("robot_rate_C", c.robot_rate[2]); num("camera_rate_C", c.camera_rate_C);
    num("t_end", c.t_end); num("win_start", c.win_start); num("win_end", c.win_end);
    num("hot_frac", c.hot_frac); num("fail_time", c.fail_time); inum("fail_ch", c.fail_ch);
    num("budget_A", c.budget[0]); num("budget_B", c.budget[1]);
    num("margin", c.ctrl.margin); num("rho_max", c.ctrl.rho_max); num("tau", c.ctrl.tau);
    num("dwell", c.ctrl.dwell); inum("max_moves", c.ctrl.max_moves); num("epoch", c.epoch);
    if (kv.count("trace")) c.trace = kv["trace"];
    flag("single_ch", c.single_ch); flag("all_poisson", c.all_poisson); num("single_dist", c.single_dist);

    if (kv.count("header") && kv["header"] == "1") header();
    Simulator sim(c);
    Result r = sim.run();

    std::printf("%s,%s,%llu,%.6g,%.3g,%d,%d,%d", c.scenario.c_str(), c.policy.c_str(),
                (unsigned long long)c.seed, c.ctrl.margin, c.ctrl.rho_max, c.n_robots, c.n_sensors, c.n_cameras);
    for (int k = 0; k < NCLS; ++k) {
        double miss = r.sent[k] ? double(r.late[k] + r.lost[k]) / r.sent[k] : 0;
        std::printf(",%ld,%.4f,%.4f,%.4f,%.6f,%ld", r.sent[k], r.mean[k] * 1e3, r.p99[k] * 1e3,
                    r.p999[k] * 1e3, miss, r.lost[k]);
    }
    std::printf(",%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%ld,%.0f,%ld,%.2f,%.6g,%.6g,%ld\n",
                r.mean_wait * 1e3, r.util_mean, r.busiest_util_mean, r.busiest_util_max, r.jain_mean,
                r.ho_per_robot_min, r.ho_static, r.pp_per_robot_min, r.balancing_moves, r.ctrl_us_mean,
                r.eta_p99, r.eta_max, r.eta_n);
    return 0;
}
