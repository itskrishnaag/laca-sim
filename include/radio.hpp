// radio.hpp — link model shared by the simulator and the controller.
//
// A device's packet occupies its cluster head's (CH's) radio for one "airtime".
// Airtime = fixed per-packet overhead + bits / link rate, and the link rate
// drops in steps as the device gets farther from the CH (like MCS tiers).
// All numbers here are ASSUMPTIONS (see README, "Assumptions").
#pragma once
#include <cmath>

namespace laca {

// ---- traffic classes -------------------------------------------------------
constexpr int NCLS = 3;                  // A = control/safety, B = coordination/telemetry, C = bulk
inline const char* cls_name(int k) { return k == 0 ? "A" : (k == 1 ? "B" : "C"); }

struct RadioParams {
    double range   = 45.0;               // m, beyond this a CH is not usable
    double tier1_d = 15.0;               // m, <= tier1_d -> rate1
    double tier2_d = 30.0;               // m, <= tier2_d -> rate2, else rate3
    double rate1   = 54e6;               // bit/s
    double rate2   = 24e6;
    double rate3   = 12e6;
    double overhead = 50e-6;             // s per packet (preamble, MAC, ACK)
    int    bytes[NCLS] = {100, 250, 1500};  // packet size per class
};

inline double dist(double x1, double y1, double x2, double y2) {
    return std::hypot(x1 - x2, y1 - y2);
}

inline double link_rate(double d, const RadioParams& r) {
    if (d <= r.tier1_d) return r.rate1;
    if (d <= r.tier2_d) return r.rate2;
    return r.rate3;                      // also used just past the edge between mobility checks
}

// Airtime (seconds) of one packet of class k sent over a link of length d.
inline double airtime(int k, double d, const RadioParams& r) {
    return r.overhead + 8.0 * r.bytes[k] / link_rate(d, r);
}

}  // namespace laca
