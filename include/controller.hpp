// controller.hpp — the load-balancing (association) policies.
//
// This file has NO dependency on the simulator: a policy only sees a snapshot
// (CH positions/alive flags, device positions, current CH, estimated rates)
// and returns moves. This is the "standalone class" that can later be dropped
// into the routing module's ns-3 setup unchanged.
//
// Policies:
//   NearestCH     (B1) strongest link, with a 5 m hysteresis
//   LeastLoaded   (B2) move devices to the least-utilised CH in range
//   LACA          (proposed) greedy single moves that lower the class-weighted
//                 latency objective J, with the handover-cost guard
#pragma once
#include <array>
#include <memory>
#include <string>
#include <vector>
#include "radio.hpp"

namespace laca {

struct CHInfo {
    double x, y;
    bool alive;
};

struct DevInfo {
    double x, y;
    int ch;                              // current CH, -1 = none
    bool can_move;                       // dwell time passed and not in a handover
    bool in_handover;
    std::array<double, NCLS> rate;       // ESTIMATED packets/s per class (what the controller knows)
    std::array<double, NCLS> rate_true;  // nominal rates (used ONLY to measure estimation error)
};

struct Move { int dev, to; };

struct CtrlParams {
    RadioParams radio;
    std::array<double, NCLS> w = {10.0, 2.0, 1.0};  // class weights
    double tau = 0.030;          // s, handover interruption
    double dwell = 2.0;          // s, minimum time between balancing moves of one device
    double margin = 0.0;         // noise margin m added to the handover-cost guard
    bool   guard = true;         // false = ablation "LACA without handover-cost guard"
    double rho_max = 0.90;       // never push a CH above this utilisation
    int    max_moves = 10;       // moves per epoch (M)
    double ll_gap = 0.10;        // B2: move only if the target CH's utilisation is lower by this much
    double hyst_m = 5.0;         // B1: switch only if another CH is closer by this many metres
};

struct Snapshot {
    const std::vector<CHInfo>& chs;
    const std::vector<DevInfo>& devs;
};

// ---------------------------------------------------------------------------
// LoadModel: per-CH running sums so that the cost change of a single move is O(1).
//   rho  = sum r*s          (utilisation of the CH's radio)
//   lam  = sum r            (packets/s)
//   wsum = sum w*r          (class-weighted packets/s)
//   ssum = sum w*r*s        (class-weighted own airtime)
// Waiting time (M/M/1 style, mean airtime tbar = rho/lam):  Wq = tbar * rho / (1 - rho)
// Cost of one CH:  J_c = ssum + wsum * Wq   ->  J = sum_c J_c
// By Little's law J is the class-weighted number of packets in the CH tier.
// ---------------------------------------------------------------------------
struct CHSum { double rho = 0, lam = 0, wsum = 0, ssum = 0; };

class LoadModel {
public:
    LoadModel(const Snapshot& s, const CtrlParams& p, bool use_true_rates);
    double deltaMove(int d, int from, int to) const;   // J(after) - J(before)
    double deltaAdd(int d, int to) const;              // cost of adding an unattached device
    void   apply(int d, int from, int to);
    double rhoAfterAdd(int d, int to) const { return sum_[to].rho + contrib(d, to).rho; }
    double rho(int c) const { return sum_[c].rho; }
    double waitAfterMove(int d, int from, int to) const; // Wq at 'to' after the move
    double wait(int c) const { return Wq(sum_[c]); }
    double ownAirtimeA(int d, int c) const;
    double J() const;
    static double Wq(const CHSum& s);
    static double Jc(const CHSum& s) { return s.ssum + s.wsum * Wq(s); }
    CHSum contrib(int d, int c) const;
private:
    const Snapshot& s_;
    const CtrlParams& p_;
    bool true_;
    std::vector<CHSum> sum_;
};

// ---------------------------------------------------------------------------
class Policy {
public:
    virtual ~Policy() = default;
    virtual std::string name() const = 0;
    // CH for a device that MUST (re)attach: first attach, out of range, or its CH failed.
    virtual int forced(int d, const Snapshot& s) = 0;
    // slow timescale: called every epoch
    virtual std::vector<Move> epoch(const Snapshot& s) { (void)s; return {}; }
    // fast timescale: called every mobility tick (used by NearestCH only)
    virtual std::vector<Move> tick(const Snapshot& s) { (void)s; return {}; }
    // |dJ_estimated - dJ_true| for every accepted LACA move (estimation error eta)
    std::vector<double> eta_log;
protected:
    explicit Policy(const CtrlParams& p) : p_(p) {}
    const CtrlParams& p_;
    bool inRange(const DevInfo& d, const CHInfo& c) const {
        return c.alive && dist(d.x, d.y, c.x, c.y) <= p_.radio.range;
    }
};

class NearestCH : public Policy {
public:
    explicit NearestCH(const CtrlParams& p) : Policy(p) {}
    std::string name() const override { return "nearest"; }
    int forced(int d, const Snapshot& s) override;
    std::vector<Move> tick(const Snapshot& s) override;
};

class LeastLoaded : public Policy {
public:
    explicit LeastLoaded(const CtrlParams& p) : Policy(p) {}
    std::string name() const override { return "leastloaded"; }
    int forced(int d, const Snapshot& s) override;
    std::vector<Move> epoch(const Snapshot& s) override;
};

class LACA : public Policy {
public:
    explicit LACA(const CtrlParams& p) : Policy(p) {}
    std::string name() const override { return p_.guard ? "laca" : "laca_noguard"; }
    int forced(int d, const Snapshot& s) override;
    std::vector<Move> epoch(const Snapshot& s) override;
    // handover-cost guard: delta_d = (sum_k w_k r_k) * tau^2 / (2 * T_dwell)
    double guardThreshold(const DevInfo& d) const;
};

std::unique_ptr<Policy> makePolicy(const std::string& name, CtrlParams& p);

}  // namespace laca
