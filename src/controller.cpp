// controller.cpp — implementation of the three association policies.
#include "controller.hpp"
#include <cmath>
#include <limits>

namespace laca {

// ============================ LoadModel =====================================

LoadModel::LoadModel(const Snapshot& s, const CtrlParams& p, bool use_true_rates)
    : s_(s), p_(p), true_(use_true_rates), sum_(s.chs.size()) {
    for (int d = 0; d < (int)s.devs.size(); ++d) {
        int c = s.devs[d].ch;
        if (c < 0) continue;
        CHSum x = contrib(d, c);
        sum_[c].rho += x.rho; sum_[c].lam += x.lam; sum_[c].wsum += x.wsum; sum_[c].ssum += x.ssum;
    }
}

// What device d would add to CH c.
CHSum LoadModel::contrib(int d, int c) const {
    const DevInfo& dv = s_.devs[d];
    const CHInfo& ch = s_.chs[c];
    double len = dist(dv.x, dv.y, ch.x, ch.y);
    CHSum x;
    for (int k = 0; k < NCLS; ++k) {
        double r = true_ ? dv.rate_true[k] : dv.rate[k];
        double st = airtime(k, len, p_.radio);
        x.rho  += r * st;
        x.lam  += r;
        x.wsum += p_.w[k] * r;
        x.ssum += p_.w[k] * r * st;
    }
    return x;
}

// M/M/1-style mean waiting time; above rho = 0.98 we continue linearly so the
// cost stays finite and still increases (an overloaded CH is never "free").
double LoadModel::Wq(const CHSum& s) {
    if (s.lam <= 0 || s.rho <= 0) return 0.0;
    const double tbar = s.rho / s.lam;
    const double cap = 0.98;
    if (s.rho < cap) return tbar * s.rho / (1.0 - s.rho);
    double f  = tbar * cap / (1.0 - cap);
    double df = tbar / ((1.0 - cap) * (1.0 - cap));
    return f + df * (s.rho - cap);
}

static CHSum plus(CHSum a, const CHSum& b, double sign) {
    a.rho += sign * b.rho; a.lam += sign * b.lam; a.wsum += sign * b.wsum; a.ssum += sign * b.ssum;
    if (a.lam < 1e-12) a = CHSum{};       // numerical clean-up when a CH becomes empty
    return a;
}

double LoadModel::deltaMove(int d, int from, int to) const {
    CHSum f0 = sum_[from], t0 = sum_[to];
    CHSum f1 = plus(f0, contrib(d, from), -1.0);
    CHSum t1 = plus(t0, contrib(d, to), +1.0);
    return (Jc(f1) - Jc(f0)) + (Jc(t1) - Jc(t0));
}

double LoadModel::deltaAdd(int d, int to) const {
    CHSum t1 = plus(sum_[to], contrib(d, to), +1.0);
    return Jc(t1) - Jc(sum_[to]);
}

double LoadModel::waitAfterMove(int d, int from, int to) const {
    (void)from;
    return Wq(plus(sum_[to], contrib(d, to), +1.0));
}

double LoadModel::ownAirtimeA(int d, int c) const {
    const DevInfo& dv = s_.devs[d];
    return airtime(0, dist(dv.x, dv.y, s_.chs[c].x, s_.chs[c].y), p_.radio);
}

void LoadModel::apply(int d, int from, int to) {
    if (from >= 0) sum_[from] = plus(sum_[from], contrib(d, from), -1.0);
    if (to >= 0)   sum_[to]   = plus(sum_[to],   contrib(d, to),   +1.0);
}

double LoadModel::J() const {
    double j = 0;
    for (const auto& c : sum_) j += Jc(c);
    return j;
}

// ============================ B1: NearestCH =================================

int NearestCH::forced(int d, const Snapshot& s) {
    const DevInfo& dv = s.devs[d];
    int best = -1; double bd = std::numeric_limits<double>::infinity();
    for (int c = 0; c < (int)s.chs.size(); ++c) {
        if (!inRange(dv, s.chs[c])) continue;
        double len = dist(dv.x, dv.y, s.chs[c].x, s.chs[c].y);
        if (len < bd) { bd = len; best = c; }
    }
    return best;
}

std::vector<Move> NearestCH::tick(const Snapshot& s) {
    std::vector<Move> mv;
    for (int d = 0; d < (int)s.devs.size(); ++d) {
        const DevInfo& dv = s.devs[d];
        if (dv.ch < 0 || dv.in_handover) continue;
        int n = forced(d, s);
        if (n < 0 || n == dv.ch) continue;
        double cur = dist(dv.x, dv.y, s.chs[dv.ch].x, s.chs[dv.ch].y);
        double nb  = dist(dv.x, dv.y, s.chs[n].x, s.chs[n].y);
        if (nb + p_.hyst_m < cur) mv.push_back({d, n});
    }
    return mv;
}

// ============================ B2: LeastLoaded ===============================
// Classic rule: "join the least-utilised CH in range". It compares utilisation
// only, so it does not see that a far CH costs this device more airtime.
// Centralised and one move at a time (loads updated after each move), so it
// does not herd; same epoch, dwell time and move budget as LACA.

int LeastLoaded::forced(int d, const Snapshot& s) {
    LoadModel m(s, p_, false);
    const DevInfo& dv = s.devs[d];
    int best = -1; double br = std::numeric_limits<double>::infinity();
    for (int c = 0; c < (int)s.chs.size(); ++c) {
        if (!inRange(dv, s.chs[c]) || c == dv.ch) continue;
        if (m.rho(c) < br) { br = m.rho(c); best = c; }
    }
    return best;
}

std::vector<Move> LeastLoaded::epoch(const Snapshot& s) {
    LoadModel m(s, p_, false);
    std::vector<Move> mv;
    std::vector<char> moved(s.devs.size(), 0);
    for (int it = 0; it < p_.max_moves; ++it) {
        int bd = -1, bt = -1; double bgap = p_.ll_gap;
        for (int d = 0; d < (int)s.devs.size(); ++d) {
            const DevInfo& dv = s.devs[d];
            if (dv.ch < 0 || !dv.can_move || moved[d]) continue;
            for (int c = 0; c < (int)s.chs.size(); ++c) {
                if (c == dv.ch || !inRange(dv, s.chs[c])) continue;
                double gap = m.rho(dv.ch) - m.rho(c);
                if (gap > bgap && m.rhoAfterAdd(d, c) <= p_.rho_max) { bgap = gap; bd = d; bt = c; }
            }
        }
        if (bd < 0) break;
        m.apply(bd, s.devs[bd].ch, bt);
        moved[bd] = 1;
        mv.push_back({bd, bt});
    }
    return mv;
}

// ============================ LACA ==========================================

double LACA::guardThreshold(const DevInfo& d) const {
    if (!p_.guard) return 1e-12;                       // ablation: accept any improvement
    double wr = 0;
    for (int k = 0; k < NCLS; ++k) wr += p_.w[k] * d.rate[k];
    return wr * p_.tau * p_.tau / (2.0 * p_.dwell) + p_.margin;
}

int LACA::forced(int d, const Snapshot& s) {
    LoadModel m(s, p_, false);
    const DevInfo& dv = s.devs[d];
    int best = -1; double bj = std::numeric_limits<double>::infinity();
    for (int c = 0; c < (int)s.chs.size(); ++c) {
        if (!inRange(dv, s.chs[c]) || c == dv.ch) continue;
        double dj = m.deltaAdd(d, c);
        if (dj < bj) { bj = dj; best = c; }
    }
    return best;
}

std::vector<Move> LACA::epoch(const Snapshot& s) {
    LoadModel m(s, p_, false);      // what the controller believes (estimated rates)
    LoadModel truth(s, p_, true);   // same model with nominal rates, only to log eta
    std::vector<Move> mv;
    std::vector<char> moved(s.devs.size(), 0);
    for (int it = 0; it < p_.max_moves; ++it) {
        int bd = -1, bt = -1; double bdj = 0.0;
        for (int d = 0; d < (int)s.devs.size(); ++d) {
            const DevInfo& dv = s.devs[d];
            if (dv.ch < 0 || !dv.can_move || moved[d]) continue;
            const double thr = guardThreshold(dv);
            for (int c = 0; c < (int)s.chs.size(); ++c) {
                if (c == dv.ch || !inRange(dv, s.chs[c])) continue;
                if (m.rhoAfterAdd(d, c) > p_.rho_max) continue;
                double dj = m.deltaMove(d, dv.ch, c);
                if (!(dj < -thr) || dj >= bdj) continue;
                // Class A protection: a device with control traffic is never
                // moved to a CH where its own control packets would wait longer.
                if (dv.rate[0] > 0) {
                    double before = m.ownAirtimeA(d, dv.ch) + m.wait(dv.ch);
                    double after  = m.ownAirtimeA(d, c) + m.waitAfterMove(d, dv.ch, c);
                    if (after > before) continue;
                }
                bdj = dj; bd = d; bt = c;
            }
        }
        if (bd < 0) break;
        double dj_true = truth.deltaMove(bd, s.devs[bd].ch, bt);
        eta_log.push_back(std::fabs(bdj - dj_true));
        m.apply(bd, s.devs[bd].ch, bt);
        truth.apply(bd, s.devs[bd].ch, bt);
        moved[bd] = 1;
        mv.push_back({bd, bt});
    }
    return mv;
}

std::unique_ptr<Policy> makePolicy(const std::string& name, CtrlParams& p) {
    if (name == "nearest")      return std::make_unique<NearestCH>(p);
    if (name == "leastloaded")  return std::make_unique<LeastLoaded>(p);
    if (name == "laca")         return std::make_unique<LACA>(p);
    if (name == "laca_noguard") { p.guard = false; p.dwell = 0.0; p.margin = 0.0; return std::make_unique<LACA>(p); }
    return nullptr;
}

}  // namespace laca
