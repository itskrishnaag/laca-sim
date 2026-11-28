// simulator.cpp — event loop, scenarios and measurements.
#include "simulator.hpp"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <numeric>
#include <queue>

namespace laca {

Simulator::Simulator(Config cfg) : cfg_(std::move(cfg)), rng_(cfg_.seed) {
    pol_ = makePolicy(cfg_.policy, cfg_.ctrl);
}

// ---------------------------------------------------------------- setup ----
void Simulator::build() {
    const RadioParams& r = cfg_.ctrl.radio;
    if (cfg_.single_ch) chs_.push_back({60, 30});
    else for (auto& p : cfg_.ch_pos) chs_.push_back({p[0], p[1]});

    auto place = [&](Dev& d) {
        if (cfg_.single_ch) {                       // all devices at the same distance
            double a = U(0, 2 * M_PI);
            d.x = chs_[0].x + cfg_.single_dist * std::cos(a);
            d.y = chs_[0].y + cfg_.single_dist * std::sin(a);
        } else {
            d.x = U(0, cfg_.floor_w); d.y = U(0, cfg_.floor_h);
        }
    };
    auto flow = [&](Dev& d, int k, bool periodic, double rate) {
        if (cfg_.all_poisson) periodic = false;
        d.flows.push_back({k, periodic, rate});
        d.nominal[k] += rate;
    };
    for (int i = 0; i < cfg_.n_robots; ++i) {
        Dev d; d.robot = true; d.is_static = cfg_.single_ch; place(d);
        flow(d, 0, true, cfg_.robot_rate[0]);
        flow(d, 1, true, cfg_.robot_rate[1]);
        flow(d, 2, false, cfg_.robot_rate[2]);
        d.hot = (i < (int)std::lround(cfg_.hot_frac * cfg_.n_robots));
        devs_.push_back(d);
    }
    for (int i = 0; i < cfg_.n_sensors; ++i) { Dev d; place(d); flow(d, 1, true, cfg_.sensor_rate_B); devs_.push_back(d); }
    for (int i = 0; i < cfg_.n_cameras; ++i) { Dev d; place(d); flow(d, 2, false, cfg_.camera_rate_C); devs_.push_back(d); }

    for (auto& d : devs_) {
        d.est = d.nominal;                          // devices declare their rates when they attach
        if (!d.is_static) newWaypoint(d);
        // everyone starts on the nearest CH in range (same start for every policy)
        double best = 1e18;
        for (int c = 0; c < (int)chs_.size(); ++c) {
            double len = dist(d.x, d.y, chs_[c].x, chs_[c].y);
            if (len <= r.range && len < best) { best = len; d.ch = c; }
        }
    }
}

void Simulator::newWaypoint(Dev& d) {
    bool hot_now = cfg_.scenario == "hotspot" && d.hot && now_ >= cfg_.hot_start && now_ < cfg_.hot_end;
    if (hot_now) {
        double a = U(0, 2 * M_PI), rr = cfg_.hot_r * std::sqrt(U(0, 1));
        d.wx = cfg_.hot_x + rr * std::cos(a); d.wy = cfg_.hot_y + rr * std::sin(a);
    } else {
        d.wx = U(0, cfg_.floor_w); d.wy = U(0, cfg_.floor_h);
    }
}

void Simulator::moveRobots(double dt) {
    for (auto& d : devs_) {
        if (d.is_static || now_ < d.pause_until) continue;
        double dx = d.wx - d.x, dy = d.wy - d.y, len = std::hypot(dx, dy), step = cfg_.speed * dt;
        if (len <= step) {
            d.x = d.wx; d.y = d.wy;
            d.pause_until = now_ + U(0, cfg_.pause_max);
            newWaypoint(d);
        } else {
            d.x += dx / len * step; d.y += dy / len * step;
        }
    }
}

void Simulator::snapshot(std::vector<CHInfo>& c, std::vector<DevInfo>& v) const {
    c.clear(); v.clear();
    for (auto& h : chs_) c.push_back({h.x, h.y, h.alive});
    for (auto& d : devs_) {
        DevInfo x;
        x.x = d.x; x.y = d.y; x.ch = d.ch;
        x.in_handover = d.ho_until > now_;
        x.can_move = !x.in_handover && (now_ - d.last_move) >= cfg_.ctrl.dwell;
        x.rate = d.est; x.rate_true = d.nominal;
        v.push_back(x);
    }
}

// ------------------------------------------------------------ handovers ----
void Simulator::handover(int i, int to, double interruption, bool balancing) {
    Dev& d = devs_[i];
    if (to == d.ch) return;
    if (d.ch >= 0 && to >= 0 && inWin(now_)) {
        if (d.robot) ++ho_robot_; else ++res_.ho_static;
        // ping-pong: going back to the CH it left less than 5 s ago
        if (to == d.prev_ch && now_ - d.prev_ho < cfg_.pingpong_window) ++pp_robot_;
    }
    d.prev_ch = d.ch; d.prev_ho = now_;
    d.ch = to;
    if (to >= 0) d.ho_until = std::max(d.ho_until, now_ + interruption);
    if (balancing) d.last_move = now_;
}

// Devices out of range (or with no CH) must re-attach now.
void Simulator::forcedCheck() {
    std::vector<CHInfo> c; std::vector<DevInfo> v;
    const double R = cfg_.ctrl.radio.range;
    for (int i = 0; i < (int)devs_.size(); ++i) {
        Dev& d = devs_[i];
        bool ok = d.ch >= 0 && chs_[d.ch].alive && dist(d.x, d.y, chs_[d.ch].x, chs_[d.ch].y) <= R;
        if (ok) continue;
        snapshot(c, v);
        int to = pol_->forced(i, {c, v});
        if (to >= 0 || d.ch >= 0) handover(i, to, cfg_.ctrl.tau, false);
    }
}

// ---------------------------------------------------------------- run ------
Result Simulator::run() {
    build();
    std::priority_queue<Ev, std::vector<Ev>, std::greater<Ev>> pq;
    for (int i = 0; i < (int)devs_.size(); ++i)
        for (int f = 0; f < (int)devs_[i].flows.size(); ++f) {
            const Flow& fl = devs_[i].flows[f];
            double t0 = fl.periodic ? U(0, 1.0 / fl.rate) : Exp(fl.rate);
            pq.push({t0, GEN, i, f, 0, 0, -1});
        }
    pq.push({cfg_.epoch, EPOCH, -1, 0, 0, 0, -1});
    pq.push({cfg_.mob_tick, MOB, -1, 0, 0, 0, -1});
    if (cfg_.scenario == "chfail" && !cfg_.single_ch) {
        pq.push({cfg_.fail_time, FAIL, -1, cfg_.fail_ch, 0, 0, -1});
        chs_[cfg_.fail_ch].fail_at = cfg_.fail_time;
    }
    bool hot_on = false, hot_off = false;
    std::vector<CHInfo> cv; std::vector<DevInfo> dv;
    const RadioParams& r = cfg_.ctrl.radio;
    FILE* tr = cfg_.trace.empty() ? nullptr : std::fopen(cfg_.trace.c_str(), "w");
    if (tr) { std::fprintf(tr, "t"); for (size_t c = 0; c < chs_.size(); ++c) std::fprintf(tr, ",ch%zu", c); std::fprintf(tr, "\n"); }

    while (!pq.empty()) {
        Ev e = pq.top(); pq.pop();
        if (e.t > cfg_.t_end) break;
        now_ = e.t;
        switch (e.type) {
        case GEN: {
            Dev& d = devs_[e.dev];
            const Flow& f = d.flows[e.a];
            const int k = f.cls;
            d.cnt[k] += 1;
            const bool w = inWin(now_);
            if (w) ++res_.sent[k];
            if (d.ch < 0 || !chs_[d.ch].alive) {
                if (w) ++res_.lost[k];                       // no usable CH: packet lost
            } else {
                double ta = std::max(now_, d.ho_until);      // buffered during a handover
                double s = airtime(k, dist(d.x, d.y, chs_[d.ch].x, chs_[d.ch].y), r);
                pq.push({ta, ARR, e.dev, k, now_, s, d.ch});
            }
            double next = f.periodic ? now_ + 1.0 / f.rate : now_ + Exp(f.rate);
            pq.push({next, GEN, e.dev, e.a, 0, 0, -1});
            break;
        }
        case ARR: {                                          // FCFS radio at the CH
            CH& c = chs_[e.ch];
            const int k = e.a;
            const bool w = inWin(e.tg);
            if (!c.alive) { if (w) ++res_.lost[k]; break; }
            c.air += e.s;
            double start = std::max(now_, c.busy_until);
            c.busy_until = start + e.s;
            if (c.busy_until > c.fail_at) { if (w) ++res_.lost[k]; break; }   // still queued when the CH died
            double L = c.busy_until - e.tg;
            if (w) {
                lat_[k].push_back((float)L);
                if (L > cfg_.budget[k]) ++res_.late[k];
                wait_sum_ += start - now_; ++wait_n_;
            }
            break;
        }
        case EPOCH: {
            for (auto& d : devs_)                            // rate estimates (EWMA of measured counts)
                for (int k = 0; k < NCLS; ++k) {
                    d.est[k] = cfg_.ewma * (d.cnt[k] / cfg_.epoch) + (1 - cfg_.ewma) * d.est[k];
                    d.cnt[k] = 0;
                }
            if (inWin(now_)) {                               // measured utilisation of each live CH
                double mx = 0, s1 = 0, s2 = 0; int n = 0;
                for (auto& c : chs_) {
                    if (!c.alive) continue;
                    double u = c.air / cfg_.epoch;
                    mx = std::max(mx, u); s1 += u; s2 += u * u; ++n;
                }
                busiest_.push_back(mx);
                jain_.push_back(s2 > 0 ? s1 * s1 / (n * s2) : 1.0);
                util_all_.push_back(n ? s1 / n : 0);
            }
            if (tr) {
                std::fprintf(tr, "%.2f", now_);
                for (auto& c : chs_) { if (c.alive) std::fprintf(tr, ",%.4f", c.air / cfg_.epoch); else std::fprintf(tr, ","); }
                std::fprintf(tr, "\n");
            }
            for (auto& c : chs_) c.air = 0;
            snapshot(cv, dv);
            auto t0 = std::chrono::steady_clock::now();
            std::vector<Move> mv = pol_->epoch({cv, dv});
            auto t1 = std::chrono::steady_clock::now();
            if (inWin(now_)) ctrl_us_.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
            for (auto& m : mv) {
                handover(m.dev, m.to, cfg_.ctrl.tau, true);
                if (inWin(now_)) ++res_.balancing_moves;
            }
            pq.push({now_ + cfg_.epoch, EPOCH, -1, 0, 0, 0, -1});
            break;
        }
        case MOB: {
            if (cfg_.scenario == "hotspot") {                // dispatch / release the hot-spot robots
                if (!hot_on && now_ >= cfg_.hot_start) {
                    hot_on = true;
                    for (auto& d : devs_) if (d.hot && !d.is_static) { d.pause_until = 0; newWaypoint(d); }
                }
                if (!hot_off && now_ >= cfg_.hot_end) {
                    hot_off = true;
                    for (auto& d : devs_) if (d.hot && !d.is_static) { d.pause_until = 0; newWaypoint(d); }
                }
            }
            moveRobots(cfg_.mob_tick);
            forcedCheck();
            snapshot(cv, dv);
            for (auto& m : pol_->tick({cv, dv})) handover(m.dev, m.to, cfg_.ctrl.tau, false);
            pq.push({now_ + cfg_.mob_tick, MOB, -1, 0, 0, 0, -1});
            break;
        }
        case FAIL: {
            chs_[e.a].alive = false;
            for (int i = 0; i < (int)devs_.size(); ++i) {
                if (devs_[i].ch != e.a) continue;
                snapshot(cv, dv);
                int to = pol_->forced(i, {cv, dv});
                handover(i, to, cfg_.ctrl.tau + cfg_.fail_detect, false);   // detect, then re-attach
            }
            break;
        }
        }
    }
    if (tr) std::fclose(tr);
    finish();
    return res_;
}

// ------------------------------------------------------------ results ------
static double quantile(std::vector<float>& v, double q) {
    if (v.empty()) return 0;
    size_t i = (size_t)std::min<double>(v.size() - 1, std::floor(q * v.size()));
    std::nth_element(v.begin(), v.begin() + i, v.end());
    return v[i];
}
static double mean(const std::vector<double>& v) {
    return v.empty() ? 0 : std::accumulate(v.begin(), v.end(), 0.0) / v.size();
}

void Simulator::finish() {
    for (int k = 0; k < NCLS; ++k) {
        auto& v = lat_[k];
        double s = 0; for (float x : v) s += x;
        res_.mean[k] = v.empty() ? 0 : s / v.size();
        res_.p99[k]  = quantile(v, 0.99);
        res_.p999[k] = quantile(v, 0.999);
    }
    res_.mean_wait = wait_n_ ? wait_sum_ / wait_n_ : 0;
    double robot_min = cfg_.n_robots * (cfg_.win_end - cfg_.win_start) / 60.0;
    res_.ho_per_robot_min = robot_min > 0 ? ho_robot_ / robot_min : 0;
    res_.pp_per_robot_min = (double)pp_robot_;                     // reported as a count
    res_.busiest_util_mean = mean(busiest_);
    res_.busiest_util_max  = busiest_.empty() ? 0 : *std::max_element(busiest_.begin(), busiest_.end());
    res_.jain_mean = mean(jain_);
    res_.util_mean = mean(util_all_);
    res_.ctrl_us_mean = mean(ctrl_us_);
    auto eta = pol_->eta_log;
    res_.eta_n = (long)eta.size();
    if (!eta.empty()) {
        std::sort(eta.begin(), eta.end());
        res_.eta_p99 = eta[std::min(eta.size() - 1, (size_t)std::floor(0.99 * eta.size()))];
        res_.eta_max = eta.back();
    }
}

}  // namespace laca
