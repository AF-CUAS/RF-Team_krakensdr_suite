// filter_bench.py's engine: the receiver's own tracker
// (signal_processing/bearing_tracker.hpp) over recorded MUSIC frames.
// filter_bench.py builds and runs it; stdin / stdout are text:
//   F <n>     then n lines  <ts_ms> <az_deg, -1 = no peak> <ratio> <1 = reset before it>
//   T <m>     then m lines  <ts_ms>       (ascending: when to ask for the track)
//   C <profile> <gate> <key=value,...|default>     one filter setting, any number of
// and per C: m lines  <az|nan> <rate> <sigma> <state>
#include "signal_processing/bearing_tracker.hpp"
#include <iostream>
#include <vector>

using namespace doatrack;

int main() {
    struct Frame { int64_t t; float az, ratio; int reset; };
    std::vector<Frame> frames;
    std::vector<int64_t> times;
    std::ios::sync_with_stdio(false);
    std::string op;
    while (std::cin >> op) {
        if (op == "F") {
            size_t n = 0;
            std::cin >> n;
            frames.resize(n);
            for (auto& f : frames) std::cin >> f.t >> f.az >> f.ratio >> f.reset;
        } else if (op == "T") {
            size_t n = 0;
            std::cin >> n;
            times.resize(n);
            for (auto& t : times) std::cin >> t;
        } else if (op == "C") {
            std::string prof, par, err;
            float gate = 3.0f;
            std::cin >> prof >> gate >> par;
            Profile p;
            if (!parse_profile(prof.c_str(), p)) { std::cerr << "unknown profile " << prof << "\n"; return 1; }
            g_profile = static_cast<int>(p);
            g_min_ratio = gate;
            apply_params("default", &err);
            if (!apply_params(par, &err)) { std::cerr << err << "\n"; return 1; }
            BearingTracker trk;
            size_t i = 0;
            for (const int64_t t : times) {
                for (; i < frames.size() && frames[i].t <= t; i++) {
                    if (frames[i].reset) trk.reset();
                    trk.update(frames[i].t, frames[i].az, frames[i].ratio);
                }
                const Snapshot s = trk.snapshot(t);
                if (s.state == State::IDLE) std::printf("nan 0 0 idle\n");
                else std::printf("%.5f %.4f %.4f %s\n", s.bearing_deg, s.rate_dps, s.sigma_deg, state_name(s.state));
            }
            std::fflush(stdout);
        } else {
            std::cerr << "unknown request " << op << "\n";
            return 1;
        }
        if (!std::cin) { std::cerr << "bad input after " << op << "\n"; return 1; }
    }
    return 0;
}
