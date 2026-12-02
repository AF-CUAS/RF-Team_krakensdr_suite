// sik - drone telemetry radios with the SiK firmware (3DR / Holybro / RFD900,
// 433 / 868 / 915 MHz) and the MAVLink they carry.
//
// A burst detector finds every hop inside the 2.4 MHz; each burst is tried at
// the SiK air rates, de-whitened and searched for MAVLink frames. A frame that
// passes MAVLink's own CRC names its system: a talker per network + system
// (the aircraft and its ground station share a network). See README.md.

#include "kraken_dsp.hpp"
#include "kraken_fft.hpp"
#include "kraken_plugin.hpp"
#include "mavlink.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <map>
#include <string>
#include <vector>

namespace {

constexpr double FS = 2.4e6;
constexpr int N = 256;                          // FFT length = hop: 107 us
constexpr int CELL = 16, STEP = 8;              // a cell: 16 bins (150 kHz), every 75 kHz
constexpr int CELLS = (N - CELL) / STEP + 1;
constexpr int MIN_FRAMES = 8, GAP_FRAMES = 3, MAX_FRAMES = 900;   // 0.9 ms .. 96 ms
constexpr size_t KEEP = 480000;                 // IQ kept (200 ms)
constexpr double LINK_TIMEOUT_S = 60, AVG_S = 3;

const std::vector<std::string> COLS = {"System", "Net ID", "Type", "Autopilot", "Armed", "Lat", "Lon", "Alt m",
                                       "Height m", "Speed m/s", "Heading °", "Air rate", "Signal dBFS", "Frames", "Age s"};

std::string fmt(const char* f, double v) {
    char b[64];
    snprintf(b, sizeof b, f, v);
    return b;
}

// PN9 (x^9 + x^5 + 1, all ones) as the bytes the radio chip XORs
std::vector<uint8_t> pn9(int n) {
    std::vector<uint8_t> o(static_cast<size_t>(n));
    unsigned s = 0x1FF;
    for (auto& b : o) {
        b = static_cast<uint8_t>(s & 0xFF);
        for (int i = 0; i < 8; i++) s = (s >> 1) | ((((s >> 0) ^ (s >> 5)) & 1u) << 8);
    }
    return o;
}

uint16_t crc16_ibm(const uint8_t* p, size_t n, uint16_t c) {
    for (size_t i = 0; i < n; i++) {
        c ^= static_cast<uint16_t>(p[i] << 8);
        for (int k = 0; k < 8; k++) c = static_cast<uint16_t>(c & 0x8000 ? (c << 1) ^ 0x8005 : c << 1);
    }
    return c;
}

struct Burst { int cell; uint64_t f0, f1; float power; };

struct System {
    std::string id;
    int net = 0, sys = 0;
    int type = -1, autopilot = -1;
    bool armed = false, on_map = false;
    double lat = NAN, lon = NAN;
    float alt = NAN, height = NAN, speed = NAN, heading = NAN, rssi = NAN;
    double last = 0, pos_t = -1e9, table_t = -1e9;
    uint64_t frames = 0;
    int rate = 0;
};
struct Link { uint64_t packets = 0, mav = 0; double last = 0; };

class Sik : public kp::Decoder {
public:
    explicit Sik(kp::Host& h) : Decoder(h), pn_(pn9(260)) {
        in_ = kfft_alloc_complex(N);
        out_ = kfft_alloc_complex(N);
        plan_ = kfft_plan_dft_1d(N, in_, out_, KFFT_FORWARD);
        for (int i = 0; i < N; i++) win_[i] = 0.5f - 0.5f * std::cos(2 * kp::PI * (i + 0.5f) / N);
        host.table_columns(COLS);
    }
    ~Sik() override {
        kfft_destroy_plan(plan_);
        kfft_free(in_);
        kfft_free(out_);
    }

    void reset() override {
        x_.clear();
        a0_ = frame_ = 0;
        for (auto& s : run_) s = Run{};
        std::fill(std::begin(floor_), std::end(floor_), 0.f);
        pending_.clear();
        psd_.clear();
        sys_.clear();
        links_.clear();
        maybe_.clear();
        host.table_columns(COLS);
        fact_t_ = -1e9;
    }

    void option(const std::string& key, const std::string& value) override {
        if (key == "rate") rate_ = atoi(value.c_str());
        else if (key == "sens") thr_ = std::pow(10.f, static_cast<float>(std::clamp(atof(value.c_str()), 3.0, 20.0)) / 10);
    }

    void process(const kp::cf* x, size_t n) override {
        now_ = host.time();
        blk_ = a0_ + x_.size();
        x_.insert(x_.end(), x, x + n);
        while ((frame_ + 1) * N <= a0_ + x_.size()) spectrum();
        handle_pending();
        if (x_.size() > KEEP + 200000) {
            const size_t d = (x_.size() - KEEP) / N * N;
            x_.erase(x_.begin(), x_.begin() + static_cast<long>(d));
            a0_ += d;
        }
        housekeeping();
    }

private:
    struct Run { bool on = false; uint64_t f0 = 0, last = 0; double sum = 0; int cnt = 0; };
    std::vector<uint8_t> pn_;
    kfft_complex *in_, *out_;
    kfft_plan plan_;
    float win_[N];
    std::vector<kp::cf> x_;
    uint64_t a0_ = 0, blk_ = 0, frame_ = 0;
    double now_ = 0, fact_t_ = -1e9;
    float floor_[CELLS] = {};
    Run run_[CELLS];
    std::deque<std::vector<float>> psd_;        // the last MAX_FRAMES + frames, newest at the back
    std::vector<Burst> pending_;
    int rate_ = 0;                              // 0 = every rate
    float thr_ = 4;
    std::map<std::string, System> sys_;
    std::map<int, Link> links_;
    std::map<int, int> maybe_;                  // networks read only without a CRC, packets
    uint64_t n_burst_ = 0, n_pkt_ = 0, n_mav_ = 0;

    double time_of(double idx) const { return now_ + (idx - static_cast<double>(blk_)) / FS; }

    void spectrum() {
        const kp::cf* p = &x_[frame_ * N - a0_];
        for (int i = 0; i < N; i++) { in_[i][0] = p[i].real() * win_[i]; in_[i][1] = p[i].imag() * win_[i]; }
        kfft_execute(plan_);
        std::vector<float> pw(N);               // lowest frequency first
        for (int i = 0; i < N; i++) {
            const int k = (i + N / 2) % N;
            pw[i] = out_[k][0] * out_[k][0] + out_[k][1] * out_[k][1];
        }
        for (int c = 0; c < CELLS; c++) {
            float s = 0;
            for (int i = 0; i < CELL; i++) s += pw[c * STEP + i];
            s /= CELL;
            float& fl = floor_[c];
            if (fl <= 0) fl = s;
            const bool hot = s > thr_ * fl;
            fl += (hot ? 0.0004f : 0.02f) * (s - fl);
            Run& r = run_[c];
            if (hot) {
                if (!r.on) r = Run{true, frame_, frame_, 0, 0};
                r.last = frame_;
                r.sum += s;
                r.cnt++;
            }
            if (r.on && (frame_ - r.last > GAP_FRAMES || frame_ - r.f0 >= MAX_FRAMES)) {
                if (r.last - r.f0 + 1 >= MIN_FRAMES && r.last - r.f0 < MAX_FRAMES - 1)
                    pending_.push_back({c, r.f0, r.last, static_cast<float>(r.sum / r.cnt)});
                r.on = false;
            }
        }
        psd_.push_back(std::move(pw));
        if (psd_.size() > MAX_FRAMES + 40) psd_.pop_front();
        frame_++;
    }

    // the strongest of overlapping cells first; a burst waits until its
    // neighbours have closed too
    void handle_pending() {
        std::sort(pending_.begin(), pending_.end(), [](const Burst& a, const Burst& b) { return a.power > b.power; });
        std::vector<Burst> later;
        std::vector<Burst> done;
        for (const Burst& b : pending_) {
            if (frame_ - b.f1 < 2 * GAP_FRAMES + 4) { later.push_back(b); continue; }
            bool dup = false;
            for (const Burst& d : done)
                if (std::abs(d.cell - b.cell) <= 4 && d.f0 <= b.f1 && b.f0 <= d.f1) { dup = true; break; }
            if (dup) continue;
            done.push_back(b);
            n_burst_++;
            burst(b);
        }
        pending_.swap(later);
    }

    void burst(const Burst& b) {
        // its centre: the power-weighted mean within +-190 kHz of the cell
        const int mid = b.cell * STEP + CELL / 2, lo = std::max(0, mid - 20), hi = std::min(N - 1, mid + 20);
        std::vector<double> m(static_cast<size_t>(hi - lo + 1), 0);
        const uint64_t oldest = frame_ - psd_.size();
        for (uint64_t f = std::max(b.f0, oldest); f <= b.f1; f++)
            for (int i = lo; i <= hi; i++) m[static_cast<size_t>(i - lo)] += psd_[f - oldest][static_cast<size_t>(i)];
        std::vector<double> sorted = m;
        std::nth_element(sorted.begin(), sorted.begin() + static_cast<long>(sorted.size() / 4), sorted.end());
        const double nf = sorted[sorted.size() / 4] * 1.5;
        double s = 0, w = 0;
        for (int i = lo; i <= hi; i++) {
            const double p = m[static_cast<size_t>(i - lo)] - nf;
            if (p > 0) { s += p * i; w += p; }
        }
        const double fc = w > 0 ? (s / w - N / 2) * FS / N : (mid - N / 2) * FS / N;
        const int64_t from = static_cast<int64_t>(b.f0) * N - 2 * N, to = static_cast<int64_t>(b.f1 + 1) * N + 2 * N;
        const size_t i0 = static_cast<size_t>(std::max<int64_t>(from - static_cast<int64_t>(a0_), 0));
        const size_t i1 = std::min(x_.size(), static_cast<size_t>(std::max<int64_t>(to - static_cast<int64_t>(a0_), 0)));
        if (i1 <= i0 + 1000) return;
        static const int RATES[] = {64, 96, 128, 48, 32, 24, 16, 192, 250};
        for (int r : RATES) {
            if (rate_ && r != rate_) continue;
            if (demod(i0, i1, fc, r)) return;
        }
    }

    bool demod(size_t i0, size_t i1, double fc, int kbps) {
        const double rate = kbps * 1e3, dev = std::min(rate, 158750.0);
        const int D = std::max(1, static_cast<int>(FS / (rate * 8)));
        const double fs = FS / D, sps = fs / rate;
        // mix, low-pass, decimate
        const int nt = std::min(8 * D + 1, 161) | 1;
        std::vector<float> h = kp::fir_lowpass(nt, static_cast<float>(std::min(dev + 0.6 * rate + 12e3, 0.45 * fs)), FS);
        const size_t len = i1 - i0;
        std::vector<kp::cf> m(len);
        kp::cf ph(1, 0);
        const kp::cf st = std::polar(1.f, static_cast<float>(-2 * M_PI * fc / FS));
        for (size_t i = 0; i < len; i++) {
            m[i] = x_[i0 + i] * ph;
            ph *= st;
            if ((i & 1023) == 0) ph /= std::abs(ph);
        }
        std::vector<float> sum{0.f};            // prefix sums of the discriminator
        std::vector<double> psum{0.0};
        kp::cf pv(0, 0);
        const size_t nd = len > static_cast<size_t>(nt) ? (len - static_cast<size_t>(nt)) / static_cast<size_t>(D) : 0;
        for (size_t k = 0; k < nd; k++) {
            kp::cf a(0, 0);
            const kp::cf* p = &m[k * static_cast<size_t>(D)];
            for (int t = 0; t < nt; t++) a += p[t] * h[static_cast<size_t>(t)];
            const kp::cf z = a * std::conj(pv);
            pv = a;
            psum.push_back(psum.back() + std::atan2(z.imag(), z.real()) * fs / (2 * M_PI));   // Hz
        }
        if (nd < static_cast<size_t>(60 * sps)) return false;
        // a bit's mean frequency, first sample at t
        auto bit = [&](double t) {
            auto at = [&](double u) {
                u = std::clamp(u, 0.0, static_cast<double>(psum.size()) - 1.001);
                const size_t i = static_cast<size_t>(u);
                const double f = u - static_cast<double>(i);
                return psum[i] + f * (psum[i + 1] - psum[i]);
            };
            return static_cast<float>((at(t + 0.9 * sps) - at(t + 0.1 * sps)) / (0.8 * sps));
        };
        // 16 preamble bits (0101.. or 1010..) + sync 0x2DD4
        constexpr int SB = 32;
        const uint32_t pats[2] = {0x55552DD4u, 0xAAAA2DD4u};
        const double last = static_cast<double>(psum.size()) - 70 * sps;
        double best = 0, bt = 0;
        float c0 = 0;
        for (double t = 0; t < last; t += 1) {
            float v[SB];
            for (int k = 0; k < SB; k++) v[k] = bit(t + k * sps);
            for (uint32_t pat : pats) {
                float s1 = 0, s0 = 0;
                int n1 = 0;
                for (int k = 0; k < SB; k++)
                    if ((pat >> (31 - k)) & 1) { s1 += v[k]; n1++; } else s0 += v[k];
                const float m1 = s1 / n1, m0 = s0 / (SB - n1), d = 0.5f * (m1 - m0), c = 0.5f * (m1 + m0);
                if (d < 0.4f * dev || d > 1.7f * dev) continue;
                float e = 0;
                for (int k = 0; k < SB; k++) {
                    const float r = v[k] - (((pat >> (31 - k)) & 1) ? m1 : m0);
                    e += r * r;
                }
                const double q = 1.0 - e / (SB * d * d);
                if (q > 0.6 && q > best) { best = q; bt = t; c0 = c; }
            }
            if (best > 0 && t > bt + 3 * sps) break;
        }
        if (best <= 0) return false;
        // the bytes, with a slow timing loop
        double t = bt + SB * sps;
        bool pb = (pats[0] & 1) != 0;
        std::vector<uint8_t> by;
        int need = 3 + 2;
        for (int i = 0; i < need * 8; i++) {
            if (t + sps > static_cast<double>(psum.size()) - 1) break;
            const float v = bit(t);
            const bool one = v > c0;
            if (one != pb) {                    // an edge: the half-bit window across it is centred when it averages c0
                const float mid = (bit(t - 0.5 * sps) - c0) / static_cast<float>(dev);
                t += 0.02 * sps * std::clamp(one ? -mid : mid, -1.f, 1.f);
            }
            pb = one;
            if (i % 8 == 0) by.push_back(0);
            if (one) by.back() |= static_cast<uint8_t>(0x80 >> (i % 8));
            t += sps;
            if (i == 23) {
                const int l = by[2] ^ pn_[2];
                need = 3 + l + 2;
            }
        }
        if (by.size() < 8 || by.size() < static_cast<size_t>(need)) return false;
        for (size_t i = 0; i < by.size(); i++) by[i] ^= pn_[i];
        const int net = by[0] << 8 | by[1], l = by[2];
        const uint8_t* body = &by[3];
        const uint16_t rx = static_cast<uint16_t>(body[l] << 8 | body[l + 1]);
        const bool crc = rx == crc16_ibm(by.data(), static_cast<size_t>(3 + l), 0) ||
                         rx == crc16_ibm(by.data(), static_cast<size_t>(3 + l), 0xFFFF);
        const std::vector<mav::Frame> fr = mav::find(body, static_cast<size_t>(l));
        if (!crc && fr.empty()) {
            // no check passed: noise, the ECC (Golay) mode, or an encrypted link
            return false;
        }
        // the packet's CRC failed (bit errors, maybe in the net ID): only a
        // network that was read before counts
        if (!crc && !links_.count(net) && ++maybe_[net] < 3) return true;
        const double off = static_cast<double>(a0_ + i0) + nt / 2;   // the filter's delay
        const double ts = time_of(off + bt * D), te = time_of(off + t * D);
        n_pkt_++;
        Link& lk = links_[net];
        lk.packets++;
        lk.last = now_;
        host.valid(ts, te);
        float pw = 0;
        const size_t pa = static_cast<size_t>(bt * D), pe = std::min(len, static_cast<size_t>(t * D));
        for (size_t i = pa; i < pe; i++) pw += std::norm(m[i]);
        const float db = 10 * std::log10(std::max(pw / static_cast<float>(std::max<size_t>(pe - pa, 1)), 1e-12f));
        if (host.raw_wanted()) {
            std::string s = "net=" + std::to_string(net) + " ";
            char h2[3];
            for (int i = 0; i < l; i++) { snprintf(h2, sizeof h2, "%02x", body[i]); s += h2; }
            host.raw(s);
        }
        int who = -1;
        bool one = true;
        for (const mav::Frame& f : fr) {
            n_mav_++;
            lk.mav++;
            if (who < 0) who = f.sys;
            else if (who != f.sys) one = false;
            on_frame(net, kbps, db, f);
        }
        if (who >= 0 && one) {
            talk(sid(net, who), sys_[sid(net, who)], ts, te, fc + c0, rate);
        } else if (fr.empty() && !lk.mav && lk.packets > 1) {
            kp::Talker k;                       // no MAVLink read on this network: both ends under one name
            k.id = "Net " + std::to_string(net);
            k.label = "SiK radio, no MAVLink read";
            send(k, ts, te, fc + c0, rate);
        }
        return true;
    }

    static std::string sid(int net, int sys) { return "Net " + std::to_string(net) + " sys " + std::to_string(sys); }

    void send(kp::Talker& k, double ts, double te, double f, double rate) {
        k.start_s = ts;
        k.end_s = te;
        k.packet = true;
        k.freq_hz = f;
        k.bw_hz = std::min(3.2 * rate, 250e3);
        k.avg_s = AVG_S;
        k.keep_s = 300;
        host.talker(k);
    }
    void talk(const std::string& id, const System& s, double ts, double te, double f, double rate) {
        kp::Talker k;
        k.id = id;
        k.label = mav::type_name(s.type);
        send(k, ts, te, f, rate);
    }

    void on_frame(int net, int kbps, float db, const mav::Frame& f) {
        System& s = sys_[sid(net, f.sys)];
        if (!s.frames) {
            s.id = sid(net, f.sys);
            s.net = net;
            s.sys = f.sys;
            host.event("New MAVLink system " + std::to_string(f.sys) + " on SiK network " + std::to_string(net) + " (" +
                       std::to_string(kbps) + " kbit/s)");
        }
        s.frames++;
        s.last = now_;
        s.rssi = db;
        s.rate = kbps;
        const mav::Info m = mav::info(f);
        if (m.type >= 0) {
            if (s.type != m.type) host.event(s.id + ": " + mav::type_name(m.type));
            if (s.type >= 0 && s.armed != m.armed) host.event(s.id + (m.armed ? ": armed" : ": disarmed"));
            s.type = m.type;
            s.autopilot = m.autopilot;
            s.armed = m.armed;
        }
        if (std::isfinite(m.lat)) { s.lat = m.lat; s.lon = m.lon; s.pos_t = now_; }
        if (std::isfinite(m.alt)) s.alt = m.alt;
        if (std::isfinite(m.height)) s.height = m.height;
        if (std::isfinite(m.speed)) s.speed = m.speed;
        if (std::isfinite(m.heading)) s.heading = m.heading;
        if (!m.text.empty()) host.event(s.id + ": " + kp::printable(m.text), 5);
        if (std::isfinite(m.lat)) {
            kp::MapPoint p;
            p.id = s.id;
            p.lat = s.lat;
            p.lon = s.lon;
            p.label = s.id;
            p.kind = "aircraft";
            p.heading = s.heading;
            p.altitude_m = s.alt;
            if (std::isfinite(s.speed)) p.speed_kmh = s.speed * 3.6f;
            p.info = std::string("Type: ") + mav::type_name(s.type) + "\nSiK network: " + std::to_string(net) +
                     (std::isfinite(s.height) ? "\nHeight: " + fmt("%.0f m above home", s.height) : "");
            p.ttl_s = LINK_TIMEOUT_S;
            host.map_point(p);
            s.on_map = true;
        }
        if (now_ - s.table_t >= 0.5) { s.table_t = now_; row(s); }
    }

    void row(const System& s) {
        auto num = [](const char* f, double v) { return std::isfinite(v) ? fmt(f, v) : std::string(); };
        host.table_row(s.id, {s.id, std::to_string(s.net), mav::type_name(s.type), mav::autopilot_name(s.autopilot),
                              s.type < 0 ? "" : s.armed ? "armed" : "no", num("%.6f", s.lat), num("%.6f", s.lon),
                              num("%.0f", s.alt), num("%.0f", s.height), num("%.1f", s.speed), num("%.0f", s.heading),
                              std::to_string(s.rate) + " k", num("%.1f", s.rssi), std::to_string(s.frames),
                              fmt("%.0f", std::isfinite(s.lat) ? now_ - s.pos_t : 0)});
    }

    void housekeeping() {
        if (now_ - fact_t_ < 1) return;
        fact_t_ = now_;
        for (auto it = sys_.begin(); it != sys_.end();) {
            if (now_ - it->second.last > LINK_TIMEOUT_S) {
                host.table_remove(it->first);
                if (it->second.on_map) host.map_remove(it->first);
                it = sys_.erase(it);
            } else ++it;
        }
        std::string n;
        for (auto it = links_.begin(); it != links_.end();) {
            if (now_ - it->second.last > LINK_TIMEOUT_S) { it = links_.erase(it); continue; }
            n += (n.empty() ? "" : ", ") + std::to_string(it->first) + (it->second.mav ? "" : " (no MAVLink read)");
            ++it;
        }
        host.fact("SiK networks", n.empty() ? "none heard" : n);
        host.fact("Packets", std::to_string(n_pkt_) + " (" + std::to_string(n_mav_) + " MAVLink frames, " +
                                 std::to_string(n_burst_) + " bursts tried)");
    }
};

}  // namespace

KRAKEN_PLUGIN(Sik, {.id = "sik",
                    .name = "Drone telemetry: SiK radio + MAVLink",
                    .category = "Telemetry & tracking",
                    .description = "Telemetry radios with the SiK firmware (3DR, Holybro, RFD900 ...; 433 / 868 / 915 MHz, "
                                   "frequency hopping) and the MAVLink in them: aircraft type, armed state, position, "
                                   "height, speed. Every hop inside the VFO's full 2.4 MHz is read; each aircraft and "
                                   "each ground station gets its own DoA and aircraft appear on the 🗺 Map",
                    .version = "1.0",
                    .sample_rate = FS,
                    .min_vfo_rate = FS,
                    .author = "KrakenSDR",
                    .options = {{"rate", "Air rate", "0",
                                 "0=Every rate|16=16 kbit/s|24=24 kbit/s|32=32 kbit/s|48=48 kbit/s|64=64 kbit/s (default)|"
                                 "96=96 kbit/s|128=128 kbit/s|192=192 kbit/s|250=250 kbit/s",
                                 "The radios' AIR_SPEED; one rate costs less CPU than trying them all"},
                                {"sens", "Burst detection", "6", "4=4 dB (sensitive)|6=6 dB|9=9 dB|12=12 dB (strong only)",
                                 "How far above the noise a burst must rise to be tried"}},
                    .map = true,
                    .manual_only = true,
                    .talkers = true,
                    .lock_vfo = true})
