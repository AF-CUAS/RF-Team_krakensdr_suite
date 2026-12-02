// remoteid - drone Remote ID (ASTM F3411) in Bluetooth legacy advertisements
// (Bluetooth 4, 1 Mbit/s GFSK, channels 37 / 38 / 39 = 2402 / 2426 / 2480 MHz).
// Out of the bare KrakenSDR's range: needs the KrakenSDR Wideband. README.md.

#include "kraken_plugin.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace {

constexpr double FS = 2.4e6, SPB = 2.4;         // samples per bit
constexpr int SYNC = 40;                        // preamble + access address
constexpr int MAX_BITS = (2 + 37 + 3) * 8;
constexpr int NEED = static_cast<int>((SYNC + MAX_BITS + 4) * SPB) + 8;
constexpr double TIMEOUT_S = 60, AVG_S = 5;

const std::vector<std::string> COLS = {"UAS ID", "Address", "Type", "Status", "Lat", "Lon", "Alt m", "Height m", "Speed m/s",
                                       "Track °", "Climb m/s", "Operator lat", "Operator lon", "Operator ID", "Description",
                                       "Signal dBFS", "Messages"};

std::string fmt(const char* f, double v) {
    char b[64];
    snprintf(b, sizeof b, f, v);
    return b;
}
std::string num(const char* f, double v) { return std::isfinite(v) ? fmt(f, v) : std::string(); }
std::string text(const uint8_t* p, int n) {
    std::string s;
    for (int i = 0; i < n && p[i]; i++) s += p[i] >= 32 && p[i] < 127 ? static_cast<char>(p[i]) : '?';
    while (!s.empty() && s.back() == ' ') s.pop_back();
    return s;
}
int32_t i32(const uint8_t* p) { int32_t v; std::memcpy(&v, p, 4); return v; }
float altitude(const uint8_t* p) {
    const unsigned v = p[0] | p[1] << 8;
    return v ? v * 0.5f - 1000.f : NAN;         // 0 = unknown
}
const char* ua_type(int t) {
    static const char* const T[] = {"not declared", "aeroplane", "helicopter / multirotor", "gyroplane", "hybrid lift",
                                    "ornithopter", "glider", "kite", "free balloon", "captive balloon", "airship",
                                    "parachute", "rocket", "tethered", "ground obstacle", "other"};
    return t >= 0 && t < 16 ? T[t] : "";
}
const char* status_name(int s) {
    static const char* const T[] = {"undeclared", "on ground", "airborne", "EMERGENCY", "Remote ID failure"};
    return s >= 0 && s < 5 ? T[s] : "";
}

struct Drone {
    std::string mac, uas, op_id, desc;
    int type = -1, status = -1;
    double lat = NAN, lon = NAN, op_lat = NAN, op_lon = NAN;
    float alt = NAN, height = NAN, speed = NAN, track = NAN, climb = NAN, rssi = NAN;
    double last = 0, table_t = -1e9;
    uint64_t msgs = 0;
    bool on_map = false;
    std::string map_id;
    std::string id() const { return uas.empty() ? mac : uas; }
};

class RemoteId : public kp::Decoder {
public:
    explicit RemoteId(kp::Host& h) : Decoder(h) {
        // preamble 10101010.. (first bit = the address's first), address 0x8E89BED6, LSB first
        const uint32_t aa = 0x8E89BED6u;
        for (int i = 0; i < 8; i++) s_[i] = (i % 2 == 0) == ((aa & 1) == 0) ? -1.f : 1.f;
        for (int i = 0; i < 32; i++) s_[8 + i] = (aa >> i) & 1 ? 1.f : -1.f;
        host.table_columns(COLS);
    }
    void reset() override {
        x_.clear();
        d_.clear();
        a0_ = 0;
        pos_ = 0;
        floor_ = 0;
        drones_.clear();
        host.table_columns(COLS);
        fact_t_ = -1e9;
    }
    void process(const kp::cf* x, size_t n) override {
        now_ = host.time();
        blk_ = a0_ + x_.size();
        // which advertising channel, and where in the input
        const double rf = host.rf_hz();
        if (rf != rf_) {
            rf_ = rf;
            chan_ = -1;
            off_ = 0;
            static const double F[3] = {2402e6, 2426e6, 2480e6};
            for (int i = 0; i < 3; i++)
                if (std::isfinite(rf) && std::fabs(F[i] - rf) <= 600e3) { chan_ = 37 + i; off_ = F[i] - rf; }
        }
        const double inc = -2 * M_PI * off_ / FS;
        for (size_t i = 0; i < n; i++) {
            const kp::cf v = off_ == 0 ? x[i] : x[i] * std::polar(1.f, static_cast<float>(ph_));
            ph_ = std::fmod(ph_ + inc, 2 * M_PI);
            const kp::cf z = v * std::conj(pv_);
            pv_ = v;
            const float p = std::norm(v);
            x_.push_back(p);
            if (p < 4 * floor_ || floor_ <= 0) floor_ += (floor_ > 0 ? 2e-5f : 1.f) * (p - floor_);
            else floor_ *= 1.000002f;             // a strong signal: the floor creeps up
            d_.push_back(std::atan2(z.imag(), z.real()));
        }
        const size_t end = x_.size() > static_cast<size_t>(NEED) ? x_.size() - NEED : 0;
        size_t j = std::max<size_t>(pos_, 2);
        while (j < end) {
            if (x_[j] + x_[j + 4] + x_[j + 8] + x_[j + 12] < 4 * 1.6f * floor_ || corr(static_cast<double>(j)) < 14.f) { j++; continue; }
            double t = static_cast<double>(j), b = 0;
            for (double u = static_cast<double>(j); u < static_cast<double>(j) + 4; u += 0.2)
                if (const double c = corr(u); c > b) { b = c; t = u; }
            const int used = packet(t);
            j = used ? static_cast<size_t>(t + used * SPB) : j + 1;
        }
        const size_t keep = std::min(j, end), drop = keep > 8 ? keep - 8 : 0;
        x_.erase(x_.begin(), x_.begin() + static_cast<long>(drop));
        d_.erase(d_.begin(), d_.begin() + static_cast<long>(drop));
        a0_ += drop;
        pos_ = j - drop;
        housekeeping();
    }

private:
    float s_[SYNC];
    std::vector<float> x_, d_;                  // |x|^2, phase step
    kp::cf pv_{0, 0};
    uint64_t a0_ = 0, blk_ = 0, n_adv_ = 0, n_rid_ = 0;
    size_t pos_ = 0;
    double now_ = 0, rf_ = NAN, off_ = 0, ph_ = 0, fact_t_ = -1e9;
    float floor_ = 0;
    int chan_ = -1;
    std::map<std::string, Drone> drones_;       // by Bluetooth address

    float d2(double t) const {
        const size_t i = static_cast<size_t>(t);
        const float f = static_cast<float>(t - static_cast<double>(i));
        const float a = 0.5f * (d_[i] + d_[i + 1]), b = 0.5f * (d_[i + 1] + d_[i + 2]);
        return a + f * (b - a);
    }
    // the address is balanced enough that a frequency offset cancels
    float corr(double t0) const {
        float c = 0, m = 0;
        for (int k = 0; k < SYNC; k++) {
            const float v = d2(t0 + (k + 0.5) * SPB);
            c += s_[k] * v;
            m += v;
        }
        float ss = 0;
        for (float v : s_) ss += v;
        return c - m * ss / SYNC;
    }

    int packet(double t0) {
        float s1 = 0, s0 = 0;
        int n1 = 0, n0 = 0;
        float v[SYNC];
        for (int k = 0; k < SYNC; k++) {
            v[k] = d2(t0 + (k + 0.5) * SPB);
            if (s_[k] > 0) { s1 += v[k]; n1++; } else { s0 += v[k]; n0++; }
        }
        const float m1 = s1 / n1, m0 = s0 / n0, c = 0.5f * (m1 + m0), dev = 0.5f * (m1 - m0);
        if (dev < 0.2f || dev > 1.2f) return 0;
        int err = 0;
        for (int k = 0; k < SYNC; k++) err += (v[k] > c) != (s_[k] > 0);
        if (err > 2) return 0;
        uint8_t by[2 + 37 + 3 + 1] = {};
        double t = t0 + (SYNC + 0.5) * SPB;
        float pv = v[SYNC - 1];
        uint8_t w = static_cast<uint8_t>(0x40 | chan_);      // whitening x^7 + x^4 + 1, seeded with the channel
        int nb = 16;
        if (chan_ < 0) return 0;
        for (int i = 0; i < nb; i++) {
            const float y = d2(t);
            bool bit = y > c;
            if (bit != (pv > c)) {
                const float mid = d2(t - 0.5 * SPB) - c;
                t += 0.03 * std::clamp((pv - y) * mid / (dev * dev), -1.f, 1.f);
            }
            pv = y;
            t += SPB;
            const bool wb = (w & 1) != 0;       // x^7 output
            w = static_cast<uint8_t>(w >> 1);
            if (wb) w ^= 0x44;
            if (bit != wb) by[i / 8] |= static_cast<uint8_t>(1 << (i % 8));
            if (i == 15) {
                const int len = by[1] & 0x3F;
                if (len < 6 || len > 37) return 0;
                nb = (2 + len + 3) * 8;
            }
        }
        const int len = by[1] & 0x3F;
        uint32_t crc = 0x555555;                // bit-serial, poly 0x00065B, LSB first on air
        for (int i = 0; i < (2 + len) * 8; i++) {
            const uint32_t fb = ((crc >> 23) & 1) ^ ((by[i / 8] >> (i % 8)) & 1);
            crc = (crc << 1) & 0xFFFFFF;
            if (fb) crc ^= 0x00065B;
        }
        uint32_t rx = 0;                        // sent most significant bit first
        for (int i = 0; i < 24; i++) rx = rx << 1 | ((by[2 + len + i / 8] >> (i % 8)) & 1);
        if (rx != crc) return 0;
        n_adv_++;
        const int bits = SYNC + (2 + len + 3) * 8;
        adv(by, len, t0, bits);
        return bits;
    }

    void adv(const uint8_t* by, int len, double t0, int bits) {
        const int type = by[0] & 15;
        if (type != 0 && type != 2 && type != 6) return;     // ADV_IND, ADV_NONCONN_IND, ADV_SCAN_IND
        const uint8_t* a = by + 2;
        char mac[20];
        snprintf(mac, sizeof mac, "%02X:%02X:%02X:%02X:%02X:%02X", a[5], a[4], a[3], a[2], a[1], a[0]);
        for (int i = 6; i + 1 < len;) {
            const int l = a[i];
            if (!l || i + 1 + l > len) break;
            const uint8_t* d = a + i + 1;       // type, data
            if (d[0] == 0x16 && l >= 1 + 2 + 2 + 25 && d[1] == 0xFA && d[2] == 0xFF && d[3] == 0x0D)
                message(mac, d + 5, t0, bits);
            i += 1 + l;
        }
    }

    void message(const std::string& mac, const uint8_t* m, double t0, int bits) {
        n_rid_++;
        const double ts = now_ + (static_cast<double>(a0_) + t0 - static_cast<double>(blk_)) / FS, te = ts + bits * SPB / FS;
        host.valid(ts, te);
        Drone& r = drones_[mac];
        const bool fresh = r.msgs == 0;
        r.mac = mac;
        r.msgs++;
        r.last = now_;
        float pw = 0;
        const size_t i0 = static_cast<size_t>(t0);
        for (size_t i = i0; i < i0 + 200; i++) pw += x_[i];
        r.rssi = 10 * std::log10(std::max(pw / 200, 1e-12f));
        if (host.raw_wanted()) {
            std::string s = mac + " ";
            char h[3];
            for (int i = 0; i < 25; i++) { snprintf(h, sizeof h, "%02x", m[i]); s += h; }
            host.raw(s);
        }
        bool pos = false;
        switch (m[0] >> 4) {
            case 0: {                           // Basic ID
                const int idt = m[1] >> 4;
                const std::string u = idt == 1 || idt == 2 ? text(m + 2, 20) : "";   // serial number / registration
                if (idt == 1 || r.uas.empty()) if (!u.empty()) r.uas = u;
                r.type = m[1] & 15;
                break;
            }
            case 1:                             // Location / vector
                r.status = m[1] >> 4;
                r.track = m[2] <= 180 ? m[2] + ((m[1] & 2) ? 180 : 0) : NAN;
                r.speed = m[3] == 255 ? NAN : (m[1] & 1) ? m[3] * 0.75f + 63.75f : m[3] * 0.25f;
                r.climb = m[4] == 126 ? NAN : static_cast<int8_t>(m[4]) * 0.5f;
                if (const int32_t la = i32(m + 5), lo = i32(m + 9); (la || lo) && std::abs(la) <= 900000000) {
                    r.lat = la * 1e-7;
                    r.lon = lo * 1e-7;
                    pos = true;
                }
                r.alt = altitude(m + 15);
                r.height = altitude(m + 17);
                break;
            case 3: r.desc = text(m + 2, 23); break;        // Self ID
            case 4:                             // System: the operator
                if (const int32_t la = i32(m + 2), lo = i32(m + 6); (la || lo) && std::abs(la) <= 900000000) {
                    r.op_lat = la * 1e-7;
                    r.op_lon = lo * 1e-7;
                }
                break;
            case 5: r.op_id = text(m + 2, 20); break;       // Operator ID
            default: break;
        }
        if (fresh) host.event("New drone Remote ID from " + mac);
        kp::Talker k;
        k.id = r.id();
        k.label = r.type >= 0 ? ua_type(r.type) : "Remote ID";
        k.start_s = ts;
        k.end_s = te;
        k.packet = true;
        k.avg_s = AVG_S;
        k.keep_s = 300;
        host.talker(k);
        if (pos) map(r);
        if (now_ - r.table_t >= 0.5) { r.table_t = now_; row(r); }
    }

    void map(Drone& r) {
        if (r.on_map && r.map_id != r.id()) host.map_remove(r.map_id);    // its ID became known
        kp::MapPoint p;
        p.id = r.map_id = r.id();
        p.lat = r.lat;
        p.lon = r.lon;
        p.kind = "aircraft";
        p.heading = r.track;
        p.altitude_m = r.alt;
        if (std::isfinite(r.speed)) p.speed_kmh = r.speed * 3.6f;
        p.info = "Remote ID: " + r.id() + "\nType: " + ua_type(r.type) + "\nStatus: " + status_name(r.status) +
                 (r.desc.empty() ? "" : "\nDescription: " + r.desc);
        p.ttl_s = TIMEOUT_S;
        host.map_point(p);
        r.on_map = true;
        if (std::isfinite(r.op_lat)) {
            kp::MapPoint o;
            o.id = ("op " + r.id()).substr(0, 32);
            o.lat = r.op_lat;
            o.lon = r.op_lon;
            o.label = "Operator";
            o.kind = "person";
            o.info = "Operator of " + r.id() + (r.op_id.empty() ? "" : "\nOperator ID: " + r.op_id);
            o.ttl_s = TIMEOUT_S;
            host.map_point(o);
        }
    }
    void row(const Drone& r) {
        host.table_row(r.mac, {r.uas, r.mac, ua_type(r.type), status_name(r.status), num("%.6f", r.lat), num("%.6f", r.lon),
                               num("%.0f", r.alt), num("%.0f", r.height), num("%.1f", r.speed), num("%.0f", r.track),
                               num("%.1f", r.climb), num("%.6f", r.op_lat), num("%.6f", r.op_lon), r.op_id, r.desc,
                               num("%.1f", r.rssi), std::to_string(r.msgs)});
    }
    void housekeeping() {
        if (now_ - fact_t_ < 1) return;
        fact_t_ = now_;
        for (auto it = drones_.begin(); it != drones_.end();) {
            if (now_ - it->second.last > TIMEOUT_S) {
                host.table_remove(it->first);
                if (it->second.on_map) host.map_remove(it->second.map_id);
                it = drones_.erase(it);
            } else ++it;
        }
        host.fact("Channel", chan_ < 0 ? "none: tune to 2402, 2426 or 2480 MHz (KrakenSDR Wideband)" : std::to_string(chan_));
        host.fact("Advertisements", std::to_string(n_adv_) + " read, " + std::to_string(n_rid_) + " Remote ID messages");
        host.fact("Drones", std::to_string(drones_.size()));
    }
};

}  // namespace

KRAKEN_PLUGIN(RemoteId, {.id = "remoteid",
                         .name = "Drone Remote ID (Bluetooth)",
                         .category = "Telemetry & tracking",
                         .description = "The ID, position and operator position drones broadcast by law (ASTM F3411), in "
                                        "Bluetooth 4 advertisements on 2402, 2426 and 2480 MHz: tune to one of them. Needs "
                                        "the KrakenSDR Wideband. Drones that send it only by Wi-Fi or Bluetooth 5 long "
                                        "range are not heard. Each drone gets its own DoA and appears on the 🗺 Map",
                         .version = "1.0",
                         .sample_rate = FS,
                         .min_vfo_rate = 2.0e6,
                         .author = "KrakenSDR",
                         .map = true,
                         .manual_only = true,
                         .talkers = true,
                         .lock_vfo = true})
