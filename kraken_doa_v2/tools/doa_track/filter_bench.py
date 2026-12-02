#!/usr/bin/env python3
"""Offline filter bench for the bearing tracker: replays DoA recordings made
with Raw frames on, scores filters against the drone's own GPS log, and finds
better settings (docs/dev/doa-tracking.md "Filter bench"). Needs python3 and
g++ only; run it on any Linux machine, the receiver isn't involved.

  filter_bench.py --flight REC.sqlite air.pos                 compare the filters
  ... --set q=200,meas_k=4 --set profile=fast,gate=2          more settings
  ... --filter my_filter.py                                   a filter of your own (example_filter.py)
  ... --tune                                                  search for the best settings
  ... --check REC2.sqlite air2.pos                            a flight that is scored but not tuned on
  filter_bench.py --verify REC.sqlite                         the replay equals the live tracker?
  filter_bench.py --align FlightLog.csv air.pos               the clock error of a FlightLog

GPS log: RTKLIB .pos or Emlid .LLH (best), CSV with a time, latitude and
longitude column (PX4 FlightLog, Airdata), or GPX. FILE@SECONDS adds seconds
to that log's times (a wrong clock). --flight and --check can be repeated.
"""
import argparse, bisect, csv, importlib.util, json, math, os, re, sqlite3, subprocess, sys
import xml.etree.ElementTree as ET
from datetime import datetime, timezone

HERE = os.path.dirname(os.path.abspath(__file__))
GRID_MS = 100            # the bearing is scored every 100 ms (the receiver publishes at 10 Hz)
WARMUP_MS = 2000         # not scored after the first signal
SILENCE_MS = 5000        # ... nor this long after the last frame with signal
NO_ESTIMATE = 90.0       # error of a filter without an estimate (a coin toss)
LOST_STATES = ('idle', 'lost')
GPST_MS = 18000.0        # GPS time is 18 s ahead of UTC (since 2017)
M_PER_DEG = 111320.0


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def die(msg):
    sys.exit('filter_bench: ' + msg)


def utc(ms):
    return datetime.fromtimestamp(ms / 1000, timezone.utc).strftime('%Y-%m-%d %H:%M:%S')


# ---- the GPS log -------------------------------------------------------------

def parse_time(s, utc_offset_h):
    """epoch ms, or None. A date without a zone is UTC + utc_offset_h."""
    s = s.strip()
    try:
        v = float(s)
        for lim, mul in ((1e17, 1e-6), (1e14, 1e-3), (1e11, 1.0), (1e8, 1e3)):
            if v > lim:
                return v * mul
        return None                       # seconds since the start: no use without a date
    except ValueError:
        pass
    iso = s[:-1] + '+00:00' if s.endswith(('Z', 'z')) else s
    iso = re.sub(r'\.(\d+)', lambda m: '.' + (m.group(1) + '000000')[:6], iso)   # Python < 3.11 wants 3 / 6 digits
    dt = None
    try:
        dt = datetime.fromisoformat(iso)
    except ValueError:
        for f in ('%Y/%m/%d %H:%M:%S.%f', '%Y/%m/%d %H:%M:%S', '%m/%d/%Y %H:%M:%S.%f', '%m/%d/%Y %H:%M:%S',
                  '%m/%d/%Y %I:%M:%S.%f %p', '%m/%d/%Y %I:%M:%S %p'):
            try:
                dt = datetime.strptime(iso, f)
                break
            except ValueError:
                pass
    if dt is None:
        return None
    if dt.tzinfo is None:
        return dt.replace(tzinfo=timezone.utc).timestamp() * 1000.0 - utc_offset_h * 3600e3
    return dt.timestamp() * 1000.0


def pick(cols, names, forced, what, required=True):
    if forced:
        if forced not in cols:
            die(f'no column "{forced}" in the GPS log; it has: {", ".join(cols)}')
        return forced
    norm = {re.sub(r'[^a-z0-9]', '', c.lower()): c for c in reversed(cols)}
    for n in names:
        if n in norm:
            return norm[n]
    if required:
        die(f'no {what} column found in the GPS log; name it with --{what}-col. It has: {", ".join(cols)}')
    return None


def read_rtklib(lines):
    """RTKLIB .pos / Emlid .LLH: date time lat lon height Q ... in GPS time, unless the header says UTC."""
    pts, shift = [], GPST_MS
    for l in lines:
        if l.startswith('%'):
            w = l[1:].split()
            if w and w[0] == 'UTC':
                shift = 0.0
            continue
        w = l.split()
        if len(w) < 5:
            continue
        t = parse_time(w[0] + ' ' + w[1], 0.0)
        try:
            lat, lon = float(w[2]), float(w[3])
        except ValueError:
            continue
        if t is not None:
            pts.append((t - shift, lat, lon))
    return pts


def read_gpx(path, a):
    pts = []
    for el in ET.parse(path).iter():
        if el.tag.rsplit('}', 1)[-1] != 'trkpt':
            continue
        for c in el:
            if c.tag.rsplit('}', 1)[-1] == 'time' and c.text:
                t = parse_time(c.text, a.gps_utc_offset)
                if t is not None:
                    pts.append((t, float(el.get('lat')), float(el.get('lon'))))
    return pts


def read_csv(lines, a):
    if lines[0].lower().startswith('sep='):
        lines = lines[1:]
    if not lines:
        return []
    rows = csv.DictReader(lines, delimiter=max(',;\t', key=lines[0].count), skipinitialspace=True)
    cols = [c for c in (rows.fieldnames or []) if c]
    tc = pick(cols, ('datetimeutc', 'timestampms', 'tsms', 'epochms', 'timestamp', 'epoch', 'unixtime', 'utc',
                     'timeutc', 'utctime', 'gpstime', 'datetime', 'time'), a.time_col, 'time')
    la = pick(cols, ('latitude', 'lat', 'gpslat', 'gpslatitude', 'osdlatitude', 'latdeg', 'latitudedeg'), a.lat_col, 'lat')
    lo = pick(cols, ('longitude', 'lon', 'lng', 'long', 'gpslon', 'gpslongitude', 'osdlongitude', 'londeg',
                     'longitudedeg'), a.lon_col, 'lon')
    # Airdata: whole seconds in datetime(utc), the fraction only in time(millisecond)
    el = None if a.time_col else pick(cols, ('timemillisecond', 'timemilliseconds'), None, 'elapsed', False)
    raw = []
    for r in rows:
        try:
            lat, lon = float(r[la]), float(r[lo])
            t = parse_time(r[tc] or '', a.gps_utc_offset)
            e = float(r[el]) if el else 0.0
        except (TypeError, ValueError):   # "ERR: ..." while the autopilot had no position
            continue
        if t is None:
            continue
        if abs(lat) > 90 or abs(lon) > 180:             # 1e-7 degrees (autopilots)
            lat, lon = lat * 1e-7, lon * 1e-7
        raw.append((t, e, lat, lon))
    if el and el != tc and raw:
        off = max(t - e for t, e, _, _ in raw)          # t is cut to the second: the largest difference is the true one
        return [(off + e, la_, lo_) for _, e, la_, lo_ in raw]
    return [(t, la_, lo_) for t, _, la_, lo_ in raw]


def load_gps(spec, a):
    """[(UTC epoch ms, lat, lon)] of FILE or FILE@SECONDS."""
    path, shift = spec, 0.0
    m = re.fullmatch(r'(.+)@([-+]?\d+(?:\.\d*)?)', spec)
    if m and not os.path.exists(spec):
        path, shift = m.group(1), float(m.group(2)) * 1000.0
    if not os.path.isfile(path):
        die(f'no such GPS log: {path}')
    if path.lower().endswith('.gpx'):
        pts = read_gpx(path, a)
    else:
        with open(path, newline='', encoding='utf-8-sig', errors='replace') as fh:
            lines = [l for l in fh.read().replace('\0', '').splitlines() if l.strip()]
        if not lines:
            die(f'{path} is empty')
        first = next((l for l in lines if not l.startswith('%')), '')
        if lines[0].startswith('%') or re.match(r'\d{4}/\d\d/\d\d\s+\d\d:\d\d:', first):
            pts = read_rtklib(lines)
        else:
            pts = read_csv(lines, a)
    pts = sorted((t + shift, lat, lon) for t, lat, lon in pts
                 if math.isfinite(lat) and math.isfinite(lon) and (abs(lat) > 1e-6 or abs(lon) > 1e-6))
    out = []
    for p in pts:
        if out and p[0] <= out[-1][0]:
            continue
        # a logger faster than its position source repeats it: the repeats would make a staircase
        if out and p[1:] == out[-1][1:] and p[0] - out[-1][0] < 1000:
            continue
        out.append(p)
    if len(out) < 2:
        die(f'{path}: no usable positions (a date and time, latitude and longitude on each line are needed; '
            'a time counted from the start of the flight is not enough)')
    return out


class Truth:
    """The drone's bearing from the station as a MUSIC azimuth (heading - compass)."""

    def __init__(self, pts, lat0, lon0, heading):
        self.t = [p[0] for p in pts]
        self.e = [wrap180(p[2] - lon0) * M_PER_DEG * math.cos(math.radians(lat0)) for p in pts]
        self.n = [(p[1] - lat0) * M_PER_DEG for p in pts]
        self.heading = heading
        gaps = sorted(b - a for a, b in zip(self.t, self.t[1:]))
        self.max_gap = max(2000.0, 3.0 * gaps[len(gaps) // 2])
        self.offset = 0.0                 # ms: GPS log's time = receiver time + offset

    def en(self, t_ms):
        t = t_ms + self.offset
        i = bisect.bisect_right(self.t, t)
        if i == 0 or i >= len(self.t):
            return None
        a, b = self.t[i - 1], self.t[i]
        if b - a > self.max_gap:
            return None
        f = (t - a) / (b - a)
        return self.e[i - 1] + f * (self.e[i] - self.e[i - 1]), self.n[i - 1] + f * (self.n[i] - self.n[i - 1])

    def az(self, t_ms):
        p = self.en(t_ms)
        if p is None:
            return None
        return (self.heading - math.degrees(math.atan2(p[0], p[1]))) % 360.0


def align(a, log, ref):
    """The seconds to add to log's times so that its track lies on ref's."""
    pl, pr = load_gps(log, a), load_gps(ref, a)
    lat0, lon0 = pr[0][1], pr[0][2]
    L, R = Truth(pl, lat0, lon0, 0.0), Truth(pr, lat0, lon0, 0.0)
    speed = [(math.hypot(L.e[i] - L.e[i - 1], L.n[i] - L.n[i - 1])) for i in range(1, len(L.t))]
    if sum(speed) < 100:
        die(f'{log}: the drone hardly moves in it, so its clock can not be found')
    idx = list(range(0, len(L.t), max(1, len(L.t) // 400)))

    def cost(off, step=1):
        d, n = 0.0, 0
        for i in idx[::step]:
            p = R.en(L.t[i] + off)
            if p is not None:
                d += min(50.0, math.hypot(p[0] - L.e[i], p[1] - L.n[i]))
                n += 1
        k = len(idx[::step])
        return (d + 50.0 * (k - n)) / k   # a point outside ref counts as 50 m off

    lo, hi = R.t[0] - L.t[-1], R.t[-1] - L.t[0]
    best = [(cost(lo + s * 1000.0, 4), lo + s * 1000.0) for s in range(int((hi - lo) / 1000) + 1)]
    best = min((cost(o), o) for _, o in sorted(best)[:20])
    for width, step in ((1500, 100), (150, 10)):
        best = min((cost(best[1] + s), best[1] + s) for s in range(-width, width + 1, step))
    if best[0] > 10.0:
        die(f'no time shift lays {log} on {ref} (best: {best[0]:.0f} m apart on average): another flight?')
    print(f'{best[1] / 1000:+.2f} s (the tracks are then {best[0]:.1f} m apart on average)')
    print(f'use it as  {log}@{best[1] / 1000:.2f}')
    return 0


# ---- the recording -----------------------------------------------------------

class Flight:
    def __init__(self, rec, vfo=None, want_cov=False):
        self.name = os.path.basename(rec)
        if not os.path.isfile(rec):
            die(f'no such recording: {rec}')
        try:
            db = sqlite3.connect(f'file:{os.path.abspath(rec)}?mode=ro', uri=True)
            db.row_factory = sqlite3.Row
            if not db.execute("select 1 from sqlite_master where name='frames'").fetchone():
                die(f'{rec} has no raw frames: tick Raw frames before starting the recording (SQLite)')
            cfgs = [json.loads(r[0]) for r in db.execute('select json from frame_config order by id')]
            if vfo is None:
                r = db.execute('select decimator_id from frames where az_deg is not null '
                               'group by decimator_id order by sum(ratio >= 3) desc, count(*) desc').fetchone()
                if not r:
                    die(f'{rec}: no frames')
                vfo = r[0]
            cols = ('ts_ms', 'decimator_id', 'freq_hz', 'az_deg', 'confidence', 'ratio', 'power_db', 'sample_a', 'sample_b',
                    'rate_hz', 'num_elements', 'trk_used', 'trk_state', 'trk_az') + (('cov',) if want_cov else ())
            self.frames = [dict(r) for r in db.execute(
                f'select {",".join(cols)} from frames where decimator_id=? and ratio is not null order by ts_ms, id', (vfo,))]
            db.close()
        except sqlite3.DatabaseError as e:
            die(f'{rec}: {e}')
        self.vfo = vfo
        if not self.frames:
            die(f'{rec}: no frames of VFO {vfo}')
        if not cfgs:
            die(f'{rec}: no frame_config')
        self.cfg = cfgs[-1]
        self.mixed = len({json.dumps(c['tracker']) for c in cfgs}) > 1   # the tracker's settings were changed meanwhile
        prev = None
        for f in self.frames:             # a retune resets the live tracker (frequencies are +-64 Hz)
            f['reset'] = int(prev is not None and abs(f['freq_hz'] - prev) > 500)
            prev = f['freq_hz']
        t = self.cfg['tracker']
        self.recorded = {'profile': t['profile'], 'gate': t['gate'], 'params': t['params']}
        self.grid, self.truth_az, self.truth, self.notes = [], [], None, []

    def signal(self):
        g = self.recorded['gate']
        return [f for f in self.frames if f['az_deg'] is not None and f['ratio'] >= g]

    def set_truth(self, gps, a):
        st = self.cfg.get('station', {})
        lat, lon = st.get('lat', 0.0), st.get('lon', 0.0)
        if a.station:
            try:
                lat, lon = (float(x) for x in a.station.split(','))
            except ValueError:
                die('--station wants LAT,LON')
        if abs(lat) < 1e-6 and abs(lon) < 1e-6:
            die(f'{self.name}: the recording has no station position; give --station LAT,LON')
        heading = a.heading
        if heading is None:
            if not st.get('heading_valid') and not a.fit:
                die(f'{self.name}: the recording has no array heading; give --heading DEG (or --fit to estimate it)')
            heading = st.get('heading', 0.0) if st.get('heading_valid') else 0.0
        self.truth = Truth(load_gps(gps, a), lat, lon, heading)
        self.truth.offset = a.time_offset * 1000.0
        sig = self.signal()
        if not sig:
            die(f'{self.name}: no frame reaches the gate (ratio {self.recorded["gate"]:g}): no signal in VFO {self.vfo}?')
        if not any(self.truth.az(f['ts_ms']) is not None for f in sig):
            die(f'{self.name}: the GPS log does not cover the recording (UTC): signal {utc(sig[0]["ts_ms"])} - '
                f'{utc(sig[-1]["ts_ms"])}, GPS {utc(self.truth.t[0])} - {utc(self.truth.t[-1])}. A wrong clock: give it as '
                'FILE@SECONDS (--align finds them from a .pos of the same flight); a log in local time: --gps-utc-offset HOURS')
        self.fit(a.fit)

    def fit(self, apply):
        """The clock and heading error the raw bearings show (reported; used with --fit)."""
        tr, sig = self.truth, self.signal()
        sig = sig[::max(1, len(sig) // 1500)]
        # a frame's bearing is that of the middle of its samples
        z = [(f['ts_ms'] - (500.0 * (f['sample_b'] - f['sample_a']) / f['rate_hz'] if f['rate_hz'] else 0.0), f['az_deg'])
             for f in sig]
        base = tr.offset

        def cost(off):
            tr.offset = off
            r = [wrap180(az - b) for az, b in ((az, tr.az(t)) for t, az in z) if b is not None]
            if len(r) < max(10, 0.5 * len(z)):
                return 1e9, 0.0
            hist = [0] * 180              # the commonest residual, then the median around it
            for x in r:
                hist[int((x + 180.0) // 2) % 180] += 1
            k = max(range(180), key=lambda i: hist[i - 1] + hist[i] + hist[(i + 1) % 180])
            near = sorted(x for x in (wrap180(v - (k * 2 - 179)) for v in r) if abs(x) < 20)
            b = wrap180((k * 2 - 179) + near[len(near) // 2])
            return sum(min(20.0, abs(wrap180(v - b))) for v in r) / len(r), b

        best = min((base + s for s in range(-10000, 10001, 200)), key=lambda o: cost(o)[0])
        best = min((best + s for s in range(-200, 201, 10)), key=lambda o: cost(o)[0])
        c0, b0 = cost(base)
        c1, b1 = cost(best)
        tr.offset = base
        if c0 >= 1e8 and c1 >= 1e8:
            if apply:
                die(f'{self.name}: --fit is not possible: the GPS log covers less than half of the signal')
            self.notes.append('clock / heading errors not estimated: the GPS log covers less than half of the signal')
            return
        seen = [x for x in (tr.az(t) for t, _ in z) if x is not None] or [0.0]
        swing = max((abs(wrap180(x - seen[0])) for x in seen), default=0)
        if c0 < 1e8 and (swing < 15 or abs(best - base) >= 10000):   # nothing moved (or no clear best)
            best, b1, c1 = base, b0, c0
            self.notes.append('clock error not estimated (' +
                              ('the bearing hardly changes' if swing < 15 else 'none found within 10 s') + ')')
        if apply:
            tr.offset = best
            tr.heading = (tr.heading + b1) % 360.0
            self.notes.append(f'fitted: GPS clock {best / 1000:+.2f} s from the receiver\'s, array heading {tr.heading:.1f} deg '
                              f'({b1:+.1f}); raw bearings now off by {c1:.1f} deg on average')
        elif c0 - c1 > 0.1 * c0 + 0.1 or abs(b1) > 1.0:
            self.notes.append(f'the raw bearings fit the GPS better with --time-offset {best / 1000:.2f} --heading '
                              f'{(tr.heading + b1) % 360.0:.1f}: check the clocks and the array heading, or use --fit')

    def hover_noise(self):
        """The raw bearings' scatter while the drone stands still: the filter's measurement noise."""
        runs, cur = [], []
        for f in self.signal():
            p, q = self.truth.en(f['ts_ms'] - 1000), self.truth.en(f['ts_ms'] + 1000)
            still = p is not None and q is not None and math.hypot(p[0] - q[0], p[1] - q[1]) < 1.0
            if still and (not cur or f['ts_ms'] - cur[-1]['ts_ms'] < 3000):
                cur.append(f)
            else:
                runs.append(cur)
                cur = [f] if still else []
        runs.append(cur)
        dev, k = [], []
        for r in runs:
            if len(r) < 20 or r[-1]['ts_ms'] - r[0]['ts_ms'] < 5000:
                continue
            d = [wrap180(f['az_deg'] - r[0]['az_deg']) for f in r]
            m = sorted(d)[len(d) // 2]
            d = [wrap180(x - m) for x in d]
            m = sorted(d)[len(d) // 2]    # again: the first frame may have been an outlier
            for f, x in zip(r, d):
                dev.append(abs(x - m))
                k.append(abs(x - m) * math.sqrt(max(0.05, f['ratio'] - 1.0)))
        if dev:                           # 1.4826 x the median deviation = 1 sigma, outliers apart
            self.notes.append(f'standing still ({len(dev)} frames): the raw bearing scatters {1.4826 * sorted(dev)[len(dev) // 2]:.2f} '
                              f'deg (1 sigma), which is meas_k={1.4826 * sorted(k)[len(k) // 2]:.2f}')

    def make_grid(self, a):
        sig = [f['ts_ms'] for f in self.signal()]
        t0 = sig[0]
        lo = t0 + (a.start * 1000 if a.start is not None else 0)
        hi = t0 + a.end * 1000 if a.end is not None else sig[-1] + SILENCE_MS
        rng = []
        i, last, warm = 0, None, 0
        for t in range(t0, sig[-1] + SILENCE_MS, GRID_MS):
            while i < len(sig) and sig[i] <= t:
                if last is None or sig[i] - last > 10000:      # (another) start
                    warm = sig[i] + WARMUP_MS
                last = sig[i]
                i += 1
            if t < warm or t - last > SILENCE_MS or not (lo <= t <= hi):
                continue
            b = self.truth.az(t)
            if b is None:
                continue
            self.grid.append(t)
            self.truth_az.append(b)
            rng.append(math.hypot(*self.truth.en(t)))
        if not self.grid:
            die(f'{self.name}: nothing to score (no signal while the GPS log runs, or --from / --to leave nothing)')
        self.info = (f'{self.name}: VFO {self.vfo}, {len(self.frames)} frames ({len(sig)} with signal), '
                     f'{len(self.grid) * GRID_MS / 1000:.0f} s scored, range {min(rng):.0f} - {max(rng):.0f} m')


# ---- the filters -------------------------------------------------------------

def core():
    """filter_bench_core, built from bearing_tracker.hpp when that is newer."""
    inc = os.path.join(HERE, '..', '..', 'include')
    src = os.path.join(HERE, 'filter_bench_core.cpp')
    exe = os.path.join(HERE, 'results', 'filter_bench_core')
    deps = [src, os.path.join(inc, 'signal_processing', 'bearing_tracker.hpp')]
    if not os.path.exists(exe) or any(os.path.getmtime(d) > os.path.getmtime(exe) for d in deps):
        os.makedirs(os.path.dirname(exe), exist_ok=True)
        try:
            r = subprocess.run(['g++', '-std=c++20', '-O2', '-I', inc, src, '-o', exe], capture_output=True, text=True)
        except FileNotFoundError:
            die('g++ is needed (./install.sh installs it)')
        if r.returncode:
            die('building filter_bench_core.cpp failed:\n' + r.stderr)
    return exe


def run_core(fl, times, settings):
    """-> per setting a list of (az or None, state) at times."""
    q = [f'F {len(fl.frames)}']
    q += [f'{f["ts_ms"]} {-1 if f["az_deg"] is None else f["az_deg"]:.5f} {f["ratio"]:.6g} {f["reset"]}' for f in fl.frames]
    q.append(f'T {len(times)}')
    q += [str(t) for t in times]
    q += [f'C {s["profile"]} {s["gate"]:g} {s["params"] or "default"}' for s in settings]
    r = subprocess.run([core()], input='\n'.join(q) + '\n', capture_output=True, text=True)
    if r.returncode:
        die('a filter setting was refused: ' + r.stderr.strip())
    out = r.stdout.split('\n')
    res, n = [], len(times)
    for k in range(len(settings)):
        rows = [l.split() for l in out[k * n:(k + 1) * n]]
        res.append([(None if w[0] == 'nan' else float(w[0]), w[3]) for w in rows])
    return res


def run_hold(fl):
    """No filter: the last MUSIC peak that passed the gate."""
    out, i, last, sig = [], 0, None, fl.signal()
    for t in fl.grid:
        while i < len(sig) and sig[i]['ts_ms'] <= t:
            last = sig[i]['az_deg']
            i += 1
        out.append((last, ''))
    return out


def load_filter(path):
    if not os.path.isfile(path) or not path.endswith('.py'):
        die(f'no such filter (a .py file): {path}')
    spec = importlib.util.spec_from_file_location('user_filter_' + re.sub(r'\W', '_', os.path.basename(path)), path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    if not hasattr(m, 'Filter'):
        die(f'{path} has no class Filter (see example_filter.py)')
    return m.Filter


def run_user(fl, cls):
    flt, out, i = cls(), [], 0
    for t in fl.grid:
        while i < len(fl.frames) and fl.frames[i]['ts_ms'] <= t:
            f = fl.frames[i]
            if f['reset'] and hasattr(flt, 'reset'):
                flt.reset()
            flt.update(f)
            i += 1
        az = flt.predict(t)
        out.append((None if az is None or not math.isfinite(az) else az % 360.0, ''))
    return out


def errors(fl, est):
    return [NO_ESTIMATE if az is None else abs(wrap180(az - b)) for (az, _), b in zip(est, fl.truth_az)]


def stats(e, est):
    s = sorted(e)
    lost = sum(1 for az, st in est if az is None or st in LOST_STATES)
    return (math.sqrt(sum(x * x for x in e) / len(e)), s[len(s) // 2], s[min(len(s) - 1, int(0.95 * len(s)))], s[-1],
            100.0 * lost / len(e))


# ---- settings and the search -------------------------------------------------

SEARCH = [                                # tried one parameter at a time, the rest as they are
    ('q', [3, 10, 20, 40, 70, 100, 150, 250, 400, 700, 1200, 2500, 5000]),
    ('meas_k', [1, 1.5, 2, 3, 4, 6, 9, 13, 20, 30]),
    ('meas_min', [0.2, 0.5, 1, 1.5, 2, 3, 4, 6, 8]),
    ('gate', [1.5, 2, 2.5, 3, 4, 6, 10]),
    ('gate_sigma', [2, 2.5, 3, 4, 5, 6, 8]),
    ('gate_floor', [2, 4, 6, 8, 12, 16, 25]),
    ('reacquire', [2, 3, 4, 6, 8, 12]),
    ('init_rate', [5, 10, 20, 30, 50, 90]),
    ('meas_max', [8, 15, 25, 40]),
    ('max_rate', [30, 60, 90, 180, 360]),
    ('shrink', [0, 1]),
]


def parse_set(s, base):
    out = dict(base)
    par = dict(kv.split('=', 1) for kv in base['params'].split(',') if '=' in kv)
    for kv in s.split(','):
        if '=' not in kv:
            die(f'--set wants key=value,...: "{kv}"')
        k, v = (x.strip() for x in kv.split('=', 1))
        if k == 'gate':
            try:
                out['gate'] = float(v)
            except ValueError:
                die(f'--set: not a number: {kv}')
        elif k == 'profile':
            out['profile'] = v
        else:
            par[k] = v
    out['params'] = ','.join(f'{k}={v}' for k, v in par.items())
    return out


def pooled(flights, settings):
    """-> per setting the RMS error over every flight's points together."""
    sq, n = [0.0] * len(settings), 0
    for fl in flights:
        n += len(fl.grid)
        for k, est in enumerate(run_core(fl, fl.grid, settings)):
            sq[k] += sum(x * x for x in errors(fl, est))
    return [math.sqrt(s / n) for s in sq]


def tune(flights, starts):
    score, best = min(zip(pooled(flights, starts), starts), key=lambda x: x[0])
    for _ in range(4):
        before = score
        for key, vals in SEARCH:
            cand = [parse_set(f'{key}={v}', best) for v in vals]
            sc = pooled(flights, cand)
            k = min(range(len(cand)), key=lambda i: sc[i])
            if sc[k] < score - 1e-6:
                best, score = cand[k], sc[k]
        if score > 0.995 * before:
            break
    return best


def verify(a):
    fl = Flight(a.verify, a.vfo)
    if fl.mixed:
        die('the tracker settings were changed during this recording: it can not be replayed with one set of them')
    ts = sorted({f['ts_ms'] for f in fl.frames})
    est = dict(zip(ts, run_core(fl, ts, [fl.recorded])[0]))
    used, n, bad, worst = 0, 0, 0, 0.0
    for f in fl.frames:
        used += 1 if f['trk_used'] else 0
        if used < 10 or f['trk_az'] is None or f['trk_state'] == 'lost':
            continue                      # the recording may have joined a running track
        az = est[f['ts_ms']][0]
        e = 180.0 if az is None else abs(wrap180(az - f['trk_az']))
        n += 1
        bad += e > 0.1
        worst = max(worst, e)
    if not n:
        die('no tracked frames in this recording (tracker off?)')
    print(f'{n} tracked frames compared, {bad} differ by more than 0.1 deg (largest {worst:.3f} deg)')
    return 1 if bad else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--flight', nargs=2, action='append', metavar=('REC', 'GPS'), default=[], help='a recording and its GPS log')
    ap.add_argument('--check', nargs=2, action='append', metavar=('REC', 'GPS'), default=[], help='scored, but not used by --tune')
    ap.add_argument('--verify', metavar='REC', help='compare the replay with the live tracker in the recording')
    ap.add_argument('--align', nargs=2, metavar=('LOG', 'REF'), help="find LOG's clock error from REF, a good log of the same flight")
    ap.add_argument('--set', action='append', default=[], metavar='k=v,...',
                    help='a setting to compare: DOA_TRACK_PARAMS keys, gate, profile (the rest as recorded)')
    ap.add_argument('--filter', action='append', default=[], metavar='FILE.py', help='a filter of your own (example_filter.py)')
    ap.add_argument('--tune', action='store_true', help='search for the settings with the smallest RMS error')
    ap.add_argument('--fit', action='store_true', help='estimate and correct the GPS clock and the array heading, per flight')
    ap.add_argument('--vfo', type=int, help='VFO id (default: the one with the most signal)')
    ap.add_argument('--station', help='LAT,LON of the array (default: from the recording); --station=... for a negative latitude')
    ap.add_argument('--heading', type=float, help='compass heading of the array (default: from the recording)')
    ap.add_argument('--time-offset', type=float, default=0.0, help="s added to receiver time to get the GPS log's")
    ap.add_argument('--gps-utc-offset', type=float, default=0.0, help="hours ahead of UTC of a GPS log's dates without a zone")
    for c in ('time', 'lat', 'lon'):
        ap.add_argument(f'--{c}-col', help=f'the CSV\'s {c} column')
    ap.add_argument('--from', dest='start', type=float, help='score from here (s after the first signal)')
    ap.add_argument('--to', dest='end', type=float, help='... to here')
    ap.add_argument('--csv', help='write the true and every estimated bearing (MUSIC azimuth, deg) to this file')
    a = ap.parse_args()

    if a.align:
        return align(a, *a.align)
    if a.verify:
        return verify(a)
    if not a.flight:
        ap.error('--flight REC GPS is needed (or --verify / --align)')
    flights = []
    for rec, gps in a.flight + a.check:
        fl = Flight(rec, a.vfo, want_cov=bool(a.filter))
        fl.set_truth(gps, a)
        fl.make_grid(a)
        fl.hover_noise()
        flights.append(fl)
    tuned_on = flights[:len(a.flight)]

    rec0 = dict(tuned_on[0].recorded)
    defaults = {'gate': 3.0, 'params': ''}
    named = [('as recorded', rec0)] if rec0['profile'] != 'off' else []
    named += [(f'{p}, defaults', {'profile': p, **defaults}) for p in ('slow', 'normal', 'fast')]
    base = rec0 if rec0['profile'] != 'off' else {'profile': 'normal', **defaults}
    named += [(s, parse_set(s, base)) for s in a.set]
    best = None
    if a.tune:
        best = tune(tuned_on, [s for _, s in named])
        named.append(('TUNED', best))
    users = [(os.path.basename(f), load_filter(f)) for f in a.filter]

    table = [['flight', 'ts_ms', 'truth']]
    for k, fl in enumerate(flights):
        print(fl.info + ('' if k < len(a.flight) else '   [check: not tuned on]'))
        for n in fl.notes:
            print('  note: ' + n)
        rows = [('last bearing (no filter)', run_hold(fl))]
        rows += [(nm, est) for (nm, _), est in zip(named, run_core(fl, fl.grid, [s for _, s in named]))]
        rows += [(nm, run_user(fl, cls)) for nm, cls in users]
        res = [(nm, stats(errors(fl, est), est)) for nm, est in rows]
        w = min(44, max(len(nm) for nm, _ in res))
        print(f'  {"filter":<{w}}  {"RMS":>6} {"median":>7} {"95 %":>6} {"max":>6}  {"lost":>5}   (deg; time lost)')
        lead = min(r[1][0] for r in res)
        for nm, (r, m, p, x, lost) in res:
            print(f'  {nm[:w]:<{w}}  {r:6.2f} {m:7.2f} {p:6.1f} {x:6.1f}  {lost:4.0f}%{"   <- best" if r == lead else ""}')
        print()
        if k == 0:
            table[0] += [nm for nm, _ in rows]
        for i, t in enumerate(fl.grid):
            table.append([fl.name, t, f'{fl.truth_az[i]:.3f}'] +
                         ['' if est[i][0] is None else f'{est[i][0]:.3f}' for _, est in rows])
    if a.csv:
        with open(a.csv, 'w', newline='') as fh:
            csv.writer(fh).writerows(table)
    if best:
        print('Tuned settings (Tracking, Track gate, and the Tuning panel\'s line):')
        print(f'  DOA_TRACK:{best["profile"]}\n  DOA_TRACK_GATE:{best["gate"]:g}\n  DOA_TRACK_PARAMS:{best["params"] or "default"}')
        if not a.check:
            print('Tuned and scored on the same flights: give one it has not seen with --check before trusting it.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
