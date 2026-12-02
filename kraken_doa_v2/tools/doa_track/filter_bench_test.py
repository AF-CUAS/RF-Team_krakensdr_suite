#!/usr/bin/env python3
"""Checks filter_bench.py: makes recordings (simulated MUSIC frames, no radio)
of a drone on a known track, with a known clock and heading error.

  filter_bench_test.py [GPS log of a real flight]      (default: a simulated flight)
"""
import json, math, os, random, sqlite3, subprocess, sys, tempfile
from datetime import datetime, timezone
import importlib.util

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('fb', os.path.join(HERE, 'filter_bench.py'))
fb = importlib.util.module_from_spec(spec); spec.loader.exec_module(fb)

LAT0, LON0 = 40.0, -100.0
HEADING, CLOCK_S = 30.0, 1.3       # the array's true heading; the receiver's clock is this much behind
fails = 0


def check(name, ok, info=''):
    global fails
    print(('PASS ' if ok else 'FAIL ') + name + (f'   ({info})' if info and not ok else ''))
    fails += not ok


def sim_track(t0):
    """Passes back and forth, 100 m from the station, 20 m/s, 5 Hz."""
    k = 111320.0
    pts = []
    for i in range(5 * 180):
        s = (i / 5 * 20.0) % 1200.0
        x = -300.0 + (s if s < 600 else 1200 - s)
        pts.append((t0 + i * 200.0, LAT0 + 100.0 / k, LON0 + x / (k * math.cos(math.radians(LAT0)))))
    return pts


def hover_track(t0):
    k = 111320.0
    return [(t0 + i * 200.0, LAT0 + 100.0 / k, LON0 + (min(i, 100) - 50) * 4.0 / (k * math.cos(math.radians(LAT0))))
            for i in range(400)]       # 20 s at 20 m/s, then 60 s still


def write_pos(path, pts, utc=False):
    with open(path, 'w') as f:
        f.write(f'% program   : test\n%  {"UTC" if utc else "GPST"}    latitude(deg) longitude(deg)  height(m)   Q  ns\n')
        for t, la, lo in pts:
            d = datetime.fromtimestamp((t + (0 if utc else 18000)) / 1000, timezone.utc)
            f.write(f'{d:%Y/%m/%d %H:%M:%S}.{d.microsecond // 1000:03d} {la:.9f} {lo:.9f} 2140.0 1 8\n')


def make_rec(path, pts, lat, lon, seed=1, bursts=None, profile='normal'):
    """Frames every 60 ms, 3 deg noise, 5 % random peaks; the live tracker's columns by the real tracker."""
    rng = random.Random(seed)
    tr = fb.Truth(pts, lat, lon, HEADING)
    rows, t, end = [], tr.t[0] + 1000, tr.t[-1] - 1000
    while t < end:
        az = tr.az(t)
        on = az is not None and (not bursts or (t - tr.t[0]) % sum(bursts) < bursts[0])
        z = (rng.uniform(0, 360) if not on or rng.random() < 0.05 else az + rng.gauss(0, 3)) % 360.0
        rows.append([int(t - CLOCK_S * 1000), 0, 915100000, round(z, 4), 5.0, 10.0 if on else 1.1, -40.0,
                     len(rows) * 1000, len(rows) * 1000 + 800, 25000.0, 5, None])
        t += 60
    cfg = {'tracker': {'profile': profile, 'gate': 3.0, 'params': fb_defaults()},
           'station': {'lat': lat, 'lon': lon, 'heading': HEADING - 10, 'heading_valid': True}}
    db = sqlite3.connect(path)
    db.execute('create table frames(id integer primary key, ts_ms, decimator_id, freq_hz, az_deg, confidence, ratio, power_db, '
               'sample_a, sample_b, rate_hz, num_elements, cov, trk_used, trk_state, trk_az, trk_rate, trk_sigma)')
    db.execute('create table frame_config(id integer primary key, ts_ms, json)')
    db.execute('insert into frame_config(ts_ms,json) values(0,?)', (json.dumps(cfg),))
    db.executemany('insert into frames(ts_ms,decimator_id,freq_hz,az_deg,confidence,ratio,power_db,sample_a,sample_b,rate_hz,'
                   'num_elements,cov) values(?,?,?,?,?,?,?,?,?,?,?,?)', rows)
    db.commit()
    fl = fb.Flight(path)
    ts = [f['ts_ms'] for f in fl.frames]
    for x, (az, st) in zip(ts, fb.run_core(fl, ts, [fl.recorded])[0]):
        db.execute('update frames set trk_used=1, trk_state=?, trk_az=? where ts_ms=?', (st, az, x))
    db.commit(); db.close()


def fb_defaults():
    return 'q=0.0,gate_sigma=4.0,gate_floor=8.0,reacquire=4,confirm=3,init_rate=30.0,max_rate=180.0,coast_ms=300,' \
           'lost_ms=5000,meas_k=6.00,meas_min=0.50,meas_max=15.00,shrink=1'


def run(*args):
    r = subprocess.run([sys.executable, os.path.join(HERE, 'filter_bench.py'), *args], capture_output=True, text=True)
    return r.returncode, r.stdout + r.stderr


def table(out):
    """name -> (rms, median, ...) of the first flight"""
    res, on = {}, False
    for l in out.splitlines():
        if 'RMS' in l and 'median' in l:
            if res:
                break
            on = True
            continue
        if on and l.startswith('  ') and '%' in l:
            w = l.replace('<- best', '').split()
            res[' '.join(w[:-5])] = [float(x.rstrip('%')) for x in w[-5:]]
    return res


def main():
    with tempfile.TemporaryDirectory() as d:
        p = lambda n: os.path.join(d, n)
        if len(sys.argv) > 1:
            ns = type('A', (), dict(gps_utc_offset=0.0, time_col=None, lat_col=None, lon_col=None))
            pts = fb.load_gps(sys.argv[1], ns)
            lat, lon = pts[0][1] - 0.0008, pts[0][2] - 0.0008
        else:
            pts, lat, lon = sim_track(1.8e12), LAT0, LON0
        write_pos(p('gpst.pos'), pts); write_pos(p('utc.pos'), pts, utc=True)
        make_rec(p('a.sqlite'), pts, lat, lon)
        make_rec(p('b.sqlite'), pts, lat, lon, seed=2, bursts=(200, 1000))

        hp = hover_track(1.8e12)
        write_pos(p('h.pos'), hp)
        make_rec(p('h.sqlite'), hp, LAT0, LON0)
        rc, out = run('--flight', p('h.sqlite'), p('h.pos'))
        try:
            sg, mk = float(out.split('scatters ')[1].split()[0]), float(out.split('meas_k=')[1].split()[0])
        except (IndexError, ValueError):
            sg = mk = 0
        check('hover: the noise (3 deg) and meas_k (9) are measured', abs(sg - 3) < 0.4 and abs(mk - 9) < 1.2, out)

        rc, out = run('--verify', p('a.sqlite'))
        check('--verify: the replay equals the tracker', rc == 0, out)

        ns = type('A', (), dict(gps_utc_offset=0.0, time_col=None, lat_col=None, lon_col=None))
        g, u = fb.load_gps(p('gpst.pos'), ns), fb.load_gps(p('utc.pos'), ns)
        check('.pos: GPS time and UTC give the same times', abs(g[0][0] - pts[0][0]) < 2 and abs(u[0][0] - pts[0][0]) < 2)

        rc, out = run('--flight', p('a.sqlite'), p('gpst.pos'))
        check('a wrong clock / heading is reported', rc == 0 and '--fit' in out and 'fit the GPS better' in out, out)
        rc, out = run('--flight', p('a.sqlite'), p('gpst.pos'), '--fit')
        t = table(out)
        note = next((l for l in out.splitlines() if 'fitted' in l), '')
        try:
            clock = float(note.split('GPS clock ')[1].split()[0]); head = float(note.split('heading ')[1].split()[0])
        except (IndexError, ValueError):
            clock = head = 999
        check('--fit finds the clock error', abs(clock - CLOCK_S) < 0.15, note + out[:0])
        check('--fit finds the heading', abs(head - HEADING) < 0.7, note)
        check('the tracker beats the raw bearing', t and t['normal, defaults'][0] < 0.5 * t['last bearing (no filter)'][0], out)

        rc, out = run('--flight', p('b.sqlite'), p('gpst.pos'), '--fit', '--tune', '--check', p('a.sqlite'), p('gpst.pos'),
                      '--filter', os.path.join(HERE, 'example_filter.py'), '--set', 'q=50,gate=2', '--csv', p('o.csv'))
        t = table(out)
        check('--tune is at least as good as every fixed setting',
              rc == 0 and t['TUNED'][0] <= min(v[0] for k, v in t.items() if 'defaults' in k or 'recorded' in k) + 0.01, out)
        check('a user filter is scored', 'example_filter.py' in t, out)
        check('--check flight listed, settings printed', 'check: not tuned on' in out and 'DOA_TRACK_PARAMS:' in out, out)
        rows = open(p('o.csv')).read().splitlines() if os.path.exists(p('o.csv')) else []
        check('--csv written', len(rows) > 500 and rows[0].startswith('flight,ts_ms,truth,'))

        # a FlightLog: own clock, ERR rows, each position logged twice
        with open(p('log.csv'), 'w') as f:
            f.write('unix_time,elapsed_s,lat,lon,alt,rel_alt\n' + ''.join(
                f'{pts[0][0] / 1000 - 45000 + i / 10:.3f},{i / 10},ERR: none,ERR: none,ERR: none,ERR: none\n' for i in range(5)))
            for t_, la, lo in pts:
                for k in (0, 100):
                    f.write(f'{(t_ + k) / 1000 - 45000.25:.3f},0,{la:.7f},{lo:.7f},2159,1\n')
        rc, out = run('--align', p('log.csv'), p('gpst.pos'))
        try:
            off = float(out.split(' s (')[0])
        except ValueError:
            off = 0
        check('--align finds a FlightLog\'s clock error', rc == 0 and abs(off - 45000.25) < 0.2, out)
        rc, out = run('--flight', p('a.sqlite'), p('log.csv'))
        check('a log that does not cover the recording: a clear error', rc != 0 and 'does not cover' in out, out)
        rc, out = run('--flight', p('a.sqlite'), p('log.csv') + '@45000.25', '--fit')
        check('FILE@SECONDS is used', rc == 0 and table(out).get('normal, defaults', [99])[0] < 5, out)

        for args, want in ((('--flight', p('nope.sqlite'), p('gpst.pos')), 'no such recording'),
                           (('--flight', p('a.sqlite'), p('nope.pos')), 'no such GPS log'),
                           (('--flight', p('gpst.pos'), p('gpst.pos')), 'not a database'),
                           (('--flight', p('a.sqlite'), p('gpst.pos'), '--set', 'bogus=1'), 'unknown tracker parameter')):
            rc, out = run(*args)
            check(f'error: {want}', rc != 0 and want in out and 'Traceback' not in out, out)
    print('SOME FAILED' if fails else 'ALL PASSED')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
