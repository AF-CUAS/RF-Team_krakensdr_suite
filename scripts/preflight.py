#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Pre-flight check of a running KrakenSDR station (./run.sh check). Looks at
the receiver and the computer, changes nothing, takes about 5 seconds.

  ./run.sh check [--elements 5] [--freq 915.1] [--settings FILE] [--host HOST]

Exit status: 0 = no failures (warnings are possible), 1 = something failed.
"""
import argparse, glob, json, math, os, re, shutil, socket, ssl, struct, subprocess, sys, time
from collections import Counter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MAGIC, CONVERGED = 0x4D434851, 4
STATES = {0: 'waiting for lag', 1: 'measuring phase', 2: 'applying', 3: 'verifying', 4: 'converged',
          5: 'settling after a retune', 6: 'measuring per bin'}
TTY = sys.stdout.isatty() and not os.environ.get('NO_COLOR')
LOOK = {'ok': ('32', ' OK '), 'warn': ('33', 'WARN'), 'fail': ('31', 'FAIL'), 'info': ('36', ' -- ')}
count = Counter()


def report(level, what, text):
    count[level] += 1
    col, mark = LOOK[level]
    print(f'  \033[{col}m{mark}\033[0m  {what:<16} {text}' if TTY else f'  {mark}  {what:<16} {text}', flush=True)


def read(path):
    try:
        with open(path) as f:
            return f.read()
    except (OSError, UnicodeDecodeError):
        return None


def head(t):
    print(f'\033[1m{t}\033[0m' if TTY else t)


# ---- heimdall ----------------------------------------------------------------

def get_status(host):
    with socket.create_connection((host, 8092), timeout=3) as s:
        s.sendall(b'{"command":"get_status"}\n')
        s.settimeout(3)
        buf, end = b'', time.time() + 4
        while time.time() < end:
            d = s.recv(65536)
            if not d:
                break
            buf += d
            *lines, buf = buf.split(b'\n')
            for l in lines:               # the 2 Hz broadcasts have no "status"
                try:
                    j = json.loads(l)
                except ValueError:
                    continue
                if j.get('status') == 'success' and 'settings' in j:
                    return j
    return None


def watch_stream(host, seconds):
    """-> (last header, samples per channel seen, s, one packet's per-channel bytes)"""
    with socket.create_connection((host, 8091), timeout=3) as s:
        s.settimeout(3)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
        f = s.makefile('rb', 1 << 20)

        def exactly(n):
            d = f.read(n)
            if len(d) < n:
                raise OSError('the stream ended')
            return d
        hdr, total, data, t0 = None, 0, [], None
        while t0 is None or time.time() - t0 < seconds:
            hdr = struct.unpack('>8I', exactly(32))
            if hdr[0] != MAGIC or not 1 <= hdr[1] <= 16 or not 1 <= hdr[2] <= 65536:
                raise OSError('not a heimdall stream')
            exactly(8 * hdr[1])
            body = exactly(hdr[1] * hdr[2] * 2)
            if t0 is None:
                t0 = time.time()          # what was queued before it doesn't count
            else:
                total += hdr[2]
            data = [body[c * hdr[2] * 2:(c + 1) * hdr[2] * 2] for c in range(hdr[1])]
        return hdr, total, time.time() - t0, data


def level(b):
    """uint8 IQ -> (dBFS, share of samples at the rails)"""
    h = Counter(b)
    n = len(b)
    mean = sum(k * v for k, v in h.items()) / n
    var = sum((k - mean) ** 2 * v for k, v in h.items()) / n
    return 10 * math.log10(max(2 * var, 1e-9) / 127.5 ** 2), (h[0] + h[255]) / n


def check_heimdall(a):
    head('Receiver (heimdall)')
    try:
        st = get_status(a.host)
    except OSError as e:
        report('fail', 'heimdall', f'not reachable on port 8092 ({e}): start it with ./run.sh')
        return None
    if not st:
        report('fail', 'heimdall', 'no answer to get_status on port 8092')
        return None
    v = st.get('version')
    report('ok', 'heimdall', 'running' + (f' (r{v["count"]} {v.get("hash", "")})' if isinstance(v, dict) and v.get('count') else ''))
    want = a.elements or (4 if st.get('kerberos_mode') else 5)
    n = st.get('num_channels', 0)
    if st.get('generic_rtlsdr'):
        report('fail', 'mode', 'no KrakenSDR found: generic RTL-SDRs, no direction finding')
    elif st.get('operating_mode') != 'coherent':
        report('fail', 'mode', f'{st.get("operating_mode")}: direction finding needs the coherent mode (Mode in the top bar)')
    else:
        report('ok', 'mode', 'coherent')
    report('ok' if n == want else 'fail', 'tuners', f'{n} of {want}')
    if st.get('reconfiguring'):
        report('warn', 'tuners', 'the element count is being changed: run the check again')

    f = st['settings']['center_freq'] / 1e6
    g = st['settings']['gain']
    gain = 'automatic' if g < 0 else f'{g:g} dB'
    if a.freq and abs(f - a.freq) > 1.0:
        report('fail', 'frequency', f'centre {f:.3f} MHz: {a.freq:g} MHz is not inside the +-1.0 MHz usable band')
    else:
        report('ok', 'frequency', f'centre {f:.3f} MHz, gain {gain}')
    if g < 0:
        report('warn', 'gain', 'automatic gain changes the level during a flight: set a fixed one')

    for key, text in (('recovering', 'recovering from a coherence loss: wait'),
                      ('cooldown_active', 'settling after a retune or a gain change: wait')):
        if st.get(key):
            report('warn', 'calibration', text)
    if st.get('calibration_hold'):
        report('warn', 'calibration', 'held by a scan: stop the scan')
    if st.get('lag_no_peak'):
        report('fail', 'calibration', f'no correlation peak on channel(s) {", ".join(map(str, st["lag_no_peak"]))}: '
               'restart the software, re-plug the KrakenSDR')

    try:
        hdr, samples, dt, data = watch_stream(a.host, 3.0)
    except OSError as e:
        report('fail', 'IQ stream', f'port 8091: {e}')
        return st
    state = hdr[3]
    if st.get('operating_mode') == 'coherent' and not st.get('generic_rtlsdr'):
        low = state & 0xFF
        if state & 0x200:
            report('fail', 'calibration', 'stale (KerberosSDR retuned): run Full Recalibration')
        elif low == CONVERGED:
            report('ok', 'calibration', 'converged')
        else:
            report('fail', 'calibration', f'{STATES.get(low, low)}: wait for CONVERGED (about 30 s after the start)')
    rate = samples / dt
    fs = st['settings'].get('sample_rate', 2400000)
    if rate < 0.97 * fs:
        report('warn', 'IQ stream', f'{rate / 1e6:.2f} of {fs / 1e6:.1f} MS/s: USB or CPU too slow, or this check was')
    else:
        report('ok', 'IQ stream', f'{rate / 1e6:.2f} MS/s')
    if hdr[4]:
        report('info', 'signal level', 'not checked: the calibration noise source is on')
    else:
        lv = [level(d) for d in data]
        txt = ' / '.join(f'{x:.0f}' for x, _ in lv) + ' dBFS'
        clip = max(c for _, c in lv)
        spread = max(x for x, _ in lv) - min(x for x, _ in lv)
        if min(x for x, _ in lv) < -42:
            report('warn', 'signal level', txt + ': a channel is almost silent (gain too low, or no signal from its tuner)')
        elif clip > 0.01:
            report('fail', 'signal level', f'{txt}: overloaded ({clip * 100:.1f} % of the samples clipped): lower the gain, '
                   'or a transmitter is too close')
        elif clip > 0.0005:
            report('warn', 'signal level', f'{txt}: {clip * 100:.2f} % of the samples clipped: lower the gain a little')
        elif spread > 10:
            report('warn', 'signal level', f'{txt}: {spread:.0f} dB between channels: check the antennas and cables')
        else:
            report('ok', 'signal level', txt)
    try:
        st2 = get_status(a.host) or st
    except OSError:
        st2 = st
    ev, new = st2.get('coherence_events', 0), st2.get('coherence_events', 0) - st.get('coherence_events', 0)
    if new > 0:
        report('fail', 'coherence', f'lost {new} time(s) during this check: USB cable / power, or the CPU is overloaded')
    elif ev:
        report('warn', 'coherence', f'lost {ev} time(s) since the start (recovered)')
    else:
        report('ok', 'coherence', 'no losses since the start')
    return st


# ---- kraken_doa --------------------------------------------------------------

def check_kraken(a, st):
    head('Direction finding (kraken_doa)')
    try:
        ctx = ssl.create_default_context()
        ctx.check_hostname, ctx.verify_mode = False, ssl.CERT_NONE     # its own certificate
        with socket.create_connection((a.host, 8080), timeout=3) as raw, ctx.wrap_socket(raw) as s:
            s.sendall(f'GET / HTTP/1.1\r\nHost: {a.host}:8080\r\nConnection: close\r\n\r\n'.encode())
            line = s.recv(64).split(b'\r\n')[0].decode(errors='replace')
        ok = ' 200' in line
        report('ok' if ok else 'fail', 'kraken_doa', 'web page answers' if ok else f'web page: {line}')
    except OSError as e:
        report('fail', 'kraken_doa', f'not reachable on port 8080 ({e})')
    files = [a.settings] if a.settings else [os.path.join(ROOT, p) for p in
                                              ('kraken_doa_v2/doa_settings.json', 'docker-data/kraken_doa/doa_settings.json')]
    path = next((p for p in files if os.path.isfile(p)), None)
    text = read(path) if path else None
    try:
        cfg = json.loads(text) if text else None
    except ValueError:
        cfg = None
    if not isinstance(cfg, dict):
        report('info', 'settings', 'not checked: ' + (f'{path} is not readable' if path else 'no doa_settings.json found (--settings FILE)'))
        return
    on = lambda k: cfg.get(k) in (True, 1, '1', 'true')
    num = lambda k, d=0.0: float(cfg[k]) if isinstance(cfg.get(k), (int, float)) else d
    report('ok' if on('doa') else 'fail', 'DoA', 'on' if on('doa') else 'off: switch it on')
    trk = cfg.get('doa_track', 'off')
    report('ok' if trk != 'off' else 'warn', 'tracker', trk if trk != 'off' else 'off: MUSIC box, Tracking')
    alpha = num('covariance_alpha', 1.0)
    if trk != 'off' and alpha < 0.999:
        report('warn', 'averaging', f'Covariance Averaging is on ({alpha:g}): bearings of a moving drone lag, set it to 1')
    topo = cfg.get('topology', 'UCA')
    f = a.freq or (st['settings']['center_freq'] / 1e6 if st else num('frequency_mhz'))
    n = st.get('num_channels', 5) if st else 5
    if topo in ('UCA', 'ULA') and f > 0 and n > 1:
        half = 149896.229 / f             # half a wavelength, mm
        size = num('array_radius_mm') if topo == 'UCA' else num('element_spacing_mm')
        gap = 2 * size * math.sin(math.pi / n) if topo == 'UCA' else size
        word = 'radius' if topo == 'UCA' else 'spacing'
        if gap > half * 1.0005:
            report('warn', 'array', f'{topo}, {word} {size:g} mm: elements {gap:.0f} mm apart, over half a wavelength at {f:.1f} MHz '
                   f'({half:.0f} mm): false bearings' +
                   (f', largest radius {math.floor(10 * half / (2 * math.sin(math.pi / n))) / 10:g} mm' if topo == 'UCA' else ''))
        elif gap < 0.2 * half:
            report('warn', 'array', f'{topo}, {word} {size:g} mm is small for {f:.1f} MHz: is it the real one?')
        else:
            report('ok', 'array', f'{topo}, {word} {size:g} mm ({gap / (2 * half):.2f} wavelengths between elements at {f:.1f} MHz)')
    else:
        report('info', 'array', f'{topo}: size not checked')
    if cfg.get('location_source') == 'static':
        try:
            lat, lon, hdg = (float(x) for x in str(cfg.get('static_location', '0,0,0')).split(',')[:3])
        except ValueError:
            lat = lon = hdg = 0.0
        if lat == 0 and lon == 0:
            report('warn', 'station', 'no position set: the recordings can not be compared with a GPS track')
        else:                             # not printed: the output may be shared
            report('ok', 'station', f'position set, heading {hdg:g} deg (is that what ANT0 points at?)')
    else:
        report('info', 'station', f'position from {cfg.get("location_source", "gps")}: check it on the map')
    report('info', 'raw frames', 'on' if on('log_raw') else 'off: tick DoA Recording, Raw frames, to use the flight in filter_bench.py')
    vfos = str(cfg.get('decimators', '')).partition('|')[2].split(';')
    closed = [i for i, v in enumerate(vfos) if len(v.split(',')) >= 7 and v.split(',')[3] == '1']
    if closed:
        report('warn', 'squelch', f'on for VFO {", ".join(map(str, closed))}: no bearings while it is closed')
    report('info', 'recording', 'start it yourself (DoA Recording): it is never started automatically')


# ---- the computer ------------------------------------------------------------

def pids(name):
    out = []
    for d in glob.glob('/proc/[0-9]*'):
        if (read(d + '/comm') or '').strip() == name:
            out.append(d)
    return out


def cpu_times():
    w = [int(x) for x in (read('/proc/stat') or 'cpu 0 0 0 0 0').split('\n')[0].split()[1:]]
    return sum(w[:8]), w[3] + (w[4] if len(w) > 4 else 0)


def throttles():
    return sum(int(read(p) or 0) for p in glob.glob('/sys/devices/system/cpu/cpu*/thermal_throttle/core_throttle_count'))


def check_computer(a):
    head('Computer')
    t0, thr0 = cpu_times(), throttles()
    time.sleep(2)
    t1, thr1 = cpu_times(), throttles()
    load = 100.0 * (1 - (t1[1] - t0[1]) / max(1, t1[0] - t0[0]))
    report('ok' if load < 70 else 'warn' if load < 90 else 'fail', 'CPU', f'{load:.0f} % busy, {os.cpu_count()} cores')

    temps = []
    for h in glob.glob('/sys/class/hwmon/hwmon*'):
        if (read(h + '/name') or '').strip() in ('coretemp', 'k10temp', 'cpu_thermal'):
            temps += [int(x) / 1000 for x in (read(p) for p in glob.glob(h + '/temp*_input')) if x and x.strip().isdigit()]
    for z in glob.glob('/sys/class/thermal/thermal_zone*'):
        if (read(z + '/type') or '').strip() in ('x86_pkg_temp', 'cpu-thermal', 'cpu_thermal'):
            x = read(z + '/temp')
            temps += [int(x) / 1000] if x and x.strip().isdigit() else []
    if temps:
        t = max(temps)
        report('ok' if t < 80 else 'warn' if t < 95 else 'fail', 'temperature', f'{t:.0f} C' + ('' if t < 80 else ': cool the computer'))
    else:
        report('info', 'temperature', 'no sensor found')
    if thr1 > thr0:
        report('fail', 'throttling', 'the CPU is being slowed down by heat right now')
    elif thr1:
        report('warn', 'throttling', f'the CPU was slowed down by heat {thr1} time(s) since boot')
    if shutil.which('vcgencmd'):
        try:
            o = subprocess.run(['vcgencmd', 'get_throttled'], capture_output=True, text=True, timeout=5).stdout
            v = int(o.strip().split('=')[1], 16)
            if v:
                report('fail' if v & 0xF else 'warn', 'power / heat', f'the Pi reports {hex(v)}: '
                       + ('under-voltage' if v & 0x10001 else 'throttling') + (' now' if v & 0xF else ' since boot'))
        except (OSError, ValueError, IndexError, subprocess.SubprocessError):
            pass

    mem = dict(re.findall(r'^(\w+):\s+(\d+)', read('/proc/meminfo') or '', re.M))
    free = int(mem.get('MemAvailable', 0)) / 1e6
    report('ok' if free > 1 else 'warn' if free > 0.3 else 'fail', 'memory', f'{free:.1f} GB available')
    rec = os.path.join(ROOT, 'kraken_doa_v2')
    d = shutil.disk_usage(rec if os.path.isdir(rec) else ROOT)
    gb = d.free / 1e9
    report('ok' if gb > 5 else 'warn' if gb > 1 else 'fail', 'disk', f'{gb:.0f} GB free' +
           ('' if os.access(rec, os.W_OK) else ' (this user can not write the recordings folder)'))

    if shutil.which('timedatectl'):
        try:
            o = subprocess.run(['timedatectl', 'show', '-p', 'NTPSynchronized', '--value'], capture_output=True, text=True, timeout=5).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            o = ''
        if o == 'yes':
            report('ok', 'clock', time.strftime('synchronised, %Y-%m-%d %H:%M:%S UTC', time.gmtime()))
        else:
            report('warn', 'clock', 'not synchronised: bearings will not line up with the GPS track (connect to the internet / NTP once)')
    else:
        report('info', 'clock', 'not checked (no timedatectl): compare it with GPS time yourself')

    if a.host not in ('localhost', '127.0.0.1'):
        return
    serials = [(read(p[:-len('idVendor')] + 'serial') or '?').strip() for p in glob.glob('/sys/bus/usb/devices/*/idVendor')
               if (read(p) or '').strip() == '0bda' and (read(p[:-len('idVendor')] + 'idProduct') or '').strip() in ('2838', '2832')]
    want = a.elements or 5
    if serials:
        report('ok' if len(serials) >= want else 'warn', 'USB', f'{len(serials)} RTL-SDR tuners: {", ".join(sorted(serials))}')
    else:
        report('fail', 'USB', 'no RTL-SDR tuners: KrakenSDR plugged in and powered?')
    if os.path.isdir('/sys/module/dvb_usb_rtl28xxu'):
        report('warn', 'USB', 'the TV driver dvb_usb_rtl28xxu is loaded and can take a tuner: run ./install.sh, reboot')
    hd = pids('heimdall')
    if hd:
        rt = 0
        for t in glob.glob(hd[0] + '/task/*/stat'):
            s = read(t)
            if s and int(s.rsplit(')', 1)[1].split()[38]) in (1, 2):       # policy FIFO / RR
                rt += 1
        report('ok' if rt else 'warn', 'realtime', f'{rt} heimdall threads' if rt else
               'heimdall runs without realtime priority: run ./install.sh, log out and in, restart')
        m = re.search(r'^VmLck:\s+(\d+)', read(hd[0] + '/status') or '', re.M)
        lck = int(m.group(1)) if m else 0
        report('ok' if lck else 'warn', 'memory lock', 'on' if lck else 'off (memlock limit): run ./install.sh, log out and in, restart')


def main():
    ap = argparse.ArgumentParser(prog='run.sh check', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--elements', type=int, help='tuners to expect (default 5, KerberosSDR 4)')
    ap.add_argument('--freq', type=float, default=None, help='the target in MHz (checks the tuning and the array size)')
    ap.add_argument('--settings', help="kraken_doa's doa_settings.json, if it is not in the usual place")
    ap.add_argument('--host', default='localhost', help='a receiver on another computer (the Computer part is then this one)')
    a = ap.parse_args()
    st = check_heimdall(a)
    check_kraken(a, st)
    check_computer(a)
    nf, nw = count['fail'], count['warn']
    txt = 'NOT READY' if nf else 'READY, with warnings' if nw else 'READY'
    col = '31' if nf else '33' if nw else '32'
    print((f'\033[1;{col}m{txt}\033[0m' if TTY else txt) + f': {nf} failed, {nw} warnings, {count["ok"]} passed')
    return 1 if nf else 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except BrokenPipeError:               # ... | head
        os._exit(1)
    except KeyboardInterrupt:
        sys.exit(130)
