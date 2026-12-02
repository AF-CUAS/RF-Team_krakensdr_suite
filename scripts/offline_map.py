#!/usr/bin/env python3
"""Downloads the offline map: USGS The National Map tiles (public domain, US only) around a place,
for kraken_doa to serve when there is no internet (docs/dev: kraken_doa_v2/docs/dev/map.md).

  offline_map.py [LAT,LON ...]        default: the team's test area
  --out DIR                           default: kraken_doa_v2/offline_map
                                      (Docker: docker-data/kraken_doa/offline_map)

About 3000 tiles, 70 MB, 7 minutes a place: satellite down to 0.5 m a pixel within 0.8 km, coarser further
out (each zoom level out doubles the reach). A run again only fetches what is missing; another
place is added to those there."""
import argparse, json, math, os, sys, threading, time, urllib.error, urllib.parse, urllib.request
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
TEST_AREA = '39.018852,-104.893537'
N = 6                                   # tiles to each side of the place, per zoom level
LAYERS = {'sat': range(9, 19), 'topo': range(9, 17)}
R = 20037508.342789244
BASE = 'https://basemap.nationalmap.gov/arcgis/rest/services/%s/MapServer/tile/%d/%d/%d'
NAIP = 'https://imagery.nationalmap.gov/arcgis/rest/services/USGSNAIPPlus/ImageServer/exportImage?'


def url(layer, z, x, y):
    if layer == 'topo' or z <= 16:      # cached tiles end at zoom 16
        return BASE % ('USGSTopo' if layer == 'topo' else 'USGSImageryOnly', z, y, x)
    s = 2 * R / 2 ** z
    return NAIP + urllib.parse.urlencode({
        'bbox': f'{-R + x * s},{R - (y + 1) * s},{-R + (x + 1) * s},{R - y * s}', 'bboxSR': 3857, 'imageSR': 3857,
        'size': '256,256', 'format': 'jpg', 'f': 'image', 'interpolation': 'RSP_BilinearInterpolation'})


def fetch(u):
    """The image, or None where there is none; raises when the server can't be reached."""
    for k in range(3):
        try:
            with urllib.request.urlopen(urllib.request.Request(u, headers={'User-Agent': 'Mozilla/5.0'}), timeout=40) as r:
                b = r.read()
            return b if b[:2] == b'\xff\xd8' else None
        except urllib.error.HTTPError as e:
            if e.code in (400, 403, 404):
                return None
            err = e
        except (OSError, ValueError) as e:
            err = e
        time.sleep(1 + k)
    raise OSError(err)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('places', nargs='*', metavar='LAT,LON')
    ap.add_argument('--out', default=os.path.join(HERE, '..', 'kraken_doa_v2', 'offline_map'))
    # (a latitude south of 0 is not an option)
    argv = [' ' + a if a[:1] == '-' and a[1:2].isdigit() else a for a in sys.argv[1:]]
    a = ap.parse_args(argv)
    boxes = []
    for p in a.places or [TEST_AREA]:
        try:
            lat, lon = (float(v) for v in p.split(','))
            if not (abs(lat) <= 85 and abs(lon) <= 180):
                raise ValueError
        except ValueError:
            sys.exit(f'offline_map: "{p.strip()}" is not LAT,LON')
        for layer, zs in LAYERS.items():
            for z in zs:
                n = 2 ** z
                x = int((lon + 180) / 360 * n)
                y = int((1 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2 * n)
                boxes.append([layer, z, max(0, x - N), max(0, y - N), min(n - 1, x + N), min(n - 1, y + N)])
    out = os.path.abspath(a.out)
    mf = os.path.join(out, 'manifest.json')
    jobs = [(l, z, x, y) for l, z, x0, y0, x1, y1 in boxes for x in range(x0, x1 + 1) for y in range(y0, y1 + 1)]
    path = lambda j: os.path.join(out, j[0], str(j[1]), str(j[2]), f'{j[3]}.jpg')
    jobs = sorted({j for j in jobs if not os.path.exists(path(j))}, key=lambda j: j[1])
    print(f'offline map: {len(jobs)} tiles to download' if jobs else 'offline map: already complete', flush=True)
    lock, st = threading.Lock(), {'done': 0, 'none': 0, 'bad': 0, 'bytes': 0, 'run': 0}

    def get(j):
        if st['run'] >= 12:             # the server is gone: don't wait for the rest
            return
        try:
            b = fetch(url(*j))
        except OSError as e:
            with lock:
                st['bad'] += 1; st['run'] += 1; st['err'] = e
            return
        if b:
            p = path(j)
            os.makedirs(os.path.dirname(p), exist_ok=True)
            with open(p + '.part', 'wb') as f:
                f.write(b)
            os.replace(p + '.part', p)
        with lock:
            st['run'] = 0; st['done'] += 1; st['none'] += not b; st['bytes'] += len(b or b'')
            if st['done'] % 250 == 0:
                print(f"   {st['done']} / {len(jobs)}  ({st['bytes'] / 1e6:.0f} MB)", flush=True)

    with ThreadPoolExecutor(4) as ex:
        list(ex.map(get, jobs))
    got = any(f.endswith('.jpg') for l in LAYERS for _, _, fs in os.walk(os.path.join(out, l)) for f in fs)
    if got:
        old = []
        try:
            with open(mf) as f:
                old = json.load(f)['boxes']
        except (OSError, ValueError, KeyError, TypeError):
            pass
        with open(mf + '.part', 'w') as f:
            json.dump({'attr': 'USGS The National Map', 'boxes': old + [b for b in boxes if b not in old]}, f)
        os.replace(mf + '.part', mf)
    if st['none']:
        print(f"   {st['none']} tiles do not exist (USGS maps cover the US only)")
    left = len(jobs) - st['done']
    if left:
        sys.exit(f"offline map: {left} of {len(jobs)} tiles could not be downloaded ({st.get('err')}) - run it again: python3 scripts/offline_map.py")
    if not got:
        sys.exit('offline map: no tiles for this place')
    return 0


if __name__ == '__main__':
    sys.exit(main())
