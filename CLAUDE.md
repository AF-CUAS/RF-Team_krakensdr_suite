# CLAUDE.md

KrakenSDR suite: a coherent multi-channel RTL-SDR receiver (heimdall) and a
direction-finding / decoding client (kraken_doa) for the 5-channel KrakenSDR,
the 4-channel KerberosSDR and the KrakenSDR Wideband downconverter. The main
target is the Raspberry Pi 4/5 (aarch64, NEON); it also builds for x86_64
Linux.

**This team runs the suite on Linux only** (decided 2026-12-02). The Windows
and macOS ports (`_WIN32` / `__APPLE__` code, `win/`, `mac/`, `windows/`, the
Makefiles' `WINDOWS` / `MACOS` parts) were removed that day: don't add such
code back, don't build or test there, and don't list a missing Windows or
macOS check as open work. `docs/dev/` notes that mention them are history.
The development machine may still be Windows:
Linux builds and tests run in WSL (`kraken_doa_v2/tools/doa_track/wsl_setup.sh`).
Never run git from WSL in the Windows checkout: it has no autocrlf and
rewrites files as LF.

This file holds what every session needs. Details are in files that are not
loaded up front - read the one for the area you are changing. The docs record
measurements and decisions; when they disagree with the code, the code wins.

| Area | Read |
|---|---|
| heimdall: rules and invariants, then the internals (calibration, coherence recovery, pipeline, operating modes, drag retunes, calibration hold) | `heimdall_v2/CLAUDE.md`, then `heimdall_v2/docs/dev/` |
| kraken_doa: rules, the command path, testing; then one file per feature (index at the end of its CLAUDE.md; in progress: `doa-tracking.md`, the drone bearing tracker and the raw-frame log, `LOG_RAW:`, and `tools/doa_track/filter_bench.py` for tuning its Kalman filter) | `kraken_doa_v2/CLAUDE.md`, then `kraken_doa_v2/docs/dev/<topic>.md` |
| Writing, testing and licensing a decoder plugin | `kraken_doa_v2/plugins/SDK.md`, `kraken_doa_v2/plugins/<id>/README.md` |
| run.sh / install.sh internals, Docker, logging, network access checks, git secret guards | `docs/dev/run-and-deploy.md` |
| The librtlsdr fork (fast retunes, USB transfer counts) | `docs/dev/librtlsdr-fork.md` |
| Compiler flags and the measurements behind them | `docs/dev/compiler-flags.md` |
| Licence of each part, audits, clean-room rewrites | `docs/dev/licensing.md`, `LICENSE` |
| Long-form suite overview (architecture, configuration, every feature, algorithms) | `docs/dev/suite-reference.md` |
| Version indicator (from git; VERSION file, compiled-in fallbacks; Docker, package) | `docs/dev/version.md` |
| 8091 data / 8092 control wire protocols | `gr-krakensdr_v2/docs/heimdall_v2_data_protocol.md`, `..._control_protocol.md` |
| User docs | `README.md`, `DOCKER.md` |

## Layout

```
heimdall_v2/      server (C++20): dongles -> coherent, phase-compensated IQ
  src/{core,sdr,dsp,net,web}/   config.h   index.html (web UI, read once at startup)
kraken_doa_v2/    client: spectrum, VFOs, audio, MUSIC DoA, decoders, map, recorder, AI assistant
  src/  include/config.hpp  kraken_doa.html (web UI, read at runtime)
  plugins/<id>/   decoder plugins, each its own executable
  plugins/lib/    shared DSP / FEC (libkrakendig.a)
  plugins/sdk/    plugin API + host (MIT)
  liquid.mk  transcribe/ (whisper.cpp helper)  ai/ (assistant bridge)
gr-krakensdr_v2/  GNU Radio source for heimdall's stream
librtlsdr/        krakenrf/librtlsdr checkout (gitignored; built by make / install.sh)
docker/ scripts/ .githooks/   container entrypoint; git clean filter, licence collection, pre-flight check, offline map download; pre-push hook
install.sh  run.sh  install-pi-service.sh  Dockerfile  docker-compose.yml
```

heimdall module dependencies stay acyclic: `core` depends on nothing, `sdr`
on core, `dsp` and `net` on core + sdr, `web` on all four.

## Build and run

```bash
./install.sh         # deps (apt), librtlsdr fork, both apps, plugins; WHISPER=1 adds Voice to Text; offline map tiles (OFFLINE_MAP=0: none)
./run.sh [-w|--wideband] [--kerberos|--kerberos_sw] [--ext_noise]  # tmux split; NO_TMUX=1 = headless, logs/
./run.sh stop
./run.sh check [--freq MHz]   # pre-flight check of the running station (read-only)

make -C heimdall_v2   [run|clean|rebuild|distclean|status|deps]   # fetches pinned uWebSockets + the fork's static lib
make -C kraken_doa_v2 [run|clean|rebuild|distclean|status|debug|whisper]   # also builds liquid-dsp and every plugin
make -C kraken_doa_v2/plugins PLUGIN=<id>                         # one plugin
```

- Use at most 3 parallel jobs on a Pi (`-j3`, never `-j4` / `nproc`): more
  can crash it (install.sh picks 1-3 jobs by RAM; on x86_64 up to every core, 2 GB each).
- The web UIs need no rebuild. kraken_doa reads its page per request (edit,
  refresh the browser); heimdall reads `index.html` once at startup (edit,
  restart heimdall).
- Builds use `-march=native` / `-mcpu=native`, so build on the machine that
  runs the result (a Pi 5 build fails on a Pi 4 with illegal instruction).
  A flags stamp recompiles everything when the flags change.
- Bring-up check: heimdall reaches CONVERGED ~25-30 s after start (web UI
  http://localhost:8070), then kraken_doa serves https://localhost:8080.
  `echo '{"command":"get_status"}' | nc localhost 8092` prints heimdall's status.

## Ports

| Port | App | Use |
|---|---|---|
| 8070 | heimdall | web UI (HTTP + WebSocket) |
| 8091 | heimdall | multi-channel IQ stream; the header carries channel count, frequency, phase state |
| 8092 | heimdall | JSON control; no auth, but hangs up on any HTTP request |
| 1234 | heimdall | RTL-TCP read-only tap (tuning commands ignored; a busy port is not fatal) |
| 8080 | kraken_doa | web UI (HTTPS + WSS) |
| 8081 | kraken_doa | plain-HTTP DoA value page for the Android app |
| 8079 | kraken_doa | AI assistant's MCP server, 127.0.0.1 only, bearer token per run |
| 8021 | kraken_doa | optional local web-mapper broadcast |

## How it works

**heimdall**: per-dongle RTL-SDR callbacks (realtime threads) -> L1 buffers
(allocation-free; an overflow is reported as a coherence loss, never dropped
silently) -> sample drain (realtime) -> L2-raw -> conversion worker (uint8 ->
phase-compensated samples, broadcast on 8091) -> correlation processor (pffft
cross-correlation, lag servo, phase calibration). A coherence watchdog flushes
and recalibrates after a desync. Calibration uses the KrakenSDR's internal
noise source, switched only through `set_bias_tee_all_devices()`
(`heimdall_v2/src/sdr/sdr_init.cpp`); every hardware variant hooks into that
one function. The calibration method (lag servo on the sample-clock register,
phase-only, gain not corrected, fixed IF VGA) is settled by measurement: don't
reopen it without new measurements (`heimdall_v2/CLAUDE.md` *Invariants*).

**Element count**: the live count N is set at runtime (`-n`, the saved
`num_elements`, or the KrakenSDR serials attached) and can change while
running; 8 (`NUM_DEVICES`, `MAX_CHANNELS`, `DOA_NUM_ELEMENTS`) is only a
ceiling. Clients follow the channel count in the 8091 header.

**kraken_doa**: TCP client (8091) -> uint8 to complex (a plain loop the
compiler vectorizes; it beats hand-written NEON - keep it) -> one
`SharedDecimator` per VFO (integer decimation, block-FIR cascade chosen by
`planStages`; all VFOs in one pass per antenna) -> spectrum (pffft), audio
mixer (Opus to the page), MUSIC DoA / beamformer, decoder plugins (child
processes over pipes), per-talker DoA, map, recorder -> uWebSockets on 8080.
Every control command (browser messages, the settings replay, the web
mapper, the AI assistant's MCP tools, the scanners) goes through
`ControlHandler::handle_websocket_message` / `apply_command` and runs only on
the uWS loop thread; from any other thread, post it with `loop->defer`.

**8091 phase-state field**: the low byte is the calibration state; higher
bits are flags (0x100 KerberosSDR manual mode, 0x200 calibration stale,
0x400 wideband scan, 0x800 independent, 0x1000 generic RTL-SDRs - coherent
mode unavailable). Every consumer masks the low byte.

## Modes and hardware variants

- **Operating modes** (top bar): coherent (the array: calibration, DoA,
  beamforming), wideband scan (tuners side by side in one stitched spectrum;
  discrete scanner), independent (each tuner its own frequency, gain and
  pane; no calibration). The client follows heimdall's mode from the header
  flags and parks DoA / beamforming outside coherent mode.
- Hardware variants (details: `heimdall_v2/docs/dev/operating-modes.md`,
  `kerberos-and-ext-noise.md`, `kraken_doa_v2/docs/dev/wideband-variant.md`):
  - **`--wideband` / `-w`** (KrakenSDR Wideband downconverter, both apps):
    tuners stay at the 1268 MHz IF and a retune moves one shared LO; the
    user-facing frequency is always the true RF, `uint64_t` end to end. Not
    the same thing as wideband scan mode (refused with this variant).
  - **`--kerberos`** (KerberosSDR, no noise-source switch): calibrates only
    from the web UI's Full Recalibration; a retune marks it STALE.
    **`--kerberos_sw`**: Pi-GPIO antenna switches restore automatic
    calibration.
  - **`--ext_noise`**: an add-on array's noise source on the CH0 bias tee
    replaces the internal one. Refused with `--wideband` / `--kerberos*`.
  - **Generic RTL-SDRs** (no KrakenSDR attached, no flag): whatever dongles
    are attached (1-8), independent mode only, no calibration and never a
    GPIO write (a generic dongle's GPIO0 is its antenna bias tee); 8091
    flag 0x1000.
- UCA arrays are wired clockwise; `uca_angle_sign()`
  (`kraken_doa_v2/include/globals.hpp`) is the single chirality choke point.

## Rules

### Portability
- A Linux regression is the main risk: check each changed file with a WSL /
  Linux build.
- Hz, epoch ms, byte counts and sample counters are `int64_t` /
  `long long`; use `llround`, `stoll`, `%lld` / `PRId64`.
- Use the shared wrappers: `net_compat.hpp` `sock_*`, `fs_replace`,
  `platform::` stop handling, `kproc` for child processes.
- Keep shared copies identical in both apps: `host_check.hpp`,
  `log_sanitize.hpp`, `net_compat.hpp`, `platform.*`, `fs_compat.*` and
  `version_info.*` (only the include path differs), `external/pffft/`. Also keep equal: `UWS_COMMIT` in both Makefiles and the
  Dockerfile; the `WB_*` constants in both config files;
  `src/rdf_engine.cpp` and its JavaScript port in kraken_doa.html (check with
  `kraken_doa_v2/tools/replay_validate.mjs --cpp`).

### Numerics
- Never build with `-Ofast` or `-ffinite-math-only`: they turn
  `std::isfinite` / `std::isnan` into constants, and NaN is how plugin map
  points say "unknown" and how bad JSON input is rejected. kraken_doa uses
  `-O3 -ffast-math -fno-finite-math-only`; heimdall and the plugins use
  `-O3 -fno-math-errno -fcx-fortran-rules` without fast-math. Use
  `is_finite_value()` for finiteness checks.

### Runtime files, logging, web security
- Every runtime file path is cwd-relative (Docker runs each app in
  `/data/<app>`). A new static file an app serves must also go into the
  Dockerfile `COPY`, `docker/entrypoint.sh`'s `link_files` and the
  `.dockerignore` allow-list.
- Information goes to stdout, faults to stderr. When stdout is not a
  terminal it is discarded at startup, so deployed logs hold only errors
  (`HEIMDALL_VERBOSE_LOG=1` / `KRAKEN_DOA_VERBOSE_LOG=1` keep it). Throttle
  warnings that can repeat. All output passes a sanitizer that replaces
  control characters, so log lines must not contain escape codes (the
  dashboards write theirs straight to the terminal).
- Both apps check a Host allow-list (DNS rebinding; `KRAKEN_ALLOWED_HOSTS`
  adds names) and Origin = Host on browser requests; keep new routes behind
  those checks. kraken_doa has an optional API token.

### Decoders
- Shipped: `sik` (drone telemetry), `remoteid`, `adsb`, `uat`, `flarm`, `lora`
  (`sik` and `remoteid` are tested on synthetic signals only). 29 others were removed 2026-12-02 (the team tracks drones): don't add them back. Docs that name
  them are history.
- Every decoder is an out-of-process plugin; kraken_doa itself contains no
  protocol code. Plugins move between receivers as source folders only -
  there is deliberately no web upload or rebuild.
- ID separation is part of every decoder: if the signal carries a
  per-transmitter ID, report it as a talker (`kp::Host::talker`) and test
  with several transmitters at known bearings (`plugins/SDK.md`
  *ID separation*, `plugins/sdk/tools/uca_scene.py`,
  `decoder --file x.cf32 --channels 5 --uca 0.12`).
- Debug playback (`plugins/<id>/tools/testsignals.json`, end-to-end checks
  through the real pipeline): LoRa's four 902-928 MHz entries and `sik`'s
  (the team tracks drones; the others were removed 2026-12-02).

### Licensing
- `kraken_doa_v2/` (including `plugins/` and `plugins/lib/`) is under the
  KrakenSDR Source Available Licence. No GPL / AGPL / LGPL code in it or
  linked into it (LGPL only as a dynamic system library), and nothing
  translated from GPL projects (rtl_433, dump1090 forks, readsb, rs1729/RS,
  OP25, osmo-tetra, gr-lora*, srsRAN, ...). Use those only as documentation
  of facts and as test references; write from the standards and
  measurements.
- Exception: a plugin folder with its own `LICENSE` is a separate program
  under that licence (`flarm` GPL-3.0).
  `plugins/Makefile` builds it without `plugins/lib` or kraken_doa headers
  and fails on a stray include; never copy `plugins/lib` or kraken_doa code
  into such a plugin.
- Code ported from permissive projects keeps its full notice and gets a row
  in that app's `THIRD_PARTY_NOTICES.md`; a dependency compiled into a
  binary also goes into `scripts/collect-licenses.sh`.
- `heimdall_v2/`, `gr-krakensdr_v2/`: GPL-3.0-or-later. `plugins/sdk/`:
  MIT. Root build / run / packaging scripts, `docker/`, `scripts/`,
  `.githooks/`: MIT.

### Secrets and git
- `doa_settings.json`, `api_token` and `server.key` stay untracked. A clean
  filter (`scripts/git-secrets-clean`) blanks API keys and station
  coordinates in committed settings JSON, and `.githooks/pre-push` blocks
  secrets, recognisable map provider API keys added to any file, voice
  codecs and any `*.exe` / `*.dll`. install.sh registers both per clone.
- Voice codecs (ETSI TETRA, AMBE / mbelib, libfdk-aac) are never committed or
  packaged (licensing). The suite's own codec code was removed 2026-12-02;
  the guards above stay.

### Testing run.sh
- Running a copy of run.sh still stops the live stack: it replaces the tmux
  session `krakensdr` and sweeps stale heimdall / kraken_doa processes. Give
  the copy its own `TMUX_SESSION` and stub out `stop_stale`. run.sh also
  builds a stale / missing app first (`scripts/autobuild.sh`) with a page on
  8070 / 8080: `NO_AUTOBUILD=1`, or `BUILD_PAGE_HTTP_PORT` / `_HTTPS_PORT`.

## Dependencies

- **librtlsdr**: the krakenrf fork, linked statically (a distro build lacks
  the sample-clock servo and GPIO control); the Makefile keeps the clone at
  the commit heimdall needs (`docs/dev/librtlsdr-fork.md`). Don't install
  `librtlsdr-dev`; distro rtl-sdr packages may stay installed.
- **uWebSockets** is pinned (`UWS_COMMIT`; newer master fails to link); the
  Makefiles move a checkout back to the pin.
- **FFT**: pffft, vendored in both apps (plugins: `plugins/sdk/kraken_fft.hpp`).
  Nothing in the suite links FFTW except gr-krakensdr_v2.
- **liquid-dsp**: built from source by `kraken_doa_v2/liquid.mk` (pinned,
  static, without FFTW / libfec).
- **System**: libusb-1.0, cmake, Eigen3, OpenSSL, Opus, zlib, SQLite,
  pkg-config, a C++20 compiler (`make deps` / install.sh install them).

## Maintaining this file

Keep it under ~25k characters (Claude Code warns at 40k). Add a rule or fact
here only if most sessions need it; put details, measurements and history in
the component `CLAUDE.md` files or `docs/dev/`, and link them from here. The
same holds for `heimdall_v2/CLAUDE.md` and `kraken_doa_v2/CLAUDE.md` (loaded
whenever work touches those folders): rules there, a feature's design,
measurements and test history in that folder's `docs/dev/`.
