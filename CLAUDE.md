# CLAUDE.md

KrakenSDR suite: a coherent multi-channel RTL-SDR receiver (heimdall) and a
direction-finding / decoding client (kraken_doa) for the 5-channel KrakenSDR,
the 4-channel KerberosSDR and the KrakenSDR Wideband downconverter. Main
target: Raspberry Pi 4/5 (aarch64, NEON); also x86_64 Linux.

**Linux only.** The Windows and macOS ports were removed 2026-12-02: don't
add such code back, build or test there, or list a missing check as open
work. On a Windows development machine, build and test in WSL
(`kraken_doa_v2/tools/doa_track/wsl_setup.sh`), and never run git from WSL
in the Windows checkout (no autocrlf: it rewrites files as LF).

Details live in files not loaded up front - read the one for the area you
change. When docs and code disagree, the code wins.

| Area | Read |
|---|---|
| heimdall: rules, invariants, internals | `heimdall_v2/CLAUDE.md`, then `heimdall_v2/docs/dev/` |
| kraken_doa: rules, command path, testing, one file per feature (in progress: `doa-tracking.md`, the drone bearing tracker) | `kraken_doa_v2/CLAUDE.md`, then `kraken_doa_v2/docs/dev/<topic>.md` |
| Decoder plugins: writing, testing, licensing | `kraken_doa_v2/plugins/SDK.md`, `plugins/<id>/README.md` |
| run.sh / install.sh, Docker, logging, git secret guards | `docs/dev/run-and-deploy.md` |
| librtlsdr fork, compiler flags, licensing, version indicator | `docs/dev/librtlsdr-fork.md`, `compiler-flags.md`, `licensing.md`, `version.md` |
| Long-form suite overview | `docs/dev/suite-reference.md` |
| 8091 data / 8092 control protocols | `gr-krakensdr_v2/docs/heimdall_v2_data_protocol.md`, `..._control_protocol.md` |
| User docs | `README.md`, `DOCKER.md` |

## Layout

```
heimdall_v2/      server (C++20): dongles -> coherent, phase-compensated IQ
  src/{core,sdr,dsp,net,web}/   config.h   index.html (web UI, read once at startup)
kraken_doa_v2/    client: spectrum, VFOs, audio, MUSIC DoA, decoders, map, recorder, AI assistant
  src/  include/config.hpp  kraken_doa.html (web UI, read per request)
  plugins/<id>/   decoder plugins, each its own executable
  plugins/lib/    shared DSP / FEC (libkrakendig.a)
  plugins/sdk/    plugin API + host (MIT)
  liquid.mk  transcribe/ (whisper.cpp)  ai/ (assistant bridge)
gr-krakensdr_v2/  GNU Radio source for heimdall's stream
librtlsdr/        krakenrf/librtlsdr checkout (gitignored; built by make / install.sh)
docker/ scripts/ .githooks/   install.sh  run.sh  install-pi-service.sh  Dockerfile  docker-compose.yml
```

heimdall modules stay acyclic: `core` <- `sdr` <- `dsp`, `net` <- `web`.

## Build and run

```bash
./install.sh         # deps, librtlsdr fork, both apps, plugins; WHISPER=1 adds Voice to Text; OFFLINE_MAP=0 skips map tiles
./run.sh [-w|--wideband] [--kerberos|--kerberos_sw] [--ext_noise]  # tmux split; NO_TMUX=1 = headless, logs/
./run.sh stop
./run.sh check [--freq MHz]   # read-only pre-flight check of the running station

make -C heimdall_v2   [run|clean|rebuild|distclean|status|deps]
make -C kraken_doa_v2 [run|clean|rebuild|distclean|status|debug|whisper]   # also liquid-dsp and every plugin
make -C kraken_doa_v2/plugins PLUGIN=<id>
```

- On a Pi use at most `-j3` (never `-j4` / `nproc`): more can crash it.
- Web UIs need no rebuild: kraken_doa's page is read per request, heimdall's
  `index.html` at startup (restart heimdall).
- Builds use `-march=native` / `-mcpu=native`: build on the machine that runs
  the result (a Pi 5 build fails on a Pi 4).
- Bring-up: heimdall reaches CONVERGED ~25-30 s after start (http://localhost:8070),
  then kraken_doa serves https://localhost:8080.
  `echo '{"command":"get_status"}' | nc localhost 8092` prints heimdall's status.

## Ports

| Port | App | Use |
|---|---|---|
| 8070 | heimdall | web UI |
| 8091 | heimdall | IQ stream; header carries channel count, frequency, phase state |
| 8092 | heimdall | JSON control; no auth, hangs up on HTTP |
| 1234 | heimdall | RTL-TCP read-only tap |
| 8080 | kraken_doa | web UI (HTTPS + WSS) |
| 8081 | kraken_doa | plain-HTTP DoA page for the Android app |
| 8079 | kraken_doa | AI assistant's MCP server, 127.0.0.1 only, bearer token per run |
| 8021 | kraken_doa | optional local web-mapper broadcast |

## How it works

**heimdall**: realtime RTL-SDR callbacks -> allocation-free buffers (an
overflow is reported as a coherence loss, never dropped silently) ->
conversion to phase-compensated samples, broadcast on 8091 -> correlation
(lag servo, phase calibration); a watchdog recalibrates after a desync. The
noise source is switched only through `set_bias_tee_all_devices()`
(`heimdall_v2/src/sdr/sdr_init.cpp`); every hardware variant hooks in there.
The calibration method is settled by measurement: don't reopen it without
new measurements (`heimdall_v2/CLAUDE.md` *Invariants*).

**Element count** N is set at runtime and can change while running; 8
(`NUM_DEVICES`, `MAX_CHANNELS`, `DOA_NUM_ELEMENTS`) is only a ceiling.
Clients follow the channel count in the 8091 header.

**kraken_doa**: 8091 client -> uint8 to complex (a plain loop the compiler
vectorizes; it beats hand-written NEON - keep it) -> one `SharedDecimator`
per VFO -> spectrum, audio (Opus), MUSIC DoA / beamformer, decoder plugins
(child processes over pipes), map, recorder -> uWebSockets on 8080. Every
control command (page, settings replay, web mapper, AI assistant, scanners)
goes through `ControlHandler::handle_websocket_message` / `apply_command` on
the uWS loop thread; from another thread, post it with `loop->defer`.

**8091 phase-state field**: low byte = calibration state; flags above it
(0x100 KerberosSDR manual, 0x200 calibration stale, 0x400 wideband scan,
0x800 independent, 0x1000 generic RTL-SDRs). Every consumer masks the low byte.

## Modes and hardware variants

- **Operating modes**: coherent (calibration, DoA, beamforming), wideband
  scan (tuners side by side, one stitched spectrum), independent (each tuner
  its own frequency and gain; no calibration). DoA parks outside coherent mode.
- **Variants** (`heimdall_v2/docs/dev/operating-modes.md`,
  `kerberos-and-ext-noise.md`, `kraken_doa_v2/docs/dev/wideband-variant.md`):
  - `--wideband` / `-w` (KrakenSDR Wideband): tuners stay at the 1268 MHz IF,
    a retune moves the shared LO; user-facing frequencies are the true RF,
    `uint64_t` end to end. Not wideband scan mode (refused with it).
  - `--kerberos`: calibrates only from Full Recalibration; a retune marks it
    STALE. `--kerberos_sw`: Pi-GPIO switches restore automatic calibration.
  - `--ext_noise`: an add-on array's noise source on the CH0 bias tee;
    refused with `--wideband` / `--kerberos*`.
  - Generic RTL-SDRs (no KrakenSDR): 1-8 dongles, independent mode only, no
    calibration, never a GPIO write (GPIO0 is their bias tee).
- UCA arrays are wired clockwise; `uca_angle_sign()`
  (`kraken_doa_v2/include/globals.hpp`) is the single chirality choke point.

## Rules

### Code
- Check each changed file with a Linux (WSL) build.
- Hz, epoch ms, byte counts and sample counters are `int64_t` / `long long`
  (`llround`, `stoll`, `PRId64`).
- Use the shared wrappers (`net_compat.hpp` `sock_*`, `fs_replace`,
  `platform::` stop handling, `kproc`), and keep the shared copies identical
  in both apps: `host_check.hpp`, `log_sanitize.hpp`, `net_compat.hpp`,
  `platform.*`, `fs_compat.*`, `version_info.*`, `external/pffft/`. Also keep
  equal: `UWS_COMMIT` (both Makefiles, Dockerfile), the `WB_*` constants (both
  config files), `src/rdf_engine.cpp` and its JavaScript port in
  kraken_doa.html (`kraken_doa_v2/tools/replay_validate.mjs --cpp`).
- Never `-Ofast` or `-ffinite-math-only`: NaN means "unknown" in plugin map
  points and rejects bad JSON. Use `is_finite_value()`.

### Runtime files, logging, web security
- Runtime file paths are cwd-relative (Docker runs each app in
  `/data/<app>`). A new static file an app serves also goes into the
  Dockerfile `COPY`, `docker/entrypoint.sh`'s `link_files` and `.dockerignore`.
- Information to stdout, faults to stderr; deployed logs keep only stderr
  (`HEIMDALL_VERBOSE_LOG=1` / `KRAKEN_DOA_VERBOSE_LOG=1` keep stdout).
  Throttle repeating warnings; no escape codes in log lines.
- Keep new routes behind the Host allow-list and Origin = Host checks
  (`KRAKEN_ALLOWED_HOSTS` adds names).

### Decoders
- Shipped: `sik` (drone telemetry), `remoteid`, `adsb`, `uat`, `flarm`,
  `lora` (`sik` and `remoteid` tested on synthetic signals only). The others
  were removed (the team tracks drones): don't add them back.
- Every decoder is an out-of-process plugin; kraken_doa has no protocol code.
  Plugins move between receivers as source folders only (no web upload).
- If a signal carries a per-transmitter ID, report it as a talker
  (`kp::Host::talker`) and test with several transmitters at known bearings
  (`plugins/SDK.md` *ID separation*, `decoder --file x.cf32 --channels 5 --uca 0.12`).
- End-to-end test signals: `plugins/{lora,sik}/tools/testsignals.json`.

### Licensing
- `kraken_doa_v2/` (incl. `plugins/`, `plugins/lib/`): KrakenSDR Source
  Available Licence. No GPL / AGPL / LGPL code in or linked into it (LGPL only
  as a dynamic system library), and nothing translated from GPL projects
  (rtl_433, dump1090 forks, readsb, gr-lora*, ...): use them only as
  references for facts and tests.
- Exception: a plugin folder with its own `LICENSE` is a separate program
  (`flarm`, GPL-3.0); it builds without `plugins/lib` or kraken_doa headers -
  never copy that code into it.
- Ported permissive code keeps its notice and gets a row in that app's
  `THIRD_PARTY_NOTICES.md` (compiled-in dependencies also in
  `scripts/collect-licenses.sh`).
- `heimdall_v2/`, `gr-krakensdr_v2/`: GPL-3.0-or-later. `plugins/sdk/`, root
  scripts, `docker/`, `scripts/`, `.githooks/`: MIT.

### Secrets and git
- `doa_settings.json`, `api_token`, `server.key` stay untracked. A clean
  filter (`scripts/git-secrets-clean`) blanks API keys and station
  coordinates in committed settings JSON; `.githooks/pre-push` blocks
  secrets, map provider API keys, voice codecs and `*.exe` / `*.dll`.
- Voice codecs (ETSI TETRA, AMBE / mbelib, libfdk-aac) are never committed
  or packaged; keep the guards.

### Testing run.sh
- A copy of run.sh still stops the live stack (replaces tmux session
  `krakensdr`, sweeps stale processes): give it its own `TMUX_SESSION` and
  stub out `stop_stale`. It also autobuilds a stale app first:
  `NO_AUTOBUILD=1`, or `BUILD_PAGE_HTTP_PORT` / `_HTTPS_PORT`.

## Dependencies

- **librtlsdr**: the krakenrf fork, linked statically (the distro build lacks
  the sample-clock servo and GPIO control); the Makefile pins the commit.
  Don't install `librtlsdr-dev`.
- **uWebSockets**: pinned (`UWS_COMMIT`; newer master fails to link).
- **FFT**: pffft, vendored (plugins: `plugins/sdk/kraken_fft.hpp`); only
  gr-krakensdr_v2 links FFTW.
- **liquid-dsp**: built from source by `kraken_doa_v2/liquid.mk` (pinned, static).
- **System**: libusb-1.0, cmake, Eigen3, OpenSSL, Opus, zlib, SQLite,
  pkg-config, a C++20 compiler (`make deps` / install.sh).

## Maintaining this file

Add a rule here only if most sessions need it; put details, measurements and
history in the component `CLAUDE.md` files or `docs/dev/` and link them.
Keep it under ~25k characters.
