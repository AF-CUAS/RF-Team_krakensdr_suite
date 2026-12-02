# DoA per talker

Moved verbatim from `kraken_doa_v2/CLAUDE.md` on 2026-10-24 (that file now keeps
only what every kraken_doa session needs, plus an index of these files). Not
loaded automatically. *Italic* topic names refer to the other files in this
folder (index: `README.md` here, or the table in `kraken_doa_v2/CLAUDE.md`);
"above" / "below" meant elsewhere in the old file.

**DoA per talker (SiK / MAVLink systems, Remote ID drones, ADS-B and UAT aircraft, FLARM / OGN aircraft, LoRa / Meshtastic nodes / LoRaWAN DevAddrs; `src/talker_doa.cpp`, 🗺 Map 📡 DF panel; notes on the decoders removed 2026-12-02 are gone, an example may still name one):**
- RULE (ID separation, the user's 2026-10-15): every decoder whose signal
  carries a coded ID per TRANSMITTER reports it as a talker - a core part
  of every such decoder, new ones included. How + how to test:
  plugins/SDK.md *ID separation*.
- Goal: a VFO can carry many transmitters; its own DoA
  mixes them. The decoder names who transmits when, the VFO's signal is cut
  at those boundaries and each radio's own samples go through MUSIC - one
  bearing (+ history + mobile DF heat map) per unit ID, picked on the map
- Plugin API (kraken_plugin.hpp): `kp::Talker {id, label, start_s, end_s,
  channel}`, `Host::talker(t)` (again per frame: end_s grows; a new id ends
  the previous one ON ITS CHANNEL where it starts) / `talker_end(at_s,
  channel)`, `Info::talkers`
  (`--info` "talkers", `PluginInfo::talkers`). Times are `Host::time()` =
  plugin input samples / rate since the process started (WireHost: during
  process() it is the block's FIRST sample). Wire TALKER 30 (id, label,
  start, end as "%.4f" text [, channel - omitted for 0]) / TALKER_END 31
  (at [, channel]). The offline test host cuts spans like the live host and
  prints them ("talkers: N transmissions", "ch N")
- Channels (concurrent transmissions, `kp::Talker::channel`): `Runner::talkers` holds one open talker per
  channel; `TalkerSpan::channel`. TalkerDoa commits a frame inside a
  channel != 0 span only `CHANNEL_HOLD_MS` (1.5 s) after MUSIC computed it -
  the other slot's radio may be reported later with a start backdated over
  it. Id "?" (`tdoa::unnamed_talker`) = a busy channel whose radio isn't
  known yet: its span blocks frames like any other (two ids -> dropped) but
  creates no talker; frames only inside it wait. When the plugin learns the
  id it reports it from the same start, so the host closes "?" at zero
  length. Lib plugins: `dig::Bridge::talkers(rate)` sets RxContext::talker /
  talker_end (receiver indexes + channel -> Host::time()), `restart_clock()`
  in reset()
- Sample clock: `DecimatorInstance::stream_pos` counts the VFO's decimated
  samples; run_pipeline stamps each block (`MultiChannelDecimated::
  stream_pos`, fetch_add of min_samples) and passes it to MUSIC and to
  `DigitalDecoder::push(.., pos)` (NO_POS = count locally, offline tests).
  Each `Runner` keeps `pos_map` (plugin sample p0 + i = VFO position v0 + i
  * in_rate / plugin_rate, per SENT chunk - dropped chunks never reach the
  plugin's clock; 60 s kept) and turns TALKER times into VFO positions ->
  `dig::TalkerSpan {plugin, id, label, start, end, closed, rate}` ->
  `DigitalDecoder::set_talker_handler` (set by `DecimatorManager::
  ensureDigital`, holds the TalkerDoa, never the instance). Open talkers are
  closed by the host on RESET (retune / mode change), process restart /
  crash / rebuild and stop
- MUSIC: `acc_pos_` maps accumulator samples to stream positions, so
  extractSnapshotsOptimized knows each frame's [a, b); the frame's OWN
  trace-normalised covariance (before the temporal averaging, which would
  mix in earlier frames) goes to `setFrameTap` for every computed frame -
  published or not (publish hold), but none while MUSIC is
  skipped (FFT squelch closed, calibration, retune hold).
  `spectrumFromCovariance(R)` = MUSIC on a given R with the live steering
  vectors (2D max-projection for 3D custom arrays), source count (auto: the
  estimate without hysteresis), half-plane and array offset, own
  eigensolver - the processor's results untouched
- `tdoa::TalkerDoa` (one per VFO, `DecimatorInstance::talker_doa`, active
  while its decoder is on - `setDigitalMode`; off = forget all): frames wait
  (<= FRAME_WAIT_S 6 s - the unit ID comes ~0.5 s + queue after the call
  start) until a span claims them: a frame lies GUARD_S (40 ms) inside one
  talker's span and touches no other talker's span -> its covariance is
  added (weighted by samples) to the talker's CURRENT transmission (one
  span = one transmission; a new one pushes the previous bearing into
  `hist`, max 20) and MUSIC is re-run on the sum (dirty ones each update,
  all every 2 s so array setting changes follow); the frame alone is also
  run through MUSIC and returned as a `TalkerFrame` (a mobile DF record).
  Frames straddling a boundary / two radios / gaps are dropped. A MUSIC
  frequency move > 10 kHz resets it. Talkers kept 30 min after last heard
  (packet talkers: below), MAX_TALKERS 500 (the least recently heard go
  first). Lock order: the tap runs under the MUSIC lock and takes ours;
  update() never calls MUSIC while holding ours
- rdf_mapper: the sampler (10 Hz) calls `update()` + `snapshot()` per VFO
  with DoA (coherent + DoA on) and feeds each TalkerFrame into the key
  {vfo, tid}'s own gate -> its own solver (created with its first record or
  a saved session; at most MAX_TALKER_MAPS 32 in memory - the stalest is
  parked, ~3 MB of grids each). The status adds `talkers:[{vfo, tid, label,
  active, tx, tframes, tx_frames, age, tx_age, doa (array frame, as the
  DoA plot), lobe / peak (the latest transmission turned to north with the
  heading at its last frame, cached once the 20 s track no longer reaches
  it), conf, held, frames, gate_m, moved_m, records, hist:[[age, compass |
  null, doa, conf, frames]]}]`, and `tfull`: false = only the talkers
  heard in the last TALKERS_RECENT_MS 10 s (every push but each
  TALKERS_FULL_EVERY 5th - 2.5 s - and the one after GET_RDF; an ISM
  receiver keeps hundreds of devices for 24 h, all of them twice a second
  was a few hundred kB/s per page). Those partial pushes are sent as
  `{"rdf_part":..}` (same fields), the full ones as `{"rdf":..}`: a page
  loaded before partial pushes existed - an open tab reconnects by itself
  after the stack restarts, keeping its old code - took each partial push
  for the whole list and the DF list flashed between one device and all of
  them; it ignores `rdf_part` (full list every 2.5 s, lobes 0.4 Hz until
  reloaded). `rdfOnStatus(m, partial)` keeps the others from the
  previous pushes, their ages (age, tx_age, hist) moved on by the time
  since, `active` false. `rdf_grid` has `tid`. `RDF_RESET:<vfo>`
  resets the VFO and its talkers, `RDF_RESET:<vfo>:<tid>` one talker
- UI ("Mobile DF" block): `#map-df-tid` (shown when the selected VFO(s)
  have talkers): Whole signal ('' - the VFO as before) / Every radio ('*':
  every talker's latest lobe + bearing labelled with its ID, own colours
  from the ID hash, dashed + faint when not on air, estimates) / one radio
  ('vfo|tid': its lobe, earlier transmissions as faint bearing lines, its
  heat map / lines / estimate, status line). `#map-df-tl` lists the
  talkers (on air ●, ID, label, bearing - compass, or "arr" = the DoA
  plot's angle when there is no heading -, last heard, transmissions);
  clicking a row selects it (again = Whole signal). `mapState.rdfTid`
  (localStorage); `rdfGrids` keyed "vfo|tid"
- Order (`rdfTalkersListed`, list + dropdown), per kind (`rdfKinds`): the
  column heading the user clicked (`th[data-sort]` -> `rdfSetSort`, picked
  by press + release like the rows; again = reversed, counts start with
  the most; `mapState.rdfSort[kind] = [col, 1|-1]`, localStorage; ▲ / ▼ on
  the heading), else `RDF_SORT_DEF`: radios newest first; packet talkers
  (aircraft / ships) NEAREST first by their reported position (Dist
  column; needs the decoder's Plot on map), those without one by name -
  newest first reshuffled a busy ADS-B list with every packet; DME beacons
  and ISM devices by name (newest first moved the device the user was about
  to click on every transmission, and devices heard in the same second
  swapped places on every push: there was no tie-break). Ties always go by
  name, ID, VFO; empty values last. Radios stay above packet talkers. Name
  and reading cells are clipped (130 / 80 px, `.clip`, full text as the
  tooltip) so Bearing / Heard / Tx fit the 380 px panel. The list is only
  built while the panel is open. Column headings per kind (`heads` in
  rdfRenderPanel; a kind missing there gets the generic `talker` ones - until
  2026-10-16 a missing one threw: LoRa nodes ('node') were in the ID
  selector but the list stayed empty and the map wasn't redrawn after a DF
  push or a panel control (`mapSet` -> `mapUpdateControls` threw before
  `mapDraw`) - the user's "nodes only in the lower info pane"). A NEW KIND needs
  `RDF_PK_KIND`, `rdfIcon`, `heads`, `RDF_SORT_DEF` (and `RDF_PK_UNIT` /
  `RDF_POS_KINDS` / `RDF_KIND_WORD` where they apply). Dist / Δ pos columns
  only while a listed talker has a reported position (map point + station):
  empty ones pushed Heard / Tx out of the panel. Aircraft are named by callsign (`rdfShortName` / `rdfAirParts`:
  the ADS-B talker label is "CALLSIGN · 35000 ft"): the lobe label, the
  list's first column (bold; ICAO second), the dropdown "CALLSIGN (ICAO)";
  the ICAO until a callsign is known. A row is picked by press + release
  (`rdfTlDown` / `rdfTlUp`, the row remembered at the press, <= 8 px
  movement), not `click`: the list is rebuilt several times a second and a
  click whose press and release hit different row elements was lost
- On the map: the talker whose lobe is shown alone (`rdfTrackedPt()`: one
  picked in the list / ID selector, with a map point - its decoder's Plot on
  map) gets a 19 px ring in its lobe's colour; the point whose popup is open
  (also a decoder-table row click, `digTableRowClick`) a white 14 px one -
  both with a dark edge. A decoder point's popup (`mapPointPopupHtml`) has a
  "📡 DoA" button in its header when the point is a talker of the DF status
  (`rdfPopupTalker`: same VFO + id; coherent only): `rdfTrackBtn` picks it
  (switches the panel's VFO select to its VFO unless All, opens the panel,
  Lobe on), again = Whole signal; "DoA ✓" while picked. It acts on
  pointerdown: the popup is rebuilt every second ("Updated N s ago")
- Packets (ADS-B per aircraft; `kp::Talker::packet`, wire flags field "p",
  times sent with 7 decimals; since adsb v2.0 - every antenna, option
  `pulse_doa` - each with its own pulse covariance, `kp::Talker::cov`, so
  the ring below isn't kept for it - see *ADS-B*): the plugin reports every accepted message
  of a confirmed aircraft (`queue_packet` in plugins/adsb: start = the
  first preamble pulse - mag_ index + timing phase / 5, mapped through
  `abs0_` / `blk_abs_` to host.time() -, end = + (8 + bits) us; offline
  check on a synthetic feed: start within 0.5 sample of the truth, sd
  0.16). Engine: packet -> one closed TalkerSpan {packet} (vfo_pos rounds;
  <= 50 ms). TalkerDoa: while packets come (`want_blocks_`, off after
  PACKET_IDLE_MS 30 s without, ring freed) the pipeline calls
  `add_block()` for every block except while heimdall calibrates / the
  retune hold runs (a gap: packets across it are dropped) - NOT gated by the
  FFT squelch (the decoder confirms each packet itself; until 2026-10-13 it
  sat inside MUSIC's squelch gate, and on a 2.4 MHz ISM VFO with the FFT
  squelch on the averaged spectrum opened late or never for a short burst:
  devices decoded at once took minutes to reach the DF list, or never did)
  -> per CHUNK (16) stream samples the
  upper-triangle covariance into a ring of RING_S 1.5 s (5 ch at 2.4 MHz:
  ~27 MB, ~8 % of a Pi 5 core); a packet = sum of the chunks entirely
  inside it (>= 2), trace-normalised; waits PACKET_HOLD_MS 200 for an
  overlapping packet of another talker (both dropped). Per aircraft
  R = sum of packets weighted exp(-dt / PACKET_TAU_S 1.5 s) in stream
  time, MUSIC at most every PACKET_RECOMPUTE_MS 1 s, `hist` every 10 s
  (its bearing track), tx = packets, tx_frames = packets in the average;
  forgotten after PACKET_TTL_MS 2 min (or 30 x avg_s, or the plugin's
  `kp::Talker::keep_s` - wire TALKER field 13, `TalkerSpan::keep_s`,
  `TalkerInfo::keep_s`; ism: its "Keep devices" option, 24 h). No mobile DF
  records. rdf_mapper: `pk:true`, lobe turned with the heading at
  `spec_ms`, no lobe 60 s after its last packet (a talker with `keep_s` - ISM devices - keeps its lobe as long as it is kept: picked in the DF list hours later it still shows; "Every ..." draws only those heard in the last 60 s). UI: ✈ rows, "Every
  aircraft", Δ pos column + selected-aircraft line = DF bearing minus the
  bearing to its ADS-B map point (needs the decoder's Plot on map;
  `rdfPosCheck`), "ADS-B check" = median / quartiles of that over the
  aircraft heard < 30 s (`rdfPosSummary`) - a steady offset = array
  mounting / heading error.
  What became of a VFO's packets is counted (`TalkerDoa::packet_stats()`,
  `PacketStats`: in / ok / late - its samples had left the ring / gap - the
  ring started after it / early / overlap / other, the report lag - stream
  past the packet's end when it came - last / median / max of the last
  minute, the ring's length, the latest 20 drops with id, reason, lag) ->
  the DF status per VFO `pk` -> the 📡 DF panel's "Dn: N decoded, M with a
  bearing · k too late (reported up to x s after, y s kept), ..." line
  (`rdfPkLine`, the drops in its tooltip). Added 2026-10-13: ISM devices
  decoded at once that never reached the DF list could not be told apart
  (every drop was silent).
- Channel filtering (AIS): `kp::Talker::freq_hz` / `bw_hz` (packet's
  centre in the plugin's band - the engine maps it to the VFO's: + afc_hz_),
  `avg_s` (averaging; also TTL = max(2 min, 30
  avg_s) and the lobe kept max(60 s, 15 avg_s)). Wire TALKER fields 7-9.
  TalkerDoa keeps the raw samples while the VFO rate <= RAW_MAX_RATE (500
  kHz; 5 antennas at 100 kHz ~ 6 MB for RING_S) and `packet_cov_raw`
  mixes each antenna by -freq, Hamming-windowed-sinc low-pass (cut-off
  bw / 2, ~3 fs / bw taps, run-in from the samples before the packet),
  covariance over exactly the packet; overlapping packets are only dropped
  when on the same channel. Above 500 kHz the chunk ring as before (ADS-B,
  DME; freq ignored) - unless a packet named a channel <= WIDE_CHAN_MAX_BW
  250 kHz (the ism plugin's devices in 2.4 MHz): `want_wide_` then keeps the
  samples themselves as 16-bit (`wide_raw_`, x WIDE_SCALE 8192, WIDE_RING_S
  2.5 s: 120 MB at 2.4 MHz with 5 antennas; not released after
  PACKET_IDLE_MS - a fob / door sensor after a quiet spell lost its
  transmission - only with the decoder. It was 1 s: the ism plugin reports a
  device when its burst group ends, up to MAX_LEN_S 1.2 s after the device's
  rows when other activity keeps the group open, + the queue - live 1.3-1.8
  s for a weather station on the tuner centre, 8 of 19 transmissions without
  a bearing, seen with the drop counters below) and `packet_cov_wide` applies the
  same channel filter as complex taps h[t] e^(-iwt) (mixing first differs
  only by a phase common to all antennas) at <= WIDE_MAX_OUT 1024 points
  spread over the packet, at most one per fs / (3 bw) - the filter at all
  576k samples of a 0.24 s packet was ~1 G multiply-adds; ~2 M now; without
  a channel (digital squelch) <= 16384 samples spread over the piece. A
  channel <= 10 kHz that the 401 taps can't resolve (2 ceil(3 fs / bw) + 1 >
  401: a wildlife collar's 1 kHz in 2.4 MHz - the taps passed ~36 kHz)
  goes through `narrow_cov` in both raw modes: mixed down and summed over D
  = fs / (16 bw) samples, then the Hamming sinc at fs / D (<= WIDE_MAX_OUT
  outputs) - no existing plugin's channel is that narrow. The
  16-bit ring costs less per sample than the chunk ring (3.6 vs 7.8 % of a
  Pi 5 core, scratchpad bench/ring_bench). Why (scratchpad e2e/ab.sh, 7
  devices across the 2.4 MHz, transmissions overlapping): filtered 7/7
  bearings exact in every run, whole band 5-6/7 (Schrader read the
  LaCrosse's 90 deg, a fob 96 deg) at the same kraken_doa CPU (~130 %).
  PACKET_IDLE_MS 5 min; MAX_PACKET_S 0.25 (5 AIS slots).
  Status `pl` = the talker's plugin (UI: ✈ / ⛴ / 📡 beacon for `dme` / 📟
  device for `ism` - `rdfKind`; "Every aircraft / ship / beacon / device",
  "Position check"; beacons and devices have no reported position: no Dist
  / Δ pos columns, no Plot-on-map hint; beacons counted in pulse pairs,
  devices in transmissions; both listed by name. A bearing whose lobe has
  gone - 60 s after the last packet - is the compass bearing from the
  station heading when the station is static (`rdfStaticCompass`), else
  the DoA plot's angle "arr")
- Packets with their OWN covariance (`kp::Talker::cov` + `m`, wire TALKER
  fields 14 / 15 "m" / "re,im,...", `TalkerSpan::cov_m` / `cov`; 2026-10-16,
  the lora plugin's separation by code - see *LoRa*): `add_packet` takes R
  from it (Hermitian, trace-normalised) instead of `packet_cov` - it sets
  neither `want_blocks_` nor `want_wide_` (no stream kept for such packets:
  a VFO whose packets all come coded holds no 120 MB wide ring), the
  `Packet::coded` one is never marked `bad` by an overlap (an uncoded packet
  it overlaps on the same channel still is: that one holds both), and its
  talker runs MUSIC with ONE source (`Talker::coded`, like spatial ones).
  `PacketStats::coded` = how many came so (DF status `pk.coded`; the 📡 DF
  panel's line "N decoded, M with a bearing (all / k separated by code)").
  An older kraken_doa ignores the fields (split0 stops at 13): the stream
  path, as before
- ID separation added 2026-10-15 (packets, the channel always named):
  - `dig::RxContext::packet` (dig_common.hpp): packets for the lib plugins
    in receiver sample indexes, mapped by `Bridge::clock(rate)` (tetra,
    mpt1327)
  - UAT (`plugins/uat`, task 4 of the batch): every ADS-B message an
    aircraft / vehicle / beacon sends itself (address qualifier 0 / 1 / 4 /
    5) = a packet of its address (sync .. last parity bit, the whole band,
    avg_s 5, keep_s 10 min, its position at the packet's time when NACp >=
    8); TIS-B / ADS-R messages are sent BY a ground station - packets of
    "GS site N" (the TIS-B site ID), like its uplink frames (avg_s 20, keep_s
    30 min, the station's uplinked position) - never of the aircraft they
    describe. UI: aircraft kind ✈ like adsb's, ground stations kind `gs` 🗼
    (`rdfKind`: pl uat + tid "GS ..."; "Station / UAT ground station · slot
    / Frames", position columns, by name) - see *UAT*
  - FLARM / OGN (`plugins/flarm`, task 4): every packet an aircraft sends
    itself = a packet of its address ("FLR DD1234", "ICA C81A2B", "OGN
    3C5A21", "RND / ANO ..."), its first sync chip .. last data chip, on its
    channel (freq_hz = the burst's measured carrier, bw_hz 160 kHz - aircraft
    transmitting at once on different channels of the VFO keep their own
    bearings), avg_s 10, keep_s 1 h; an OGN packet with a relay count names
    nobody who sent it: no talker. FLARM's payload is encrypted (unpublished
    keys): ID + bearing only. UI kind `flarm` (✈, 🪂 paraglider / hang glider
    / parachute, 🚁, 🎈 by the label's aircraft type; "Aircraft / Reg ·
    altitude · type / Pkts", position columns, nearest first;
    `RDF_KIND_WORD` names it "aircraft" in "Every ..." / counts) - see
    *FLARM / OGN*
  - UI (kraken_doa.html): `RDF_PK_KIND` plugin -> kind (station 📻 aprs,
    sonde 🎈, site 🗼 tetra + mpt1327, navaid 🧭 ils, radar 📡 radar - list
    "Radar / PRF · pulse · scan / Pulses", by name; ship / aircraft /
    beacon / device as before), `RDF_PK_UNIT` (slot, frame, block, pulse ...),
    `RDF_POS_KINDS` (aircraft, ship, station, sonde: Dist / Δ pos columns,
    position check, "Plot on map" hint), list headings, `RDF_SORT_DEF`
    (stations / sondes nearest first, sites / navaids by name). The AIS
    base-station / aid-to-navigation icons only for ais talkers (an APRS
    point is no ⚓)
- Test 3 (scratchpad e2e3/: gen_air.py + t_air.py + cdp3.py): six
  synthetic aircraft (DF17 ident / position / velocity + DF11, random
  sample timing, some colliding) at compass 20..320 deg, 25-80 km, steered
  from the bearing of their encoded position onto a 5-element UCA (120 mm,
  1090 MHz, static station heading 0), 2.4 MHz VFO: every aircraft 0.0 deg
  off its true bearing (~9 packets averaged), the VFO bearing jumping;
  kraken_doa ~85-90 % of a core total. UI from captured messages: list,
  Every aircraft, one aircraft, ADS-B check 0.0 / +3.0 deg (bearings
  turned 3 deg)
