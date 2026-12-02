# Digital voice / data decoders (engine, protocol receivers, decoder tabs)

Moved verbatim from `kraken_doa_v2/CLAUDE.md` on 2026-10-24 (that file now keeps
only what every kraken_doa session needs, plus an index of these files). Not
loaded automatically. *Italic* topic names refer to the other files in this
folder (index: `README.md` here, or the table in `kraken_doa_v2/CLAUDE.md`);
"above" / "below" meant elsewhere in the old file.

**Digital voice/data decoders (one per VFO): engine `src/digital/`, decoders `plugins/`:**
- EVERY decoder is a plugin (out-of-process, see *Decoder plugins* below);
  kraken_doa contains no protocol code. Shipped: sik, remoteid, adsb (see
  *ADS-B*), uat (see *UAT*), flarm (see *FLARM / OGN*), lora (see *LoRa*); the
  29 others and their notes were removed 2026-12-02 (an example below may
  still name one)
- Which plugins run in Auto detect is the USER's choice: the "Auto detect"
  tick per plugin in the plugin list (⚙ Setup Settings → Decoders), all on by
  default. WS `PLUGIN_AUTO:id:0|1` -> `PluginRegistry::set_auto()` (bumps the
  registry generation, so decoders in AUTO rebuild their plugin set) and
  records the setting `AUTO_DETECT_OFF:id,id` (settings_store schema, before
  DECIMATORS; replayed through `set_auto_off()`); the plugin list's `auto`
  field is that state. `kp::Info::auto_detect` is deprecated and ignored
- `DigitalDecoder` (digital_decoder.hpp) hangs off a `DecimatorInstance`
  (`digital`, created on first use, `digital_mode` mirrors the mode). The
  decimation pass pushes the VFO's decimated samples (the beamformer output
  when beamforming ran for it, else the listened-to channel - the same stream
  FM audio gets) with `push()`; a worker thread ("digital-dec") per decoder
  drives the plugin processes, so the pipeline never waits. Queue capped at
  1 s (oldest dropped, `dropped` in the status). In FM/digital-only mode (DoA
  and beamforming off) only the VFOs heard (🔊) and the VFOs with a decoder are
  decimated, on one channel (`fm_only` in data_receiver.cpp)
- Modes (`dig::Mode`): OFF, AUTO, PLUGIN (+ plugin id). Wire / snapshot form
  `OFF`, `AUTO`, `PLUGIN:<id>`; `parse_mode_string()` maps the old protocol
  names (P25, DMR, TETRA, DSTAR, D-STAR, NXDN, MPT1327) to their plugins and
  renamed plugins to their new id (`renamed_plugin()`: `sfn` -> `dtv`,
  `ctcss` -> `analog_id`, `pocsag` -> `pagers`; the snapshot's `sfn.*`,
  `ctcss.*`, `pocsag.*` options too), so saved settings and old clients keep
  working
- `Engine` (digital_decoder.cpp): AFC mixer at the VFO rate -> one msresamp
  per distinct plugin `sample_rate` (shared by the plugins at that rate; a
  plugin declaring 0 gets the VFO's rate unresampled - `Runner::vfo_rate`,
  started `--serve --rate HZ`, restarted when the VFO's rate changes) ->
  each plugin process (`Runner`). AUTO runs one Runner per built plugin the
  user left in Auto detect (rebuilt when the registry generation changes)
  minus `manual_only` plugins (`kp::Info::manual_only`, ADS-B - the plugin
  list shows no Auto detect tick for them, `digAutoPlugins()` leaves them
  out) and those whose `min_vfo_rate` is more than 2x the VFO's rate
  (`auto_ids()`, `AUTO_MAX_RATE_SHORTFALL`: ADS-B's 2.4 MHz upsampled from a
  12.5 kHz VFO only burned CPU) - so AUTO starts its plugins with the first
  block (rate known) and rebuilds when the VFO's rate changes the set;
  detection = majority of `valid()` frames in a 4 s window. Only the "lead"
  plugin (the fixed one, or the detected one) gets VOICE_WANTED and has its
  audio / voice state / carrier offset used. AFC: plugin offset reports are
  averaged and applied at most every 300 ms, ignoring reports from the 300 ms
  after a correction (the pipe latency made an every-report integrator run
  away - TETRA drifted -5 kHz). With no correction (yet) the mixer is a
  plain copy (a sin/cos per sample cost ~5% of a core at 2.4 MHz) and its
  phase goes back to 0; idle, the correction decays to the VFO centre and
  lands on 0 below 0.5 Hz (until 2026-10-16 the phase of the last
  correction was kept for good: once a decoder that reports an offset -
  D-STAR, P25, ... - had run on a VFO, a later multichannel plugin there -
  lora, ism - got one antenna until kraken_doa restarted: a debug playback
  of lora-mesh-five after dstar-two-radios had no separation by code). A VFO
  retune (> 100 Hz) or mode change resets everything (RESET to the plugins,
  facts + map points cleared; `reset_pending_` is consumed by the worker)
- Station location for the plugins: `dig::set_station_location()` (called
  by `build_map_message` every second from `station_info.resolve()`; 0,0 =
  unknown) bumps a generation; each Runner sends wire STATION "lat,lon" (""
  = unknown) when it changes and after a (re)start -> `kp::Host::station()`
- Map points: wire MAP_POINT (id, lat, lon, label, kind, heading, altitude_m,
  speed_kmh, ttl_s, info - '\0'-separated text, "" = unknown; validated in
  `on_map_point`, ttl clamped 10 s..24 h) / MAP_REMOVE -> `Report::map_set /
  map_remove` (key plugin|id, max 2000 per decoder, expired by ttl).
  NaN marks unknown fields: test with `is_finite_value()`
  (utils/parse_num.hpp) - kraken_doa built with -Ofast until 2026-10-23,
  which folded `std::isfinite` to true (a `"h":nan` broke the page's
  JSON.parse; digi_test (-O2) didn't show that); its Makefile adds
  -fno-finite-math-only now, and is_finite_value is right under any flags
- `plugins/lib/` (libkrakendig.a) is shared code a plugin can use: `dig_common`
  (the RxContext / Report / Options interface mapped onto `kp::Host` by
  `dig::Bridge`; `FmFrontEnd` = 48 kHz Kaiser 6.5 kHz + discriminator in Hz;
  `RrcFrontEnd`), `dig_fec` (block codes by nearest codeword, RS GF(64)
  Berlekamp-Massey, soft Viterbi, CRCs), `dig_fsk4` (4FSK sync receiver). The
  voice codecs (`dig_vocoder`, `mbe_tables.hpp`, the codec check) were removed
  2026-12-02: no shipped decoder decodes voice
- Decoded voice, for a plugin that sends AUDIO (`kp::Host::audio`; none shipped does):
  `DemodulatorMode::DIGITAL`: the FM thread still runs the FM demodulator
  (as NBFM - `setDemodulatorMode` maps it) only because its output length
  clocks the audio stream; for every DIGITAL VFO heard (🔊) the samples are then
  replaced by `DigitalDecoder::pull_voice()` (silence when there is none) and
  squelch is skipped. `pull_voice` also marks the voice "wanted" for 0.5 s -
  the lead plugin gets VOICE_WANTED and decodes voice only then.
  `SET_DECIMATOR_DEMOD:id:DIGITAL` switches the VFO's decoder to AUTO if off.
  Voice FIFO (digital_decoder.cpp): 8 kHz plugin audio (AUDIO messages) ->
  slow AGC (tanh limited) -> 6x interpolation -> 48 kHz FIFO; playback starts
  at 250 ms buffered (frames arrive in bursts) or once the input stops for
  300 ms (a call's tail), re-prefills after an underrun
- Report (`dig_report.hpp`): facts table per plugin id (key, value, age),
  event log (400 entries, identical texts de-duplicated per window; events
  carry `src` = plugin id and `p` = its name, "" = the decoder itself).
  `MessageBuilders::build_digital_message()` pushes `{"digital":[...]}` on
  TOPIC_CTL at 4 Hz (only while a decoder is on), with only the events since
  the previous push; `DIGITAL_HISTORY:id` replies with the whole log,
  `DIGITAL_CLEAR:id` empties it. Status: `mode`, `detected` (plugin id),
  `detected_name`, `frames` {id: [4 s, total]}, `plugins` [{id, name, state
  running|starting|missing|not built|crashed|error, error, dropped, log}],
  `info` {id: facts}, `voice`, `opts`, `map_capable` (a running plugin
  declares `kp::Info::map`), `map_points`, `tables` (below; only in some
  pushes), `choices` (below; in every push, `{}` = none)
- Tables (`kp::Host::table_columns / table_row / table_remove / table_keep`,
  wire 25-27, 32; `table_detail`, wire TABLE_DETAIL 38): one per plugin in
  `Report` (headings + rows by key, max 1000, a row not updated for the
  table's keep time - 10 min, or what the plugin set with `table_keep`, 60 s
  .. 7 days - left out; `table_clear()` empties the rows on a retune / mode
  change, headings stay; a row's details - label / value pairs, <= 200 -
  live in its `TableRow::detail`, kept across row updates, dropped with the
  row, a detail for a missing row ignored). `status_json(.., tables)`:
  `"tables":{"<id>":{"cols":[..],"rows":[[key, age_s, cells..]],
  "det":{"<key>":[[label, value]..]}}}` -
  `build_digital_message` adds it at most once a second per VFO (+ every
  history reply); the page keeps the last tables in between
  (`digOnMessage`, same mode). UI `digTablesHtml(tab)` merges the plugin's
  table of every VFO in the tab with leading "VFO" / "MHz" columns (row key
  `vfo|plugin|key` = its map point) + the tab's incidents -> `#info-dec-table`
  above the facts / log (`#info-body-dec.has-table`; the panel grows to
  420 px the first time): header click sorts (numeric when both cells are
  numbers, empty cells last; per plugin in localStorage
  `kraken_dig_table_sort`), "Seen" column from the row age, a row whose
  `vfo|plugin|key` is a map point is clickable (`digTableRowClick`: opens
  the map, selects + centres the marker); one whose key is a talker of that
  VFO selects it in the 📡 DF panel; one whose key is a value of the
  run-time choices of one of the plugin's options (below; 2026-11-17, dab:
  an audio service's SId) selects that choice (`digRowChoice` /
  `digPickChoice`: the dropdown's `DIGITAL_OPT:<vfo>:<id>.<key>:<value>`,
  not sent when it is the value set; for a `voice` plugin also the tab's
  Listen - `digListenFor` - when the VFO isn't heard, so a listener just
  hears the new choice). The first that applies counts: map point, talker,
  choice (the map / talker rules as before; a plugin wanting a selectable
  row keeps that key out of its map points and talkers). A choice row:
  `tr.choice` (pointer, green VFO cell, tooltip "Listen to this
  (Programme: ...)" / "Select this (...)"), and `tr.sel` when its value is
  the option's value as the receiver last reported it (no optimistic
  mark; a second page follows the broadcast). A setting that is no row's
  key - dab's "" (first audio service) or a part of a name - marks no row:
  the page can't know which service it resolves to, and a wrong mark is
  worse than none; after a row click or a list pick it is a SId (the dab
  plugin marks the programme it decodes in a ▶ column of its own - a plain
  cell). Rows
  without choices (older receiver, data services) as before. Test:
  scratchpad rowclick/t_rowclick.py. A row with details gets a ▸
  toggle (`.dig-det-tog`, `digDetToggle` - stopPropagation, so the row's
  own click isn't fired; open rows in `digDetOpen`, this page only): the
  details render as a row of their own under it (`tr.dig-det`, a
  label / value table in `.dig-det-box` - sticky left, `100cqw` of the
  `.dig-table-wrap` container, so a table wider than the panel doesn't
  push them out of view)
- Options (`dig::Options`): verbose ("Show all messages" - "Log all"
  until 2026-11-19), log (the logging mode, 0 Off / 1 Log / 2 Log All,
  2026-11-19 - *decoder-log.md*; a new VFO / decoder starts at Off), map
  ("Plot on map", default OFF - the
  user ticks it in the decoder tab; persisted as `&m=1`;
  `DIGITAL_OPT:id:map:0|1` also asks for a full map push) + `plugin`
  {"<id>.<key>": value} - the plugins' declared options,
  sent to the plugin as OPTION key=value ("" = back to its default). An
  option declared `hidden` (plugin list `"hidden":true`, 2026-11-17 - dab's
  Programme) gets no control in `digVfoRowHtml` at any stage; it is still
  saved and set by `DIGITAL_OPT` (a table row click, `digRowChoice`).
  `DIGITAL_OPT:id:verbose|log|pos_s|map|<id>.<key>:value` (log: 0 / 1 / 2 or
  off / log / all; old keys dmr_slot / p25_nac map to dmr.slot / p25.nac).
  Persisted as the snapshot field `v=1&l=1&ps=10&dmr.slot=1` (values
  percent-encoded; the old `v/slot/nac/inv` form still loads; without `l` -
  stored by an older version - the VFO gets Log, or Log All where the old
  log types had `raw`). The Invert option (a conj before the mixer, for an
  I/Q-swapped source; no use with the KrakenSDR) was removed 2026-11-19:
  a stored `i=` / the old form's 4th field is ignored, `DIGITAL_OPT:id:invert`
  is refused, the plugins' `kp::Host::rf_inverted()` is always false; the
  plugins' own video options (`analogtv.invert`, `tempest.invert`: black /
  white) are a different thing and stay. Both go to the page in `digital_opts` (decimator
  info) and the status' `opts`; a page that finds no `log` there talks to
  an older receiver. **What the plugin gets as `verbose`**
  (`kp::Host::verbose()`, the OPTION verbose=0|1, `Engine::send_settings`):
  the VFO's verbose OR (log = Log All AND "Allow logging to disk" on,
  `dig::set_log_allowed`) - so Log All writes the repeated messages, and
  they are on screen then too. The host can't keep "verbose-only" reports
  apart from the others (the wire EVENT carries a de-duplication time and
  the text, nothing else; plugins just don't send them without verbose), so
  writing them without showing them would need a plugin-API change. Told
  that Log All would otherwise be the only way to see them, the user asked
  for the separate tick: "Yes add a seperate show all messages checkbox
  too" (2026-11-19). Raw frames (OPTION log_raw=1,
  W_RAW accepted) only under Log All with logging allowed. The panel shows a plugin's options while it is selected, or
  in AUTO once AUTO detected it. An option whose two choices are exactly
  "0" / "1" is an on / off button (`digVfoRowHtml`, `.dig-opt-tog`: "● Label:
  On" highlighted / "○ Label: Off", the choice's text without a trailing
  "(...)", the help + "click to turn on / off" as its tooltip; it sends
  DIGITAL_OPT with the other value and shows the echoed state) - dtv's Path
  separation, adsb's Array combining / Overlap separation (its Bit repair
  is a three-way list since v2.0), dme's DoA per beacon, cells' Cell
  information; other choice lists stay `<select>`s. The settings rows
  (`#info-dec-top`) are rebuilt only while no input / list in them has the
  focus or a mode list is open (`ddOpenSel` - wherever the focus is: the
  list's filter field is in body, not in the rows); a focused BUTTON doesn't hold
  the rebuild back (a clicked button keeps the focus - the on / off button
  showed its new state only after a click elsewhere) and gets the focus
  back afterwards (the same button by position). Test: scratchpad
  e2e/t_dtv_toggle.py clicks with real mouse events (`.click()` doesn't
  focus, so the first test missed it)
- Run-time choices (`kp::Host::option_choices`, wire OPTION_CHOICES 42,
  2026-11-16 - the dab plugin's Programme list): key + value / label pairs
  for one of the plugin's DECLARED options (others ignored). The engine
  (`on_option_choices`) checks them again - it is a child process's text and
  a DAB label is from the air: at most 100 pairs read, a value the page
  couldn't set (`DIGITAL_OPT`: > 100 bytes, a control character) or a
  repeated one dropped, a label's control characters made spaces and cut to
  80 bytes at a character boundary ("" = the value) - and `Report` keeps
  them per `"<id>.<key>"` (32 KB for all lists of a decoder; an empty list
  removes them). Run-time state only, never persisted: cleared by
  `clear_all()` (retune, mode change), for a plugin when its process
  (re)starts or crashes and when the runner set is rebuilt. Status:
  `"choices":{"<id>.<key>":[[value, label],..]}` in every push (the facts
  are too; a list is small), keyed like `opts.plugin`. Page: `digDynChoices`
  -> `digVfoRowHtml` draws such an option as a `<select class="dig-opt-dyn">`
  of them (also when the declaration is a text field; no on / off button),
  every value / label through `digEsc`; a set value that is none of them
  gets an entry of its own first (`[v, v || 'Default']`), so the list
  never silently shows its first choice. Without `choices` (older receiver,
  no list yet) the declared list / text field as before. The focus rule
  above keeps an open / focused list from being rebuilt; the next 4 Hz push
  after it loses the focus redraws it. An older page ignores the key; an
  older receiver ignores the message type (an unknown type has always been
  dropped by `on_message`'s `default:` - only a payload > 1 MB is a
  protocol error); an older plugin sends none. The AI assistant's
  `get_decoder` returns the status, `choices` included (its note says so)
- UI (kraken_doa.html, "Digital decoders" block): any number of VFOs decode
  at once. Each VFO card (Decimators box, `updateDecimatorList`) has a
  "Digital decoder" tick (`digToggle` -> `digOnMode`: DIGITAL_MODE with the
  VFO's last mode other than Off as decimator_info reported it (`digLastOn`,
  this page, dropped when the VFO goes), else the mode picked in this
  browser (`digWanted`, per VFO in localStorage), else AUTO. Before
  2026-11 it was only the latter two, so a mode set elsewhere - a debug
  playback's entry, a saved frequency, another page, the AI assistant -
  came back as AUTO after an untick / tick, and a manual-only decoder (dab,
  adsb ...) silently stopped) and a mode list
  (`digSetModeFor`: picking a decoder also switches it on) plus a state line
  (`digRenderCards`, also run at the end of updateDecimatorList, which
  rebuilds the cards). The mode lists (VFO card + the tab's Mode) are
  two-line dropdowns: a native `<select>` draws options on one line, and
  the then "SFN Separation (DVB-T/T2, ISDB-T, ATSC 1.0/3.0, DTMB, DAB)" ran past the
  card. The `<select>` stays as the hidden model (value, options from
  `digModeOptions`, its onchange) and `ddEnhance(sel)` puts a button
  (`.dd-btn`) after it + a pop-up list (`.dd-pop`, in body, zoomed like the
  sidebar when the button is in it); an option "Name (details)"
  (`ddSplit`) shows the name with the details on a smaller second line, in
  the button and the list. The plugins are listed in GROUPS (the user's
  request 2026-10-23; `digGroups`, also the saved-frequency editor's
  decoder list): one `<optgroup>` - a heading in the pop-up - per
  `kp::Info::category` (`--info` / plugin list `category`, case ignored),
  the shipped groups in a fixed order (Two-way radio, Aviation, Marine &
  distress, Paging & packet, ISM & IoT, Telemetry & tracking, Broadcast &
  cellular), other categories after them by name, none = Other last, each
  group by name; only plugins without one (built before categories) = the
  old single "Decoders" group. Code that sets `sel.value` calls `ddSync(sel)`
  (`digFillSelect` and the tab rebuild do); `digFillSelect` leaves the value
  alone while that list is open (`ddOpenSel`). Keyboard: arrows / Home /
  End / Enter / Escape / Tab; a press elsewhere, a scroll or a resize closes
  it. The pop-up has a filter field on top (`.dd-q`, the user's request
  2026-11-16; `ddFilter`): the query is split into words and an option stays
  when every word is a case-insensitive substring of its name + details,
  group, description (`title`) and plugin id (`data-k`); groups left empty
  hide, nothing left = a muted "No matching decoder" row; options are hidden
  in place, not rebuilt. With a fine pointer (`(pointer: fine)`) the field
  takes the focus at open; touch-only devices don't (it would raise the
  on-screen keyboard at every open) - tap the field, and a character typed
  while the button has the focus goes into it. Arrows / Enter work on the
  visible options (highlight: the current value while the query is empty,
  else the first visible option whose name or id starts with the query,
  else the first with every word in its name / details / id (`data-n`),
  else the first visible - "dm" is DMR, not D-STAR above it through its
  description); Space types a space (on the closed button it still
  opens); Home / End jump only while the field is empty; keys typed in the
  field stop at the capture handler, so no page shortcut sees them. Width
  and side (below / above the button) are fixed at open; one above is
  placed by its `bottom`, so it stays on the button as the filter shrinks
  it (`ddPlace`). A resize that changes only the height while the field has
  the focus (a phone's on-screen keyboard) re-fits the list instead of
  closing it. Tab labels and state lines use `digShort(name)` (without the
  "(details)"; the tab's tooltip has the whole name). Test (scratchpad
  e2e/t_dd_ui.py, headless Chromium, the real plugin list; the filter:
  t_dd_filter.py - headless Chromium reports `(pointer: none)`, so it
  overrides matchMedia for the fine-pointer run and uses touch emulation
  for the touch run). The bottom panel has one tab per decoder MODE
  (plugin), not per VFO: `infoTab` = `dig:<plugin>` (the AI tab is gone -
  the assistant has its own dock; Voice to Text is no tab here either - it
  has the panel to itself, *voice-to-text.md*)
  (`infoPanelOpen('dec:<vfo>')` still works: the tab that VFO is in,
  `digTabOfVfo`). A VFO is in tab P while it runs P fixed or Auto detect
  locked onto P (`digVfoPlugin`, `digTabVfos`). There is NO Auto detect tab:
  a VFO in AUTO appears in the tab of the decoder it detected (its mode list
  there says Auto detect), and in none while it is still searching (its VFO
  card shows "Searching…"). Tabs only for the decoders in use, a list
  for the rest (2026-11-18; the user accepted the recommendation to
  "tame the decoder tabs" - the strip had a tab for every installed
  decoder, 28 on the test build, in a sideways-scrolling strip - and
  asked for it "with a list for the inactive ones"):
  - **Which decoders get a tab** (`digTabsInUse`): a VFO runs it now
    (fixed, or Auto detect locked onto it), or it has something to show -
    events not hidden by Clear (live VFOs, VFOs since switched, removed
    VFOs' `digArchive`) or incident rows. Those a VFO runs first, then the
    rest, each group by name; the tabs' look, state dot and "· D0 D2" are
    as before.
  - **All decoders** (`#dec-all-btn`, "All decoders (28)" - the count of
    installed plugins) after the tabs opens a popover in the View
    popover's pattern (`decAllOpen` / `decAllClose` / `decAllPlace`): under
    or above its button (the panel is low on the page, so usually above),
    inside the window, not modal; closed by Esc (focus back to the
    button), a press outside, the button again, a pick, a scroll of what
    holds the button, a window resize, the panel closing or switching to
    Transcription (the closing ways are the shared `popDismiss` since
    2026-11-18 - *sidebar.md*, *View button and popover*; the placement
    stays its own: it fits the list's height). A press on a help-mode `?` is no press outside, and in
    help mode a tap on a row shows its tip instead of picking it. On top a
    filter box (`#dec-all-q`, a combobox; name or id, case-insensitive),
    focused when the list is opened with a mouse or the keyboard, not on
    touch (no on-screen keyboard popping up); then every installed
    decoder (`digPlugins`, plus a decoder in use this receiver lacks)
    under "In use" (the tabs' decoders, in their order) and "Not running"
    (by name): a row (`role="option"`) with the tabs' state dot, the short
    name, the VFOs running it, and a plugin problem - "Not built",
    "Error", "Out of date" (`built` / `error` / `stale`, as in Setup
    Settings → Decoders), "Not installed"; the row's `title` has the whole
    name, the id, the state, the reason and the plugin's description.
    Arrow keys move the highlight (`aria-activedescendant`), Enter picks,
    typing filters. While filtering the popover keeps the height it opened
    with, so the filter box does not move. On a phone it is as wide as the
    screen allows, rows 42 px.
  - **A picked decoder that is not in use** is a tab while it is the shown
    one (`digTabList` = the decoders in use + `digTabShown`, at the end, in
    the idle look), so the strip always shows where you are; it leaves the
    strip when another tab is picked. Nothing is stored for it beyond the
    selected tab in `kraken_info_panel` (a reload restores it as the
    shown tab; an id no longer installed falls back). Its body is the idle
    one: "Not running" + "Start on D0 D1 ..." (`digSetModeFor`). The same
    holds for a shown decoder whose VFO stops elsewhere (another page,
    the assistant): the panel never leaves a shown decoder by itself; but unticking a VFO's
    decoder here (`digToggle` off) moves the panel off a tab left with
    nothing in it, to the first decoder in use or the empty state.
  - **Nothing in use**: the strip shows only All decoders, `infoTab` is
    `'dig:'` and the body says "No decoder is running" ("Auto detect:
    searching · D0" while a VFO in Auto detect has found nothing) + a `?`;
    as soon as a decoder is in use the panel shows it (`digRenderAll`).
  - The strip (`#info-tab-list`) still scrolls sideways when many are in
    use; All decoders stays visible right of it, the ✕ after it.
  - Test: `test_dectabs.py` in the job's scratch directory (headless
    Chromium: the empty strip, the list against `digPlugins`, groups,
    filter by name and id, keys, Esc / outside / pick, help mode, an idle
    pick as a tab, a VFO switched on / off, data keeping a tab - the ADS-B
    debug playback -, `dec:0` and reloads, Transcription, 1700 / 1300 /
    560-px-high windows, a 400 px phone with touch).
  The panel follows a VFO whose mode is picked
  (`digSetModeFor` / `digToggle` -> `infoPanelOpen('dec:<id>')`). A tab
  (`infoRenderDecoder`) shows: a settings row per VFO in it
  (`digVfoRowHtml`: coloured VFO + MHz + state, mode, Listen - only for
  voice decoders, `kp::Info::voice` (no shipped one; `digHasVoice`:
  in AUTO the detected plugin, else any ticked one) -, the plugin's options -
  in AUTO those of the detected plugin -, then `digLogCtlHtml`: **Logging**
  (a select: Off / Log / Log All - the user's words, 2026-11-19, in place
  of the "Log all" tick; greyed while logging to disk is not allowed: Log /
  Log All disabled options, the select showing Off whatever is stored, a
  small Decoder Logging button beside it, the tooltip naming the stored
  mode), **Positions every [N] s** (2026-11-19, only for a decoder whose
  plugin reports positions - `kp::Info::map`, `digReportsPositions`; the
  per-VFO option `pos_s`, `DIGITAL_OPT:<vfo>:pos_s:N`, 1-3600, default 10:
  the decoder log keeps at most one position per object in that time -
  greyed while the VFO's Logging is Off or logging is not allowed;
  *decoder-log.md*) and **Show all messages** (the verbose tick, "Log all" until then;
  ticked and disabled while Log All is in effect, its tooltip saying why;
  the stored value comes back after), then Plot on map,
  bandwidth / plugin problems; an older receiver - no `log` in the options
  - gets the tick only), a decoder log problem (`digLogWarnHtml(ids)`,
  one line under the rows while logging is on and not writing / dropping /
  the disk is nearly full and one of the tab's VFOs logs, with a button to
  Setup Settings' Decoder Logging - *decoder-log.md*), the incident row (messages plugins), the
  tables (below), per VFO a status + facts block (`digFactsHtml(id, tab)`:
  only that plugin's facts / frames), the first
  plugin stderr, and ONE event log merged from every VFO (`digTabEvents`:
  events whose `src` is the plugin - from VFOs in it, VFOs since switched
  to another mode, and removed VFOs (`digArchive`, this page only, marked
  "D3†") - plus the decoder's own lines (no src) of the VFOs in the tab since
  their last "Decoder set to / on"; each line tagged with its VFO in the
  VFO's colour). Clear (`digClearTab`) hides the tab's lines up to now
  (`kraken_dig_cleared`) - the decoders keep their logs (another mode's tab
  still needs them) ⚙ Setup Settings → Decoders
  (a sidebar box, "🔐 Digital Decoders", until 2026-11-17 - *sidebar.md*,
  "Setup Settings dialog") shows the plugin list (`aiRenderPlugins` -> `#ai-plugins`:
  Auto detect tick, ↻ = `PLUGINS_RESCAN` after a manual copy + make; no
  export / import / rebuild in the web UI - plugins move as folders + `make`;
  a plugin is put on a VFO with the VFO card's decoder list; the
  heading shows the count, the Decoders tab a ⚠ count of plugins with an
  error / stale / unbuilt - `#set-tab-dec-n`)
  `DIGITAL_HISTORY:id` is asked once per VFO / mode. Demod "Digital" keeps the
  VFO's bandwidth (widened only below the decoder's need - it used to force
  NBFM's 16 kHz, too narrow for TETRA / AUTO)
- Bandwidth: each plugin's `min_vfo_rate` (12 kHz for the 4FSK ones, 24 kHz
  for TETRA; AUTO = the largest of the ticked set) - the panel warns and
  offers the narrowest wide-enough option
- Offline test harness: `tools/digi_test.cpp` (runs the plugins like a VFO,
  synchronously: waits for slow plugins instead of dropping, SYNC-drains at
  the end; .dis files are FM-modulated again; `--opt <id>.<key>=value`; run from
  kraken_doa_v2): `g++ -std=c++20 -O2 -Iinclude -isystem
  liquid-dsp/build-kraken/include tools/digi_test.cpp src/digital/*.cpp
  src/utils/process_posix.cpp src/utils/fs_compat.cpp src/ai_sandbox.cpp
  src/geo_address.cpp liquid-dsp/build-kraken/libliquid.a` (liquid built by `make` first - see
  *liquid-dsp*; the plugin processes are kproc's, `utils/process.hpp`)
