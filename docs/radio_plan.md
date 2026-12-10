# In-car radio: plan (E9)

Status: design only, 2026-12-10. Source: PLAN.md "Later: in-car radio" (owner request
2026-09-26) and docs/next_steps_brief.md E9. The milestone order puts the radio after
traffic ("do not start before traffic"). This plan is ready now, but when it starts is the
owner's call.

## 1. Goal and scope

A car radio with several stations whose music follows how and where the player drives.
Each station is a live internet stream or a music-service API. The owner's station is his
own AtriHord music page (music.ksfhost.de). Players bring their own compatible service:
endpoint and credentials go in settings. The game bundles and hosts no music.

| In | Out |
|---|---|
| Mood classifier in `rg_core` (engine-neutral, unit-tested) | Music bundled with or hosted for the game |
| Source interface with three kinds: live stream, AtriHord API, local folder | Spotify / Apple Music and similar DRM services (their SDKs forbid it) |
| Station list, power, volume, next station, skip, and an Auto (mood) toggle | DJ voice, adverts, news, traffic reports |
| Playback in the cabin: crossfade, ducking, outside-camera muffling | Beat-synced gameplay or visuals |
| Short now-playing HUD line, cockpit radio controls through DriverActions | Server-side changes to AtriHord (only needed if open question Q2 says so) |
| | Multiplayer-synced radio |

Rules that apply throughout. Logic lives in `rg_core` and the Godot adapter only plays
audio; a UE5 port must be able to reuse everything except playback. Game UI text stays a
few words. Credentials never appear in logs.

## 2. Mood model (`rg/radio_mood.h`, engine-neutral)

**Inputs.** All are already available per frame: speed; mean rear slip angle and the
peak tyre slip angle; yaw rate; lateral g (from the `chassis` telemetry); road class (G3);
urban/rural (G5); time of day and sun elevation (TimeWeather); weather (rain, fog);
throttle and brake; gear; drive mode. The classifier reads one plain
`RadioTelemetry` struct. The adapter fills it, and tests fill it from recorded CSVs.

**Features.** Each is a smoothed value with a time constant of several seconds:

| Feature | Definition | Smoothing |
|---|---|---|
| `speed_rel` | speed / the road class's typical speed (urban 50, rural 100, motorway 130 km/h) | 5 s EMA |
| `speed_abs` | km/h | 5 s EMA |
| `drift` | share of the last 20 s with rear slip > 10 deg and \|yaw\| > 0.3 rad/s, plus a count of corners linked within 4 s of each other | windowed |
| `aggression` | throttle-on fraction combined with peak lateral and longitudinal g | 10 s EMA |
| `urban` | the G5 flag, held for 30 s on change | dwell |
| `night` | sun elevation < -4 deg | none |
| `weather` | rain or fog on | none |
| `idle` | speed < 5 km/h for more than 20 s | none |

**Moods.** The first five are the owner's examples. The last three are additions.

| Mood | Rule (in priority order; the first match wins) |
|---|---|
| `drift` | drift share > 0.35 and at least 3 linked corners |
| `city_insane` | urban and `speed_rel` > 1.8 |
| `autobahn_flat_out` | motorway class and `speed_abs` > 220 |
| `night_cruise` | night, `speed_rel` < 1.1, `aggression` low |
| `city_normal` | urban, `speed_rel` <= 1.3 |
| `open_road` (added) | rural or motorway, moderate speed: the default cruising mood |
| `spirited` (added) | rural, high `aggression`, not drifting (a hard twisty road) |
| `parked` (added) | `idle` (garage, traffic jam, sightseeing) |

Rain and fog do not form a mood of their own. They shift `intensity` down and bias the
query toward calmer music (see section 3).

**Intensity** is a continuous value from 0 to 1, separate from the discrete mood. It is a
weighted mix of `speed_rel`, `aggression` and `drift`, smoothed with a 3 s rise and an 8 s
fall. Intensity steers choices inside a mood: energy or BPM band, loudness, and when to
skip early. It never switches the mood itself.

**Hysteresis and dwell.**
- A new mood candidate must hold for its entry time before it replaces the current mood:
  drift 6 s, city_insane 8 s, autobahn 10 s, the others 15 s.
- The current mood then lasts at least 45 s.
- Within a station, a mood change takes effect at the next track boundary. It only acts
  sooner when the old and new mood are far apart (parked to drift, say). In that case the
  track crossfades after at most 20 s.
- Short events such as one slide, a 3 s overtake or a tunnel never flip the music.

All thresholds live in `data/radio/mood.json` (`rg.radio_mood/1`, strict parse). Nothing
is hard-coded (owner rule: limits are config).

**Determinism and tests.** The radio is presentation only, so it needs no bit
determinism and no hashing. It must still be reproducible: it is a pure function of the
telemetry sequence and the config, and its clock comes from the input timestamps, never
the wall clock. The tests replay recorded telemetry CSVs (night drive, Autobahn run, drift
session, city at normal and at insane speed) and assert the mood timeline and the number
of switches.

## 3. Sources (`rg/radio_source.h`)

The plan uses this interface. `rg_core` owns the selection logic; the adapter owns I/O.

```
struct RadioStation { id, name, kind (Stream | AtriHord | Folder), mood_tags[], ... };
struct TrackRequest { station, mood, intensity, exclude_recent[] };
struct TrackChoice  { url_or_path, title, artist, duration_s?, start_offset_s, gain_db };
interface IRadioSource { pick(TrackRequest) -> TrackChoice | Pending | Unavailable; report_played(...); }
```

How a mood becomes music for each source kind:

| Kind | Can it follow the mood? | Mapping |
|---|---|---|
| Live stream (Icecast/Shoutcast MP3/OGG URL) | Not within a station: the broadcaster decides what plays. | Each station carries `mood_tags` (e.g. a lo-fi station tagged `night_cruise, parked`). In Auto mode the radio changes station when the mood changes, at the same dwell, with a crossfade. With Auto off, the player's station stays. Now-playing comes from ICY metadata. |
| AtriHord API (the owner's service) | Yes. | A `mood -> query` table in `data/radio/mood_queries.json`. Each entry holds a BPM band scaled by intensity, a style/genre list (Discogs styles from the genre pass) or a region of the genre map, an optional playlist id, and a loudness range. The client loads `/api/music/library` once, filters and picks locally, and streams `/api/media/file?root=..&path=..`. Per-song BPM (music_tempo.py) and LUFS (music_loudness.py) are measured server-side. Whether the library listing exposes them is unverified (Q2). Without them the table falls back to playlist ids per mood. |
| Local folder (optional, R-radio 5) | Yes, roughly. | The player maps subfolders to moods (`night/`, `fast/`, ...). The adapter can decode mp3, ogg and wav. Tags are not read. |

- **Settings.** A `radio.*` schema extension holds the station list (name, kind, URL,
  mood tags), volume, Auto on/off and the last station. Credentials (the AtriHord
  `X-API-Key`) are stored separately in `user://radio_credentials.cfg`, so they never sit
  in settings.json and never land in a log or crash report. The settings screen shows
  them as "set / not set" only. OS keychain storage is left for later.
- **Failure and offline.** Connect timeout 5 s. On failure the station is marked "offline"
  in the HUD and Auto moves to the next station that has matching tags. When no source
  works the radio goes silent with the label "No signal". Nothing blocks the frame or
  the physics thread. Retries back off (30 s, then 2 min, then 10 min). The AtriHord
  library response is cached on disk to speed up starts, but no audio is cached.
- **Played reports.** Calling `/api/music/played` is optional and off by default (Q5).

## 4. Playback architecture

| Piece | Where | Notes |
|---|---|---|
| Mood classifier, station logic, track selection, crossfade and duck *decisions* | `rg_core` `rg::Radio` | Ticked once per frame with telemetry. Emits commands: `Play(url, gain, fade_in)`, `FadeOut`, `SetGain`, `ShowNowPlaying`. |
| HTTP fetch, decoding, mixing | Godot adapter `radio_player.gd` | Two `AudioStreamPlayer`s for A/B crossfade. Streams: HTTP body in chunks into `AudioStreamMP3`/`AudioStreamOggVorbis` (Godot 4 has no native HTTP streaming player; the adapter buffers ~3 s ahead through `HTTPClient` and feeds a generator; see Q3). API tracks: download the whole file to memory (typically 3-10 MB), then play. |
| Binding | `godot_ext/src/rg_radio.*` | Converts Variants only. |

- **Crossfade.** 2.5 s equal-power for track and station changes. A live stream fades in
  once its buffer holds 1.5 s.
- **Ducking.** The radio drops 4-6 dB while the engine is above 80 % load at high rpm (the
  driver hears the engine) and while the horn sounds, with 200 ms attack and 1.5 s
  release. It also drops for any future voice or navigation prompt. These are config
  values. The radio never ducks the engine.
- **Cabin acoustics.** The radio is an interior source.
  - Inside the cabin (cockpit or driver-eye camera): direct, with a mild speaker EQ
    (high-pass 80 Hz, gentle top shelf). Gain is master × radio volume × the player's
    radio knob.
  - Outside cameras (chase, drone, on foot): the existing `rg::CabinAcoustics` gains for
    the fitted interior (shell open or closed) attenuate it, plus a 600-900 Hz low-pass,
    so it sounds like music heard from outside a car. With roof or windows open, more of
    it gets out.
  - On foot, it attenuates with distance from the car.
  - Spatial Sound (Atmos): the radio uses the normal stereo bed, not objects. That is
    enough for v1.
- **Cockpit controls.** New DriverActions ids: `radio_power`, `radio_next_station`,
  `radio_prev_station`, `radio_skip` (API and folder sources only), `radio_volume`
  (a Set level), and `radio_auto` (toggles mood following). They come from the keyboard
  defaults (a free key cluster), the pad (none by default) and `CockpitMouse` on the
  existing `radio` channel knob, which stops being purely cosmetic.
- **HUD.** One line that appears for 4 s after a change, then hides: `FM 2 · Artist – Title`
  or `AUTO · NIGHT`. Cockpit screens can show the same text later.
- **Pause and menus.** The radio keeps playing in the pause menu at −10 dB. It stops on
  quitting to the main menu.

## 5. Licensing, attribution, privacy

- The game ships no streams and no station list beyond empty defaults. Players add the
  URLs. Rights to the streams stay with the player and the broadcaster, and the credits
  screen says so in one line.
- Now-playing shows the station name and the stream's ICY title as published. Nothing
  is recorded, re-broadcast or cached to disk.
- The owner's AtriHord station needs his own credentials. A shipped build contains no
  key.
- Privacy:
  - Logs record "radio: station 3 connected / failed (timeout)". They never record URLs
    with query strings, keys or `Remote-User` headers.
  - API keys are redacted in the settings export.
  - Played reports are off by default.

## 6. Increments

| Inc | What | Done when | Test | Model |
|---|---|---|---|---|
| R-radio 0 | Architecture review of this plan plus the `rg::Radio` / `IRadioSource` headers (no logic) | Owner answers Q1-Q6; headers compile | build only | Opus |
| R-radio 1 | Mood classifier, `mood.json`, telemetry recorder CSV | All 8 moods are reached on recorded drives; short events do not switch | `rg_unit_tests [radio_mood]`: replays 5 recorded CSVs and checks the mood timeline and switch count; sabotage with dwell 0 must fail | Sonnet |
| R-radio 2 | Station model, settings schema, credentials file, `FakeSource` (in-memory tracks with tags and BPM) | Selection honours mood, intensity, recent-track exclusion and fallback | `[radio]` unit tests with `FakeSource`: crossfade/duck command sequence, offline fallback, no key in any log line | Sonnet |
| R-radio 3 | Godot playback: live stream (buffered HTTP), crossfade, ducking, cabin and outside-camera filter, HUD line, DriverActions radio ids | A real Icecast test stream plays in the cockpit, changes station in Auto, and muffles in chase cam | headless `radio_player_test.gd` against a local fake HTTP server (WAV/OGG served from the test dir; no internet in CI); manual drive check | Sonnet |
| R-radio 4 | AtriHord source: library fetch and cache, mood query table, file streaming, optional played report | The owner's library follows night/Autobahn/drift drives | unit: query selection on a recorded library JSON fixture (redacted); live check by the owner | Sonnet (Opus review of the auth path) |
| R-radio 5 | Local-folder source | Subfolders map to moods | unit with a temp folder of short OGGs | Haiku |
| R-radio 6 | Settings UI for stations (add/edit/test connection), credits line | A player adds a stream without editing files | `settings` GUI test | Haiku |

Each increment adds its CLAUDE.md map line. Its rationale goes to the vault (one RACE
ticket for the mood model and one for sources and credentials).

## 7. Open questions for the owner (asked once)

1. **Start time.** Keep "not before traffic", or allow R-radio 1-2 (pure `rg_core`, no
   audio) earlier as filler work? *Recommended: allow R-radio 1-2 earlier; playback waits
   for traffic.*
2. **AtriHord API for the game.** The library listing may not carry per-song BPM, LUFS or
   styles, even though the server measures them. Expose them in `/api/music/library`, or
   add a small `/api/music/radio/pick?mood=..`? *Recommended: expose the measured fields
   in the library (read-only, cheap); do the picking client-side so any compatible
   service works the same way.*
3. **Auth path.** Does an `X-API-Key` request pass Authelia forward auth on
   music.ksfhost.de, or does the game need a dedicated bypass route? *Recommended: allow
   `X-API-Key` for `/api/music/*` and `/api/media/file` only.*
4. **Stream decoding.** Accept Godot-side buffered decoding (MP3/OGG only; AAC/HLS streams
   unsupported), or add a native decoder (e.g. miniaudio, which physics_sim already uses
   in its tools) for AAC/HLS? *Recommended: Godot-side for v1; native decoder only if
   wanted stations need AAC.*
5. **Played reports.** Should the game report plays to AtriHord (listening history,
   radios)? *Recommended: off by default, a single setting.*
6. **Auto default and override.** Is Auto (mood following) on by default, and does a
   manual station pick turn it off until re-enabled? *Recommended: Auto on by default; a
   manual pick pauses Auto for that drive.*

## Owner decisions (2026-12-10)

| Question | Decision |
|---|---|
| Start before traffic | Yes: build the whole feature now. |
| Track information | Our choice; custom AtriHord endpoints are allowed. |
| Login (X-API-Key past Authelia) | Yes. |
| Internet radio | Out for now (no live-stream source). |
| Play reports | Never tell the server what was played. |
| Stations | "Auto" plus selectable invented station names, each bound to a mood or a playlist. Switchable while driving. |
| Source | Chosen in the settings screen only (local folder or music service), never while driving. |

## As built (2026-12-10)

What exists, where it differs from the plan above, and how it is checked. The decisions table above wins over the plan.

**Code.** `rg_core`: `rg/radio_mood.h` (classifier, strict `data/radio/mood.json`, `rg.radio_mood/1`; priority order is data and puts `parked` first - an idle car is parked whatever the sun says), `rg/radio_library.h` (`RadioLibrary`, `IRadioSource`/`RadioLibrarySource`, the service library parser, the folder scan, `data/radio/mood_queries.json` `rg.radio_queries/1`, `pick_track`, credentials parse and `radio_log_safe`), `rg/radio.h` (`rg::Radio`: stations, crossfade / far-mood / duck decisions, HUD text, `RadioMix` for the cabin or outside camera; `data/radio/stations.json` `rg.radio_stations/1`). Godot: `godot_ext/src/rg_radio.*` (conversion only), `game/scripts/radio_player.gd` (fetch, decode mp3/ogg/wav, two players, audio bus `Radio` with high-/low-pass), wiring in `main.gd` and `cockpit_controls.gd`, `input_map.gd consume_radio`.

**Stations.** Index 0 is "Auto" (follows the mood); the rest are invented names in `stations.json`, each bound to ONE mood (at a fixed intensity) or ONE playlist / folder name. Next / previous / Auto toggle / skip / volume are driving controls (keys Period, Slash, Semicolon, Apostrophe, Backslash, Equal, Minus; no pad default, every pad button is taken in drive mode). The Ventura GT cockpit: preset buttons = stations 1-5 (they also switch the radio on), the volume knob (0-10), the tuning knob steps the stations.

**Source.** `radio.source` = off | folder | service, plus `radio.folder`, `radio.service_url`, all `applies_live = false`: read when a world loads, not changeable while driving. The key is NOT a setting: `radio_credentials.cfg` (`api_key=...`) in the user folder; the settings screen shows only "set / not set"; every radio log line goes through `radio_log_safe` (key, query strings, X-API-Key text removed). Nothing is ever reported to the service (no `/api/music/played`).

**Service contract (generic).** `GET <base>/api/music/library` with header `X-API-Key`: JSON with `fields` + `songs` rows (title, artist, duration, root, path, genre, gain, level, bpm, cat) and `playlists` / `channels` / `mine` lists of row indices; audio `GET <base>/api/media/file?root=..&path=..`. AtriHord already answers this (bpm, LUFS level, gain and genre are in the library listing), so no new endpoint was needed: Q2 is settled by what exists. A compatible service only has to give these two routes.

**Auth path.** `media-dl.ksfhost.de` lets `X-API-Key` requests past Authelia (probe with an invalid key answers 401 from the backend). `music.ksfhost.de` answered the same probe with a 302 to Authelia on 2026-12-10, i.e. the deployed Caddy block for that host has no API-key branch (the repo copy `ksf-sso/Caddyfile.merged` does). Use `https://media-dl.ksfhost.de` as the service URL (same app) or deploy the `music.ksfhost.de` block as in `ksf-sso/music-host-rollout.md` section 3.

**Mood inputs that do not exist yet.** The road class and the urban flag (G3 / G5) are not fed by the game, so the adapter derives them from the OSM speed limit (`radio_road_from_speed_limit`: <= 60 km/h urban, >= 110 or unrestricted motorway, thresholds in `mood.json`). Replace the call with the real flags when they exist.

**Tests.** `rg_unit_tests "[radio]"` (synthetic drives, FakeSource, mix, credentials, sabotage sections S1-S5, see the header of `tests/unit/test_radio.cpp`). Not covered: real audio output, decoding on the GPU-less CI, a recorded drive CSV (the parser exists; only synthetic drives are checked in).

## Live settings, settings tabs, station logo (2026-12-11)

- **Live source (owner: "a world reload should not be necessary for music settings").** `radio.source` / `radio.folder` /
  `radio.service_url` are `applies_live`. main.gd `_apply_setting` calls `_configure_radio()` while a world runs: the player stops,
  `RgRadio.set_source_*` rebuilds the source (folder scan on a worker thread, library fetch by HTTPRequest) and
  `rg::Radio::source_replaced()` forgets the running track so a new one starts on the current station. The credentials file is
  polled twice a second while the service is the source and reloads it when its key changed. The rule "chosen in settings, never
  while driving" is unchanged (the settings screen is reachable only from the menus / pause). Test `radio_service_test.gd`
  (fake service `tools/radio_fake_service.py`: service -> folder -> off in one process) and `[radio][live]`.
- **Settings tabs.** `data/settings/settings_tabs.json` (rg.settings_tabs/1) maps the schema's section titles to tabs Video
  (Graphics, Camera, Level of detail), Audio, Radio, Gameplay (Difficulty), World (Map data, Network), Controls (the Controls...
  button); a section no tab lists falls into `fallback_tab`. `shell_ui.gd _build_settings` draws a word tab bar (UiWordTabs, as
  the telemetry overlay); LB / RB or PageUp / PageDown step the tab; keys unchanged. Screenshots `--settings-tab-shots <dir>`.
- **Station / mood logo.** `rg::Radio::logo_id()/logo_alpha(now)`: the logo of the station, under Auto of the current mood
  (`stations.json` `logo`, `mood_logos`), shown `logo.hold_s` (3 s) after the LAST station or Auto-mood change (each change restarts
  it), then a `fade_s` fade; hidden while the radio is off. Place and size are data (`logo` block: left_px, size_px, center_y at
  720p). `game/scripts/radio_logo.gd` only draws generated vector art (glyph per id in `data/radio/logos.json`, theme roles);
  contact sheet `radio_logo_shots.gd`. Tests `[radio][logo]`.

## Failing tracks, formats, audibility (2026-12-11, owner: "titles flash by, nothing plays")

- Causes found in the code: (1) the player decodes mp3 / ogg / wav only, but the service library lists every file (the AtriHord
  library holds downloads, often m4a / opus / flac): each pick failed, was retried at once and its title was shown at the pick, so
  titles flashed with no sound; (2) `AudioStreamMP3` accepts ANY bytes, so a login page or a broken file "played" and finished at
  once, and the core then asked for the next track (a skip storm); (3) no reason was ever shown.
- Fixes: the service library is filtered to `formats` (data/radio/stations.json, default mp3 / ogg / wav; a library with nothing
  playable shows "Radio: mp3/ogg/wav only"); an HTML / JSON body is "key rejected", an MP3 with no length is a format failure, a stream
  that ends within 1.5 s is "no audio"; a failure waits `retry_gap_s` (1.5 s), the third in a row gives up with the reason as a HUD hint
  (fetch failed / key rejected / format / no audio) and the existing 30 / 120 / 600 s back-off; the title is shown when the track
  really starts (`RadioCommand::now_playing`), not when it is picked; one `RG_RADIO track ok|failed ...` console line per attempt
  (reason, http status, bytes, format; never the key or a query).
- Not solved: m4a / opus / flac cannot be played (Godot has no decoder). If the owner's library is mostly those, the radio needs a
  transcoding endpoint on the service (or mp3 / ogg copies) - a server task.
- Tests: `[radio][failure]` (gap, give-up hint, formats), `radio_audible_test.gd` (ffmpeg-made mp3 / ogg / m4a / flac / opus / junk mp3
  through a folder and through `tools/radio_fake_service.py` serving real files, Radio bus peak meter above silence; `--expect=gate`:
  login page instead of audio -> "key rejected" after 3 tries, silent).

### Opus (2026-12-11, after the format probe)

The owner's AtriHord library (media-dl.ksfhost.de, probed read-only) is ~95 % Ogg Opus (.opus 3208, .mka 1085 = remuxed Ogg served as
audio/ogg, 22 of 25 sampled Opus and 3 AAC; .m4a 240 = AAC; 1 wav; no mp3/ogg). Godot 4.7.2 cannot decode Opus, so the game now does:
- `rg::OpusStream` (core/include/rg/opus_stream.h; libopus 1.5.2 + libogg 1.3.5, static, pinned FetchContent, SIMD intrinsics off for
  clang-cl; BSD-3-Clause, data/credits.json `libopus_libogg`): the compressed file (a few MB) is kept and decoded on demand in small reads
  - 48 kHz stereo float, pre-skip and end trim exact, output gain applied. Streaming was chosen over a full decode into an
  AudioStreamWAV: a 3-minute stereo track would be ~35 MB (float PCM 70 MB) of resident memory per player, two players overlap while
  crossfading, and decoding is ~1 ms per 0.5 s so the main thread can feed it.
- `RgOpusDecoder` (godot_ext) + `radio_player.gd`: the Opus track plays through an `AudioStreamGenerator` (0.5 s buffer) fed each frame
  from the decoder; the track ends when the decoder is done and the generator buffer drained.
- `rg::sniff_audio_format` picks the decoder from the leading bytes (a service `.mka` is Ogg Opus), also detects login pages (HTML / JSON).
  AAC (.m4a and the few AAC `.mka`) is not played: .m4a is dropped at pick time (`formats` in stations.json: mp3 ogg wav opus mka), an AAC
  `.mka` fails once with "format" and the back-off applies. Server-side transcoding (option B) is not built.
- Tests: `[opus]` (tests/data/radio fixtures: exact length, waveform alignment to the source sine, bit-identical for any read size,
  speed, refusals, sniffing; recorded sabotage: pre-skip off -> waveform check fails), `radio_audible_test.gd` with real Opus
  (`.opus` folder, fake service serving .opus/.mka/.m4a, `--wait` = moves on to the next track after one ends).

### Loudness levelling (2026-12-11, owner: "adjust for LUFS, standardize with cap at -6 ... unless that loses precision")

- Law (`rg/loudness.h`, numbers in data/radio/mood_queries.json: `target_lufs` -6, `peak_ceiling_dbfs` 0): per-track
  `gain_db = min(target - LUFS, ceiling - peak_dbfs)`. Attenuation is always allowed (float pipeline); a boost stops where the peak
  reaches 0 dBFS. Applied as the track's own gain before the crossfade, duck and cabin mix, which stay relative.
- Source: the service's `level` pair in the library JSON ([LUFS, ceiling LUFS]; the ceiling is where the true peak meets 0 dBTP, rounded
  safe) - used at pick time. The service's own `gain` (it levels to its own target) is ignored. Without a measurement the game measures
  the decoded PCM itself (`rg::LoudnessMeter`, BS.1770-4: K-weighting derived for any rate, 400 ms / 75 % blocks, -70 LUFS absolute and -10 LU
  relative gates, plus the sample peak) on a worker thread (`RgLoudness`; 3 minutes of Opus ~0.1 s) and starts the track when it is done;
  cached per path + mtime (folder) or ref + size (service) in `user://radio_loudness_cache.json`. Never a guessed gain.
- Limit: only Opus and 16-bit WAV can be measured in the game (Godot gives no PCM for its mp3 / ogg-vorbis decoders). Such a folder track
  plays at unity gain until a measurement exists (service tracks always have one). A measurement for them would need a decoder in the core
  (e.g. dr_mp3 / stb_vorbis) - not built.
- Tests: `[loudness]` - BS.1770 references (1 kHz -20 dBFS = -23.0 LUFS mono / -20.0 stereo, also at 44.1 and 96 kHz, EBU -23 / -23.0,
  gating, silence, peak), the gain law (attenuation, boost with room, cap case, custom ceiling, NaN), the shipped table and a service row;
  recorded sabotages: peak cap removed (cap case fails), K-weighting skipped (reference cases fail).

### Road class from the OSM highway tier (2026-12-11)

Owner: >220 km/h on an OSM trunk never reached AUTOBAHN (road class came from the speed limit only). The matched way's tier is reachable
without a geo2map change: `g2m::RoadSegment::rank` (track 0 ... unclassified 4, tertiary 5, secondary 6, primary 7, trunk 8, motorway 9;
links share the parent's tier). `Session` looks it up once per matched way (`FrameSnapshot::road_highway_rank`, -1 = none),
`get_vehicle_speed_limit` gains `highway_rank` and `highway` (the class name of the tier). `rg::radio_road_from_osm`: tier >=
`motorway_rank_min` (8, data/radio/mood.json) -> Motorway whatever the limit; else a numeric limit <= 60 -> Urban; a local street (tier <=
`local_rank_max` 4) with no numeric limit -> Urban; else Rural; no tier known -> the old speed-limit rule. "Inside a built-up area" is not
known to the game, so a residential-class street with a >60 limit counts as Rural. Test `[road_class]` (sabotage: tier test removed).

### Inside / outside mix, car speakers (2026-12-11)

- "Outside sounds the same as inside": measured headless (`radio_mix_test.gd`, white noise on the Radio bus, spectrum analyzer, camera
  cockpit vs chase): the mix WAS applied (800 Hz low-pass and -14 dB outside, the right bus, the right rig names) but Godot's filter
  effects default to 6 dB per octave, so music above 2 kHz lost only ~35 dB in total and the mid band hardly changed. The low-pass is
  now 24 dB per octave (>80 dB above 2 kHz, ~22 dB at 100-500 Hz incl. the fader), the high-pass 12 dB; the test pins > 60 dB.
- The inside filter now belongs to the car: `data/vehicles/car_speakers.json` (rg.car_speakers/1, [AS] values per catalog id: highpass_hz,
  lowpass_hz, gain_db; a preset uses its base car; a car without an entry is flat; hypercar 45 Hz / full range, saloons 90 Hz / 14 kHz, small
  hatchback 150 Hz / 9 kHz, the Runabout 250 Hz / 5 kHz / -3 dB). `Garage::prepare_drive().speakers` -> `RgGarage.prepare_drive()["speakers"]`
  -> `radio_player.speakers`. The old global `inside_highpass_hz` of stations.json is gone. Setting `audio.radio_car_speakers` (Audio, default
  on, "Car speaker sound") switches the inside filter off; the outside muffling stays. Tests `[car_speakers]`, `G4` (preset resolution,
  sabotage: preset looked up by its own id), `[radio]` mix section.

## Mood classifier fixes from the drive log (2026-12-10)

Owner's `radio_mood_log.csv` showed: the road match flickering (unknown / a track beside a trunk), a 30 s urban latch, candidates that never reached their entry time, a drift rule that needed share AND linked slides, and no fast mood outside town. Now (all data in `data/radio/mood.json`): an unknown road keeps the last class for `road_hold_s` (5 s); a changed class / urban flag must persist `road_debounce_s` (2 s) / `urban_hold_s` (3 s), leaving a motorway above `road_fast_kph` (120) needs `road_fast_debounce_s` (8 s); a mood commits on accumulated evidence (gains dt while its rule holds, loses `evidence_leak` x dt otherwise, commits at `entry_s`), the held mood keeps the slot only while its own rule holds; drift = share > `drift_share_min` OR linked >= `drift_linked_min`; spirited also at speed_rel > `rural_insane_speed_rel` (2.0) outside town. Tests `[mood_log]` (each with a sabotage K1-K4).
