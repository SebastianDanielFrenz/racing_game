# Controls (R5b)

The control configuration menu and the input model under it (PLAN.md R5b, owner request 2026-10-06,
brief `out/brief_controls_menu.md`). Logic lives in `rg_core` (`rg::Controls`, `rg::BindingCapture`,
`rg::AxisCalibrator`); `RgControls` (GDExtension) converts Variants; `input_map.gd` gathers raw device
state and publishes action values; `controls_ui.gd` is the screen. No Godot type in `rg_core`.

## Where it is

Main menu / pause -> Settings -> "Controls...". The pause menu has a "controls" entry as well. The screen
lists every known device (connected ones first, then remembered ones as "not connected"); the selected
device shows its action rows grouped by section (Driving, Camera, On foot, Menus, Global), a live monitor
(raw axes/buttons/keys and what the game receives), conflict notes ("Also used by: ...") and the fixed
keys that cannot be rebound (`data/controls/fixed_keys.json`).

Per row: bind (click, then press the input), add a second binding, clear, reset the action. Per analogue
binding: deadzone, saturation, curve, sensitivity, invert, calibrate (move through the whole travel) and
"combine as pedals" (one axis becomes throttle and brake with opposite halves). Per device: reset all
(two presses, armed for 4 s).

Capture rules: inputs held at the start are ignored; Esc cancels; on a pad B cancels on a short press and
binds on a hold of 0.8 s; an axis binds after moving more than 0.6 from its resting value, the direction
choosing the half; a pedal resting at +-1 is bound calibrated (rest -> opposite end).

## Data

- `data/controls/actions.json` (`rg.control_actions/1`): the one action schema, 52 actions. Fields: `id`,
  `label`, `group` (driving/camera/on_foot/menus/global), `kind` (`button` | `axis`), `mode`
  (`held` | `edge`, buttons), `range` (`signed` | `unit` | `delta`, axes), `negative_label`/
  `positive_label`, `help`, `modes` (the player modes the action is live in; two bindings of one
  device conflict only when their actions' modes overlap). Strictly validated; a bad file refuses to
  start the controls layer.
- `data/controls/defaults/{keyboard,mouse,gamepad}.json` (`rg.control_profile/1`): the built-in default per
  device class. The keyboard and pad defaults equal the bindings the game had before R5b (frozen in
  `test_controls.cpp`) plus the B7 pad additions below, so nothing changes for a player who never opens the screen. A Generic pad (unknown SDL mapping) has no
  default and does nothing until the player binds it.
- `data/controls/fixed_keys.json` (`rg.fixed_keys/1`): description of the keys handled directly in scripts.
  Kept in step by hand.
- `<user dir>/controls.json` (`rg.controls/1`): the player's profiles, **overrides only** (action -> list of
  bindings, an empty list = cleared). Missing file -> defaults. A syntax error, wrong structure or unknown
  version -> defaults, the bad file is kept as `controls.json.bak`; an entry that does not validate is
  dropped and reported, the rest loads. Saved when the screen is left and on window close.

Nitrous (S1): the action `toggle_nitrous` (driving group, edge) toggles the plain 0/1 control channel `nitrous_arm`; default pad Y, key N. A car without a nitrous kit ignores it.

Assists (physics_sim assist unit): the action `traction_control` (key F4) steps the requested traction-control mode through the modes the car's assist unit offers (Off, On, Relaxed, Sport, Drift; a car without a unit offers Off and On; a mode the car does not offer is never selected - `rg::next_traction_mode`). The action `toggle_aero` (key H) toggles `assist.aero_control`, the rear-wing automation of a Racing unit; a car without it ignores the key. Neither channel has a game-side default: they start at the car's own (the hypercars carry the Racing unit: TC On, aero automation on).

Launch control (physics_sim assists I4/I7b): the action `toggle_launch_control` (key L) flips the `assist.launch_control` channel from its CURRENT value (`rg::toggled_launch_control`; a car without launch control ignores it). A drive-mode change also writes the mode's defaults into `assist.traction_control` and `assist.launch_control` itself (assists I7c; car_hyper_n2o: launch control on in SPORT, off in ECO and NORMAL), and the Session adopts those writes after the tick (`rg/channel_mirror.h`), so the HUD lamps follow without a key press and a key press made meanwhile wins.

ABS and ESC (assists I5 part 2 / I6, 2026-10-18): the action `toggle_abs` (key F2) flips `assist.abs` from its current value (`rg::toggled_abs`) and `cycle_esc` (key F3) steps `assist.esc` through the ESC modes the unit offers (Off, On, Sport; `rg::next_esc_mode`). Holding: `toggle_abs` carries `"hold_s": 0.6` in actions.json (a generic per-action option for buttons, any binding, keyboard or pad): the key must stay down 0.6 s, a tap does nothing, one hold toggles once however long it is held (`DriverActions::set_hold_requirement`, timed in `advance`). A car without the block (1970s and older cars have neither, the 1990s ones ABS only) ignores the key; no pad default exists (every free paddle button is taken). The dash/HUD lamps read the channel state, so a switched-off ABS shows `ABS OFF` and ESC shows `ESC OFF` / `ESC ON` / `ESC SPORT`.

Electric mode and B (owner request 2026-10-21): the drive-mode part of a hybrid conversion (`data/electronics/drive_modes_hybrid.json`, modes eco / normal / sport / racing / electric) offers drive mode 4, ELECTRIC (`kDriveModeElectric`): combustion engine off and disconnected, traction motors only, the pedal scaled linearly (no ECO bend), a pack at or below `low_soc` leaves it for the part's default mode. The `drive_mode` cycle reaches it like any offered mode; the action `electric_mode` (label "Electric (E) mode on / off", key U, no pad default) switches it on and, pressed again, returns to the drive mode that was requested before (`DriverActions::electric_return_mode_`; Normal when there was none), and does nothing on a car whose part does not offer it. It writes only `assist.drive_mode`. B is physics_sim's one-pedal regeneration position of the EV selector (docs/electric_drive.md "B mode"): pedal 0 is full regeneration, pedal 1 full drive power, the car stops itself below the regeneration fade. Pure EVs and a hybrid in Electric mode have it. The shift keys step it: shift up from D forwards the shift counter and physics selects B, shift down from B returns to D (`rg::selector_shift`: no `gear_request` is written for that step, `kGearRequestB` = 98 exists for scripts), the gear display shows `B`, a hybrid in Electric mode shows `E` in D. The HUD readout adds a B line (regeneration capacity, drive capacity, the pedal position that coasts) from the physics snapshot (`b_mode_*` fields of `RgSimulation.get_vehicle_powertrain`).

Drive modes (physics_sim assists I7): the action `drive_mode` (key M, pad button 17) cycles the requested drive mode ECO, NORMAL, SPORT through the modes the car's `drive_modes` part offers (`rg::next_drive_mode`; a mode the car does not offer is never selected, and on a car without the part the key does nothing). Only car_hyper_n2o carries the part (ECO / NORMAL / SPORT, default NORMAL). The game writes only the `assist.drive_mode` channel: physics_sim sets the traction-control request of the new mode itself (ECO and NORMAL On, SPORT Relaxed) and gates launch control and the N2O arm to SPORT, so the game never writes `assist.traction_control` on a mode change; F4 still takes over TC afterwards. The running mode is shown by a theme colour (ECO blue, NORMAL gray, SPORT orange; `game/scripts/drive_mode_theme.gd`) on the tach gauge, the hypercar cluster and the HUD readout, with the mode name bottom right under the tach dial. A launch-control lamp (`LC`) follows the snapshot's `launch_phase` (off, on, armed, launching). The `assist.launch_control` switch is the action `toggle_launch_control` (key L, pad button 18; B7 added the pad button).

## Gamepad coverage (B7, 2026-10-14)

Every keyboard default now has a pad default except the list below. B7 had no chords (since 2026-12-10 a pad button binding can carry a `modifier`, see "Pad chords" below), so B7 used only buttons that no other action uses in the same mode. Two shared buttons are
shared only across modes that never overlap: D-pad right (14: `cycle_drone_target`, drone follow) and
L3 (7: `cam_fast`, free cam / on foot). A press in another mode is consumed and ignored by `main.gd`.

| action | keyboard | pad (B7) | button index | note |
|---|---|---|---|---|
| traction control (cycle) | F4 | paddle 1 | 16 | |
| drive mode (cycle) | M | paddle 2 | 17 | cycles Eco, Normal, Sport, Racing, Electric as the car offers them |
| Electric (E) mode on / off | U | - | - | hybrids only; keyboard only (no free pad button) |
| launch control on / off | L | paddle 3 | 18 | |
| aero automation on / off | H | paddle 4 | 19 | |
| ABS on / off | F2 | - | - | keyboard only |
| ESC mode (cycle) | F3 | - | - | keyboard only |
| hazard lights | F12 | touchpad click | 20 | |
| left indicator | Z | RB + D-pad left | 10 + 13 | chord (2026-12-10) |
| right indicator | X | RB + D-pad right | 10 + 14 | chord; plain D-pad right = radio next station (not in drone follow, where it is the drone target) |
| horn (hold) | J | L3 | 7 | shared with free cam fast (other modes) |

Paddles, the touchpad and MISC1 are the back grips of Xbox Elite / Steam Deck / DualSense Edge pads and
the share button of Xbox Series pads, reported by SDL as buttons 15-20. On a pad without them these
actions are reachable only by rebinding. Not verified on hardware.

Automatic and dual-clutch gearboxes (2026-10-16): the existing shift up / shift down actions (E / Q,
pad B / X) step the selector one position per press along P <-> R <-> N <-> D (up from P goes R, N, D; down
from D goes N, R, P). Stepping into P or R is refused while the car rolls faster than 1 m/s (a HUD message;
physics refuses them too); D -> N and N -> D stay possible at speed. Y (`manual_mode`) toggles manual mode, only
from D: there shift up / down change gears (tiptronic), the cluster shows M<gear>, and pressing Y again
returns to D. Outside manual mode shift up in D does nothing. There are no separate P / R / N / D actions.
Park keeps its key P (`park`) on every car; on an automatic it is the same as selecting P (neutral plus the
park lock). `transmission_mode` (D / S shift schedule) has no default key. The cluster shows P R N D S or
M<gear>. On a manual car all of this does nothing and the shift keys behave as before.

Hybrids (2026-10-18): every hybrid has the same P R N D selector whatever its gearbox, a manual one included (the hybrid
supervisor owns the gearbox and takes D / N / R from the selector). The shift keys step it as above; P exists when a park lock
is fitted. The cluster and the tach show the letter, and on a hybrid the gearbox gear after D only while the combustion
engine is coupled (engine running, a gear in, clutch engaged: D3); electric-only driving and pure EVs show just D.

Still keyboard-only (no free pad button without a chord): start/stop engine (F11), headlights (O), park
(P), get out (G), truck ahead (T), zoom in/out (PageUp/PageDown, orbit / drone / third person), switch
world (F8), log marker (Delete); owner rules keep reset car (R) and the starter (K) off the pad. EPB has
no key or pad default (physics support missing). Fixed keys (`fixed_keys.json`) are unchanged by B7;
no pad button used here is a fixed key (pad Start stays pause).

A binding: `{type: key|joy_button|joy_axis|mouse_button|mouse_motion, key|button|axis, span:
full|positive|negative, sign, deadzone, saturation, curve, sensitivity, invert, calibrated, cal_min,
cal_max}`. Axis pipeline in order: calibration -> invert -> span -> deadzone/saturation -> curve ->
sensitivity (see `core/include/rg/control_binding.h`).

## Device identity

- `keyboard` and `mouse` each have one profile.
- A pad is `joy:<guid>#<n>`: the SDL GUID (`Input.get_joy_guid`: bus/vendor/product/version, the same for
  two units of one model - there is no per-unit serial) plus an ordinal among devices of that GUID. The
  ordinal is the lowest one not held by a currently connected device of the same GUID, so a lone pad is
  always #1, a reconnected pad gets its profile back, and two identical pads are #1 and #2 in connection
  order.
- Profile resolution: own profile -> the GUID's `#1` profile (a second identical pad starts from the first
  one's setup; its own profile is created, copying that setup, on its first edit) -> the class default.
- Hot-plug: `Input.joy_connection_changed` -> `joypad_connected/disconnected`; an unplugged device keeps
  its profile and stays listed "not connected".
- Several devices act at once: each profile binds actions on its own device; per action the larger
  magnitude wins.

## Tests

- Core: `tests/unit/test_controls.cpp` (41 cases: schema validation, defaults equal to the old bindings,
  axis pipeline incl. calibration, combined pedals, ordinals and fallback, hot-plug, conflicts, persistence
  and corrupt-file policy, larger-magnitude-wins), `tests/unit/test_control_capture.cpp` (capture and
  calibration), `test_shell_flow.cpp` (Screen::Controls).
- Headless: `tools\smoke_test.ps1 -Controls` runs Godot twice - `--controls-test` (62 checks: device list,
  binding, conflict display, capture of key/pad button/axis, calibration, reset, hot-plug) writes
  `controls.json`, then `--controls-verify` in a NEW process on the same `--shell-user-dir` (14 checks)
  confirms the choices survived the restart. `-Shell` covers the pause -> Controls -> Esc path.
- Screenshots: `tools\controls_shots.ps1 [-OutDir out/controls_screens] [-Resolution 1600x900]`
  (`--controls-shots <dir>`), forward slashes in `-OutDir`.

## Known limits

- Steer rows of a pad show the side rows as unbound when the full axis is bound.
- The raw axis bars show half fill at 0.
- Real devices (wheel, pedals, two identical pads, hot-plug, mouse look) could only be simulated headless;
  see the report's hand-check list.

## Pad chords (2026-12-10)

A `joy_button` binding may carry `"modifier": <pad button>` (0..63, not the button itself; JSON `rg.controls/1` and
`rg.control_profile/1`). It is active while both buttons are held. Rules (`Controls::evaluate_record`):
- While a modifier is held, the plain binding of every button that has a chord with it stays quiet.
- A plain **edge** action on the modifier button itself fires on **release**, and only if no chord used that hold
  (tap vs chord). Held/analogue actions on the modifier (clutch, throttle...) are not delayed, so pick a modifier whose
  plain action is an edge action.
- Default modifier: **RB (10)**; it has no plain drive-mode action (the view cycle moved to View/Back, 4; owner 2026-12-10); in free cam it stays
  `cam_move_y` (held, immediate). RB + View (4) = `cycle_mode` (was plain View).
- Shipped chords: RB + D-pad right = right indicator, RB + D-pad left = left indicator (frees MISC1). Plain D-pad right =
  `radio_next_station` (drive, free cam, on foot, FPV; not drone follow).
- The controls screen shows a chord as "Pad RB + D-pad right". Capturing a new chord in the screen is not built yet;
  chords are set by the defaults or the profile file. Tests `[controls][chord]` (sabotage: plain action not suppressed
  during the chord fails two checks).
