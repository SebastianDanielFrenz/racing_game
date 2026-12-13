# In-vehicle displays

The screens in a vehicle's cabin, shared by the racing game and the farm game. Logic is `rg_core`
(`core/include/rg/vehicle_display.h`, `core/src/vehicle_display.cpp`); `RgVehicleDisplay`
(`godot_ext/src/rg_vehicle_display.*`) only converts; `game/scripts/vehicle_displays.gd` puts a SubViewport texture on
the model's display quad and `vehicle_display_screen.gd` draws the page view with design-language roles.

## Model

- A vehicle has a display file `data/displays/<model stem>.json` (format `rg.vehicle_display/1`, strictly validated:
  unknown keys, duplicate ids, a start page that does not exist, an unknown page kind are refused with a sentence).
  A model without the file has no screens.
- A display names the model node that shows it (`node`), its pixel size and its `content`:
  - `cluster`: the existing driving cluster (`digital_cluster.gd`), scaled to the screen's height and centred.
  - `pages`: the page model. A top menu of pages (tabs of equal width in the top `layout.menu_height`), one page
    below it in `layout.rows` row slots, a scroll strip of `layout.scroll_width` on the right when the page overflows.
- The model owns the layout in screen fractions, so a touch is resolved in the core against what was drawn.

## Page kinds

| kind | content | source |
|---|---|---|
| `stats` | sections of rows; a row shows one live number (`value`, with `scale`, `offset`, `decimals`, `unit`, optional `bar` and warn/critical limits) or one live text (`text`); `when` hides a row or section while that value is 0 | `DisplayValues`: ids `<group>.<key>` |
| `maintenance` | a list of notices (label, text, severity normal/advice/warning/critical, optional bar), worst first; the tab carries the worst severity as a badge | cars: `rg::damage_notices` over the damage model's parts; farm machines: the farm side passes its service items and faults through `RgVehicleDisplay.set_notices` |

Value groups the adapter feeds at 10 Hz (`vehicle_displays.gd _feed`), each the dictionary `RgSimulation` already
publishes: `powertrain` (`get_vehicle_powertrain`), `nitrous` (`get_vehicle_nitrous`), `thermal`
(`get_vehicle_thermal`, plus the text `thermal.fan`), `weather` (`get_weather_state`), `wheel.<name>` (load_n,
slip_ratio, slip_angle, surface). A value the vehicle does not publish shows "-".

## Input

- Four actions in the control schema (`data/controls/actions.json`, group driving, rebindable): `display_next`
  (Numpad 6), `display_previous` (Numpad 4), `display_select` (Numpad 2: one screenful down, wraps), `display_back`
  (Numpad 8: to the top, then to the start page). `input_map.gd consume_display` -> `main.gd _display_input` ->
  `vehicle_displays.gd handle_action`. They are not `DriverActions` slots (those write control channels).
- Touch: a left click on a screen with `"touch": true`. `vehicle_displays.gd` turns the mouse ray and the quad's
  corners (found by the quad's UVs) into screen fractions with `rg::display_ray_uv` and calls `DisplayModel::touch`:
  a tab selects its page, the scroll buttons scroll half a screen. The cockpit mouse rules apply
  (`cockpit_mouse.gd pointer_allowed`); a mounted control under the pointer takes the click.

## Decisions (owner, 2026-12-13)

- Built on racing_game, first car Hypercar B; the farm game receives it through its upstream merge.
- Centre screen = menu pages, cluster screen = the driving cluster.
- Mouse operation is touch on the screen only; steering-wheel controls keep their meaning.
- The debug text HUD stays as it is (already off by default, Numpad 5 toggles it); nothing was removed from it.

## Not built yet

- Navigation page (route guidance and the map of `RgNavigation` / `minimap.gd` on the screen).
- Farm maintenance feed (service items, oil change due, faults from `farm/condition_rules.h`) and a display file for a
  farm machine; the core and binding seam (`set_notices`) exists.
- Torque (the published powertrain group has drive power but no engine torque), tyre temperature and wear rows.
- A cluster layout for the wide Hypercar B cluster quad (4.8 : 1): today the 1024 x 400 cluster is shown at about half
  the quad's width.
- Gamepad defaults for the four actions, VR pointer touch, screens that dim with the ignition or at night.
