# Full-screen map (design, 2026-11-02)

Owner's words: "For both this game and racing_game, we need a full-screen map with zoom. Figure out how that should look
in VR and 2D. Players, helpers, machines etc. should be visible on it. The maximally zoomed-out state is determined by how
big the map is, such that blank areas showing is not the norm."

This document covers both games. racing_game owns the map; the farming game adds its own markers, layers and actions
through the same seams the minimap already uses (docs/navigation.md "Markers (game-neutral)"). Nothing here is built yet.
Source tags: [C] cited, [D] derived, [M] measured, [AS] assumed.

## 1. What exists

| Piece | Where | What the full map reuses |
|---|---|---|
| Road lines in three LODs | geo2map `g2m/route/route_map.h` (`MapTile`, detail L2 / mid L4 / far L6), racing_game `rg::MapView` | All road drawing. The mid and far LODs were designed for "full map, zoomed in / out" (geo2map docs/routing_design.md section 6) |
| Minimap and markers | `minimap.gd`, `minimap_markers.gd`, `data/farm/minimap.json` | Marker kinds, shapes, styles, "footprint at scale with a pixel floor" rule |
| Land class pyramid | geo2map `g2m.terrain.class` levels 0-6 (257 x 257 nodes, 2^L m spacing) | Base colours: water, forest, farmland, built-up |
| Elevation | `g2m.elev.base` | Hillshade |
| Fields | `g2m.fields.geom` | Field outlines (farm) |
| Rail | `g2m.rail.geom` | Rail lines |
| Buildings | `g2m.src.osm` footprints (docs/buildings.md) | Footprints at close zoom |
| Coverage | release manifest `coverage`: level-2 (1024 m) tiles per UTM zone as row runs | The map's extent |
| VR panel | `xr_menu.gd`, docs/vr_menus.md: a 2D Control in a SubViewport on a fixed panel, controller ray, head-gaze fallback | The VR presentation |
| Roster | docs/game_server.md: 0.2 Hz, id, name, 1 m position, mode, "for the full map and the player list" | Other players |
| Design language | docs/design_language.md: roles and swappable palettes | Every colour on the map is a role |

## 2. One map, two presentations

**Decision.** One engine-neutral core (`rg::MapModel`) and one 2D map Control. In 2D the Control covers the screen. In VR the
same Control is rendered into a SubViewport and shown on a world-locked panel, exactly as the VR menus are. VR differs
only in placement, input mapping and text size.

| Alternative | Pro | Contra |
|---|---|---|
| **One Control, panel in VR** (chosen) | One implementation, every feature lands in both; the VR menus already prove the panel path; the UE5 port draws the same view-model | VR gets a flat map, not a "physical" one |
| A separate 3D tabletop map in VR (terrain relief, miniature machines) | Very VR, spatial | A second renderer for every layer and marker; feature drift between 2D and VR; relief makes labels and icons occlude each other |
| A wrist or handheld tablet in VR | Always at hand | Small: about 25 cm wide at 40 cm, so a field map reads like a phone screen; holding the arm up tires quickly |
| A head-locked panel in VR | Never lost | Known to cause discomfort; the world cannot be glanced at past it |

The tabletop stays possible later as an extra VR view over the same `MapModel`; it is not part of this design.

## 3. Extent and zoom limits

The map's extent comes from **coverage**: the set of level-2 tiles the release (rid) covers, read from the release
manifest. A game can narrow it with data (`map.json` `extent_override`, for example the farm's home region).

**Clamp rectangle.** Take the axis-aligned bounding box of the covered tiles. If the covered tiles fill at least
`min_bbox_fill` (0.85 [AS]) of that box, the box is the clamp rectangle. Otherwise (an L-shaped or patchy region) the clamp
rectangle is the largest axis-aligned rectangle made only of covered tiles, found with the maximal-rectangle-in-a-grid
algorithm over the row runs (linear in the tile count). Ties are broken by area, then by distance to the session origin,
then by the lowest south-west tile, so it is deterministic.

**Maximum zoom-out.** The viewport is *covered* by the clamp rectangle, never *contained* in it. The minimum scale is
the one at which the clamp rectangle exactly fills the viewport along its tighter axis:

`max_metres_per_px = min(clamp_width_m / viewport_width_px, clamp_height_m / viewport_height_px)`

**Panning.** The view centre is clamped so the viewport never leaves the clamp rectangle. At maximum zoom-out on a
rectangle with a different aspect from the screen, the player can pan along the longer axis only. This is the rule that
makes "blank areas showing is not the norm" hold for any screen: 4:3 to 32:9 monitors and the VR panel.

| Alternative | Pro | Contra |
|---|---|---|
| **Cover-fit, pan clamped to the clamp rectangle** (chosen) | No blank margin at maximum zoom-out on any aspect ratio | A very wide region is never seen all at once on a tall screen |
| Contain-fit (whole region visible) | Everything visible at once | Blank bars on every screen whose aspect differs from the region's: the norm, not the exception |
| A fixed maximum radius (like the minimap's) | Simple | Ignores how big the map is, which the owner ruled out |

**Where blanks can still appear, and how they look.**
- **Gaps inside the clamp rectangle:** this happens when the box is accepted at 85 % fill, or the bake has holes. Gaps
  are drawn with the role `map_unmapped` (a calm hatch), never as engine clear-colour black.
- **Tiles still loading:** never blank. The nearest loaded ancestor level is drawn scaled until the tile arrives
  (pyramid fallback, the same rule the terrain streamer follows).
- **A global release** (`coverage.global = true`): the clamp rectangle is a data square of `global_extent_km`
  (200 [AS]) around the session origin.
- **Coverage that grows** (on-demand baking in racing_game): the clamp rectangle is recomputed. The view is never zoomed
  or moved by it.

**Maximum zoom-in.** `min_metres_per_px` = 0.25 [AS] per logical pixel. At that scale a 5 m tractor is 20 px long and
a 3 m tool still has a clear gap to it. Scales are per logical pixel, so the UI scale (the owner's 4K at x1.5) does not
change what is on the map.

**Zoom feel.**
- Zoom is continuous, interpolated in log space over 150 ms [AS], centred on the cursor (or on the pad reticle).
- A mouse wheel step is a factor of 1.25 [AS]. Double-click zooms in by 2 on the clicked point.
- When the map opens, the view is centred on the player at the last used zoom, clamped. On first use the zoom shows
  about 1 km across [AS].

## 4. Layers and level of detail

Detail is chosen by metres per pixel, not by view radius, so the minimap and the full map share one rule.

| Layer | Source | Drawn | Level by scale |
|---|---|---|---|
| Land colour | `g2m.terrain.class` land class, `g2m.src.landcover` where the release has no class layer | Always | The pyramid level with about one node per pixel (level 0 at 1 m/px up to level 6 at 64 m/px; coarser stays at 6, scaled) |
| Hillshade | `g2m.elev.base`, same level | Always, multiplied into the land colour at `hillshade_strength` 0.35 [AS] | Same |
| Water | Land class water | Always, its own role | Same |
| Fields | `g2m.fields.geom` | Below 8 m/px [AS] | One level; the minimap already draws `rg::FieldMapView` tiles (`docs/fields_plan.md` 2.7a), the full map reads the same tiles |
| Roads | `MapTile` detail / mid / far | Always | Detail below 2 m/px, mid below 16 m/px, far above [AS]; a data table, as `MapConfig` is |
| Rail | `g2m.rail.geom` | Below 16 m/px [AS] | One level |
| Buildings | OSM footprints | Below 2 m/px [AS] | Detail only |
| Road labels | `MapTile` name/ref and label anchor | Rank-filtered by scale; no two labels overlap (greedy, by rank, then way id) | |
| Markers | Section 5 | Always | |

The land and hillshade rasters are a **client-side product**, like the map lines: built on the `MapView` worker from
tiles the client already streams. They are cached per (level, tile) and drawn as textures. A served raster layer
follows only if bandwidth needs it.

**Gap:** geo2map has no place-name layer (towns, villages). Places are named on the map only once one exists. This is
listed as a geo2map follow-up, not worked around with hand-placed names.

## 5. What is shown: markers

Markers come from each game through one engine-neutral interface (`rg::MapMarkerSource`): id, kind, owner,
position, heading, state, optional link (hitch, route) and a label. The core composes all sources, clusters them and
answers hit tests. The Godot side only draws.

**Size.** At close zoom an icon is its real footprint at scale. When zoomed out it stays at `min_px` (10 px [AS] on
the full map). This is the minimap's rule (`minimap_markers.gd icon_size`) with its own floor.

**Clustering.** When icons overlap on screen, they merge into one badge with a count. Clustering uses a screen-space
grid of 2 x `min_px` cells, and markers are taken in a fixed order (priority, then id), so the same view always
clusters the same way. Clicking a badge zooms to fit its members, or opens a list when they are closer together than
the minimum zoom can separate. A typical case is a shed holding six machines.

**Priority** (top wins a pixel): you, other players, helpers, machines, points of interest. Your own marker and the
selected marker are never clustered. When off-screen they are pinned to the edge, as in the minimap.

| Thing | Game | Look | Extra |
|---|---|---|---|
| You | both | The kind's icon in a white outline (minimap rule); on foot a person icon | Heading |
| Other players | both | Their vehicle's icon in their player colour, name label | From the replicated roster (0.2 Hz, 1 m), interpolated; another player's helpers and machines follow section 9 |
| Helpers | farm | The machine's icon with a ring whose role shows the state: working, travelling, waiting, blocked, out of fuel | Dashed route ahead; on a field, the worked share as an arc |
| Machines | farm | Kind icon (tractor, combine, trailer, implement) | A hitched pair is drawn joined; machines in a shed are dimmed and clustered on the building |
| Fields | farm | Outline; fill by the chosen field view: owner, crop, work state | Name or number label at close zoom |
| Farm places | farm | Shed, silo, sell point, shop, fuel | Opening hours or price as a detail, not on the map |
| Route and destination | racing | Route line over roads, flag | Already in the minimap |
| Points of interest | racing | Garage, fuel | Data list |

Styles live in data. `data/map/markers.json` holds the shared kinds; a game adds its own file. The farm's
`data/farm/minimap.json` kinds are merged into one farm `map.json`, so a tractor looks the same on both maps.

## 6. 2D layout

The map follows the owner's menu sketch (docs/farm/ui/menu_sketch.jpg): a row of icon tabs at the top with the
selected one highlighted. The map is one of those tabs and also opens directly with its own key.

```
+--------------------------------------------------------------------------------+
|        [tab][tab][MAP][tab]                                       (top bar)    |
+-------------+------------------------------------------------+-----------------+
| Filter      |                                                | Selected:       |
| [ ] Players |                                                |  Helper 2       |
| [x] Helpers |                 map (full bleed                |  Ploughing F14  |
| [x] Machines|                 behind the panels)             |  62 %  fuel 40% |
| [x] Fields  |                                                |  [Follow]       |
| Search      |                                                |  [Send to...]   |
| List of the |                                                |  [Take over]    |
| filtered    |                                                |                 |
| items       |                                                |                 |
+-------------+                                                +-----------------+
| 0   500 m  (scale)                                            N  [-] [+] [me]  |
+--------------------------------------------------------------------------------+
```

- **North-up.** The minimap stays heading-up. A full map for planning reads better with north fixed, and the
  compass shows it.
- **Panels.**
  - The left panel holds filters, search and a list. It is collapsible.
  - The right panel holds the details and actions of the selected object, and is shown only when something is
    selected. This is the owner's "stats left, options right" pattern.
  - Both panels are translucent over a full-bleed map, so collapsing them never re-centres the view.
- **720p floor.** At 720p logical (docs/ui_size floor rule) the panels become drawers that overlap the map, so the
  map always keeps at least 60 % of the width [AS].
- **Controls.** Every binding is an action in the controls schema, so it can be rebound.

| Action | Mouse and keyboard | Pad |
|---|---|---|
| Open / close | `M`; the map tab in the menu | View button; B closes |
| Pan | Drag; WASD / arrows | Left stick moves the map under a fixed centre reticle |
| Zoom | Wheel at the cursor; `+` / `-` | Triggers, at the reticle |
| Select | Click | A at the reticle |
| Context action | Right click: set destination (racing), send a helper here, mark a point | X |
| Centre on me / follow | `Home` / `F` | Y / click the right stick |
| Next / previous item of the list | Tab / Shift-Tab | Shoulders |

- **The world keeps running** while the map is open: helpers work in real time, and a multiplayer session cannot
  pause.
- **The driven vehicle while the map is open.** The map takes the input, and the vehicle gets released controls:
  throttle 0, steering eased to centre. The brake follows the data value `brake_on_open`: off in the farm game, on in
  racing_game, where the car is moving fast. On foot the character stands still. This is open question 1.

## 7. VR

The same Control on a panel.

- **Placement.**
  - The panel is world-locked: never head-locked.
  - It opens 1.1 m in front of the head [AS], with its centre 25 cm below eye height, tilted back 35 deg from
    vertical like a map on a lectern [AS]. It is 1.4 m wide (about 65 deg of view [D]).
  - In a vehicle the panel is anchored to the vehicle, so it travels with the cabin instead of sliding past.
  - The world behind is dimmed by 40 % [AS].
  - Holding grip on the panel frame and moving it repositions the panel.
- **Resolution and text.**
  - The panel's viewport is laid out at the 720p logical size, the UI floor the 2D map already has to work at.
  - It renders at 2560 px wide. On a 1.4 m panel at 1.1 m, body text of 18 logical px comes out at about 1.3 deg,
    above the roughly 1 deg legibility floor of current headsets [AS].
  - Markers use the same minimum pixel size, so they keep the same angular size.
- **Input.**
  - The controller ray is the pointer, as in docs/vr_menus.md: trigger selects, the stick zooms at the ray's point,
    B/Y closes.
  - Grip on the map and drag pans: the map moves with the hand, 1:1 on the panel surface.
  - Both grips held and moved apart or together zooms around the midpoint. This is the "pinch the paper" gesture.
  - Without tracked controllers, head gaze is the pointer and the pad bindings of section 6 apply.
- **Comfort.**
  - Opening the map or pressing Follow never moves the player's camera.
  - Any zoom animation happens on the panel only.
  - The panel is drawn over world geometry, as the VR menus are, so terrain or the cabin cannot cut it.

## 8. Code split (engine-neutral)

| Part | Where | Job |
|---|---|---|
| `rg::MapCoverage` | racing_game core | Coverage from the release manifest and the override, clamp rectangle (section 3) |
| `rg::MapModel` | racing_game core | View state (centre, metres per pixel), clamps, zoom animation, layer and level choice, tile requests (through `MapView` and a new raster builder on its worker), marker composition, clustering, label placement, hit test, selection |
| `rg::MapMarkerSource` | racing_game core interface | Implemented by racing_game (self, players, route, places) and by the farm (machines, helpers, fields, farm places) |
| `map_screen.gd` | game | Draws a `MapModel` frame into a Control; the panels; input to model calls |
| `xr_map_panel.gd` | game | Hosts `map_screen` in a SubViewport on the VR panel; ray and grip input; placement |

The map only reads. Nothing on it changes the simulation except explicit actions (set destination, send helper,
take over), which go through the same commands the menus use. This keeps it free of multiplayer authority questions.

## 9. Multiplayer

- Other players come from the server's roster. Their helpers and machines are shown only if the server replicates
  them to this client: the map shows what the client knows and never asks for more.
- What a player may see of another farm's machines is a server rule (`visibility` in the server config), not a map
  rule. This is open question 2.
- Map tiles are per rid. Every player of a session sees the same map.

## 10. Proof

- **Unit tests** (`[map_model]`):
  - Cover-fit and pan clamp leave no blank at maximum zoom-out for a rectangular coverage at 4:3, 16:9, 21:9, 32:9
    and the VR panel aspect.
  - An L-shaped coverage picks the inscribed rectangle, with the tie order deterministic.
  - Zoom-in stops at the minimum.
  - Coverage growth never moves the view.
  - Clustering is the same for any marker input order.
  - Hit test picks by priority.
  - Each test has a recorded sabotage, for example contain-fit instead of cover-fit.
- **Shots** (off screen, `--position 30000,30000`):
  - 2D at 1080p, at 4K x1.5, and at the 720p logical floor.
  - Maximum zoom-out on the home region, a farmyard cluster, a helper at work.
  - The VR panel's texture written headless.
- **Budget:** map drawing at most 2 ms per frame at 1440p logical [AS], measured in the frame probe. Tile and raster
  builds stay on the worker.

## 11. Work order

| # | Stage | Proof |
|---|---|---|
| 1 | `MapCoverage`, `MapModel` view state and clamps, 2D screen with roads only, open/close, pan, zoom | Unit tests of section 10, shot of maximum zoom-out |
| 2 | Land colour, hillshade, water, pyramid fallback | Shots at three scales; no blank while loading |
| 3 | Marker source, clustering, selection, panels | Farmyard cluster shot; hit-test tests |
| 4 | Farm: machines, helpers with state rings and routes, fields with views, actions (send helper, take over) | Helper at work shot; action goes through the menu command |
| 5 | racing_game: route, destination by right click, points of interest | Destination set from the map drives the existing route |
| 6 | VR panel | Headless panel texture, ray and grip mapping tests as xr_menu_test |
| 7 | Multiplayer roster markers | With the game server's player replication, when that exists |

## 12. Open questions for the owner

1. Driving with the map open: released controls (chosen above), or allow opening only below a speed (for example
   10 km/h), or show the map as a non-modal overlay while driving?
2. Multiplayer: do players see each other's machines and helpers, only their own and their co-op partners', or only
   other players?
3. VR tabletop with relief as a later second view: wanted or not?
