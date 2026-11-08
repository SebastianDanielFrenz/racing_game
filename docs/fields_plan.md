# Fields in both games: polygons, rendering and the look seam (plan, 2026-11-04)

Status: approved 2026-11-04; F1-F6 built (sections 1.3, 3.3, 2.3, 2.5, 2.6 and 2.7a "As built"). The owner answered the six questions
on 2026-11-04 (section 5); the weather trend (2.5), the billboard tier (2.6) and the multi-crop rule (3.1, 3.4) come
from those answers.

Owner, 2026-11-04: "In the latest release, fields are just grass. Where fields are is knowledge required for both
games." Owner rule: everything racing_game does carries over to the farm fork by regular full merges. So field
knowledge and field rendering belong in racing_game. The farm only adds its simulated state on top.

Source tags: [M] measured (source named), [D] derived by arithmetic, [E] estimate, [AS] assumption, [P] proposed
limit. Farm numbers come from the farm fork's `docs/farm/rendering.md` (FR below), section and stage named. FR's
GPU figures are from the RX 7900 XT with Godot 4.7.2 Mobile on d3d12.

## 0. Summary

1. **Polygons.** Both games read the geo2map layer `g2m.fields.geom` at runtime, one level-2 tile (1024 m) at a
   time. racing_game's geo2map pin (4700f5f) already has the layer, the deriver, `TerrainService::fields()` and
   `field_at()`. racing_game never turns it on. geo2map needs no new layer for the first version.
2. **Rendering upstream.** The farm's per-field renderer moves into racing_game: the field id raster, the field
   table, the ground colour, the canopy lid and the tufts, all fed from one 16-byte row per field. The farm's
   per-cell machinery (the 0.5 m work grid, work pages and 4 m crop pages) stays in the farm. A new cheap tier,
   field colour in the terrain chunk's vertex colours, becomes the default on the Steam Frame until H5 is measured.
3. **The seam.** `rg::FieldLookSource`: given a field and a date, it returns a `FieldAppearance`. Sources form a
   chain, and the first one that holds the field answers. racing_game's chain holds one source, `rg::field_look`.
   The farm puts its source first: player and NPC fields from its simulation, plus a "has detail pages" flag for
   claimed fields. The core decides; Godot only uploads bytes.
4. **Order.** racing_game slices F1 to F6, and the farm merges twice. M1a, right after F3, plugs in the farm source.
   M1b, after F5, moves the farm's page path behind one hook include and deletes the farm's copies of the region
   renderer. The owner reviews shots after F3 and after F5.
5. **Biggest risks.** VR cost, since the field lookup scales to about 9-19 ms on the Frame by FR's rule, unmeasured
   (H5). The release id change from adding the layer. On-demand derive time far from the car. Thin fields.

## 1. Field polygons

### 1.1 What exists

| Piece | Where | State |
|---|---|---|
| Layer `g2m.fields.geom` | geo2map `src/layer/derive_fields.cpp`, rules `data/field_rules/de.json`, docs `docs/pipeline/fields.md`, `docs/formats/fields_geom.md` | In racing_game's pin 4700f5f. Opt-in: `LayerOptIn::fields`, `g2m_server --fields`, `g2m_tiler bake --layers g2m.fields.geom` |
| What a field record holds | id = source (2 bits) + OSM id (46) + piece (16); outer ring and holes in integer UTM mm; area; land use (farmland, meadow, orchard, vineyard, farmyard); `crop=*` verbatim; row direction; flags (Subdivided, SliverBlock, ObstaclesIgnored, SmallArea, LargeArea, Thin) | Integer, no libm, Windows = Linux golden |
| Blocks cut into fields | Along roads, tracks, paths, rail, waterways, hedges, walls and tree rows; around water, wood, buildings and other land use | FARM-005 |
| Tile invariance | A field is the same record in every tile it touches; each tile lists every touching field | Except: a field covering a whole tile with no outline or south-west corner in it is not in that tile (pipeline doc) |
| Runtime API | `TerrainService::fields(l2, priority)`, `peek_fields`, `field_at(x, y)`, `field_at_grid`, `match_field` | In the pin |
| racing_game use | None: `WorldTerrain::open` does not set `LayerOptIn::fields`. `docs/full_map.md` plans to draw outlines on the map | Off |
| Farm use | The baked files `fields.csv` + `fields_soil.csv` + `fields_outlines.bin` (G2MFOUT1, 5.04 MB, 26,432 fields, 1,020,436 vertices) for the Rhein-Main-Hessen release, read whole at open | Region only, not tiles |
| Land cover | `g2m.src.landcover` (ESA WorldCover, Cropland class), `g2m.terrain.class` | Classes, no outlines |

Measured on Rhein-Main-Hessen (FARM-005): 26,432 fields from 17,451 blocks, 564 km², median 9,280 m². The bake
took 68 s on 6 jobs for 2,173 tiles and came to 5.1 MB. From that, about 2.3 KB per level-2 tile and 0.19 s of
one core per tile [D]. `crop=*` is set on 1.5 % of fields only.

### 1.2 Decision: both games read the tiles

racing_game opens the layer through a `world_config.json` key `"fields": true`, passed to `LayerOptIn::fields`.
A new core class `rg::FieldIndex` holds the resident field tiles around the camera. It keys each field by its
geo2map id, dedupes a field that several tiles list, and answers `fields_in(rect)` and `field_at(x, y)` for the
raster and the look feed. The farm reads the same class for **rendering**. It keeps its baked region import for
**simulation** (the whole region must be known at once for NPC stepping, soil and saves). Both carry the same
geo2map id, so a farm row joins a rendered field by id (section 3.4).

| Alternative | Pro | Contra |
|---|---|---|
| **Runtime tiles in both** (chosen) | Worldwide and on demand, as racing_game's world is; one id space; ~2.3 KB a tile | Release id change (1.4); derive time on first visit (1.3) |
| The farm's baked `fields_outlines.bin` for racing_game too | Exists, measured, 44-59 ms to read | One region only; racing_game's world is worldwide and baked on demand |
| Raw OSM `landuse=farmland` from `g2m.src.osm` in the game | No geo2map change | Whole blocks with tracks running through them (FARM-005 rejected it); a second polygon assembler in the game |
| WorldCover cropland as the field source | Everywhere on Earth | 10 m classes, no outlines, no identity; a field must be a stable object for the farm |

### 1.3 What geo2map must add

Nothing for F1-F5. Worth having later, none of it blocking:

- **G-1 (later): a coarse field-colour seed for the far level.** FR's far id level reaches 6-8 km. That is about
  576 level-2 tiles of polygons [D] and about 110 s of one core on a first visit [D]. Section 2.4 caps racing_game's
  far level instead.
- **G-2 (owner question 3): field rules outside Germany.** Only `de.json` exists, and it is used everywhere.
- **G-3 (owner question 4): cropland without OSM fields.** WorldCover cropland where OSM has no polygons. This
  would need a synthetic subdivision, which FARM-005 rejected, so the plan draws such land as plain generic arable
  colour through the land class.
- **G-4 (decided in F1): the whole-tile field.** geo2map lists a field only in tiles its block's OSM outline
  reaches (the clip takes ways touching the tile plus a 128 m halo). A field covering a whole 1024 m tile with no
  outline in it is therefore missing from that tile. Decision for F1: no geo2map change; `rg::FieldIndex` searches
  every resident field and keeps the tiles within 1 of a queried tile (`neighbour_radius()`, `complete_at()`).
  - Why 1 is enough for a whole field. geo2map declines any block wider than `max_extent_m` 3000 m (`TooLarge`)
    or covering more than 16 tiles (`TooManyTiles`). Suppose no tile within radius R of the point's tile were
    touched by the outline. Then the whole (2R + 1)-tile square lies inside the field, so the field would be at
    least (2R + 1) × 1024 m wide. For R = 1 that is 3072 m > 3000 m, which geo2map declines. So a 3 × 3 ring finds
    every delivered field whose outline is its block's own, LargeArea fields included: no delivered LargeArea field
    is wider than the ring. The near raster (section 2.3) therefore fetches its 6 × 6 tiles plus one ring
    around them, 8 × 8.
  - What the ring cannot recover. (a) Declined blocks: they are in no tile. (b) Pieces of a subdivided block that
    lie only in tiles more than 128 m inside the block's outline: the deriver of such a tile never sees the block,
    and the tiles that do see it emit only pieces touching their own box. The farm bake of the Hessen store shows
    this as piece-index gaps: 112 pieces missing in 51 of 17,460 blocks (geo2map_fields out/fields_real/
    fields.csv). The ground there falls back to the plain landuse look; the field id raster has no field.
  - The geo2map fix. A fields derive reads a 3 × 3 ring of OSM tiles and takes candidate blocks from all of them,
    emitting the pieces that touch its own tile; the layer's config hash moves. The code is small, and it closes
    both the whole-tile gap and (b). Not taken in F1: bumping the pin from 4700f5f also brings five other geo2map
    commits, one of which (b08a6ba, carve) changes the PLAIN release id, so every existing store re-derives, the
    owner's included - the same kind of decision as owner question 5. F1 ships the client ring, which the near
    raster needs anyway for the whole-tile case. Planner, after F1: the fix lives on its own geo2map branch,
    unmerged, and F2 does not bump the pin.
  - **Built (during F2).** geo2map branch `claude/fields-g4-ring`, e863078 (from main 3a0e69d, unmerged). The
    derive's `inputs_for` names the 3 × 3 ring of `g2m.src.osm` tiles; a block only a neighbour holds is built when
    its bounding box overlaps the target tile, and its declines stay with the tiles its outline reaches. Config hash
    gains `candidates=ring1`. Release CI all pass; the g3f golden set and the pinned bake containers are unchanged
    (Frankfurt-Höchst has neither case). Tests: a whole-tile meadow lists in the tile it covers, a deep piece of a
    subdivided block lists in its own tile only, a neighbour block away from the tile is neither built nor declined
    there. Cost: every derive reads nine OSM tiles instead of one (not measured).
  - **Bundled with question 5.** Turning the layer on in the playable snapshot already re-derives the owner's
    store, so the pin bump (the geo2map fix plus b08a6ba) is taken in the same change and the store re-derives
    once, not twice. The owner said yes (2026-11-04, section 5): after the F3 review stop, the pin bump and the
    layer go on together and the snapshot is re-baked once, into a new snapshot folder that becomes the playable
    one only when the bake is complete. Until then the fix waits on its branch.
  - Measured on the Hessen store [M]: no field contains a whole tile. The largest is 2.13 km² (a tile is 1.05 km²),
    and the three LargeArea fields checked in F1 cover none. The piece gap (b) is the one that shows in this region.

### 1.4 Cost of turning the layer on

- **Release id.** It changes when the layer joins the release, as it did for `render_classes "served"`. Existing
  stores re-derive the new layer, and the playable release snapshot needs a re-bake. Owner question 5. Measured
  in F1 at pin 4700f5f [M]: `world_config_rhein_main_hessen.json` 2388fb0c…5fbf, the same config with `"fields":
  true` 8a30417e…2c55. F1 therefore ships the layer in its own config, `world_config_rhein_main_hessen_fields.json`,
  with its own derived folder `baked_fields`; the shipped configs keep their id. If the owner turns the layer on
  in the snapshot, the geo2map pin bump for G-4 (the fields fix plus b08a6ba) goes into the same change, so the
  store re-derives once (section 1.3 G-4). Owner, 2026-11-04: "you may rebuild map data without my input,
  especially if you bake before I open the game myself." So it is on: after the F3 review stop, one re-bake into a
  new snapshot folder, switched to only when complete, so the owner never opens a half-built store.
- **Size.** About 2.3 KB per tile [D], against the existing layers.
- **Derive.** About 0.19 s of one core per tile [D]; measured in F1 [M]: 0.13 s mean, 0.12 s median, 0.32 s worst
  over 45 tiles around the known Hessen fields, cold derive store, one tile at a time, Windows release build. On the server or bake worker, never on the main thread. The near
  raster (section 2.3) needs 6 × 6 tiles around the camera: about 7 s of one core on a first visit [D], 2-3 s on the
  6 jobs. At 250 km/h a 1024 m tile passes in 15 s [D], so fields ahead are ready before they are seen.

## 2. Rendering upstream

### 2.1 What the farm has

| Part | Farm files | Reads | Measured (FR) |
|---|---|---|---|
| Field id raster | `farm/visual/region_fields.h`, `rg_field_region.*` (raster worker, uploads), `farm_region.gdshaderinc` | Polygons | Two levels of 6 × 6 layers of 256²: 4 m texels in 1024 m pages (reach 1.8 km), 16 m in 4096 m pages (fade 6-8 km). Raster with real outlines 41-45 ms a page, max 305 ms (a town), off the main thread. Edge p99 0.09 m near, 0.22 m far. VRAM 18.0 MiB (§12 stage 4) |
| Field table | `region_feed.h` rows, 16 layers of 512 × 16 RGBA8, 4 texels a field | One 16-byte row per field | 0.5 MiB. A day's recolour is one or two layer uploads, max 0.19 ms (§12 stage 4) |
| Ground colour and soil | `farm_ground.gdshaderinc` (`farm_region_ground`), four CC0 soil arrays `data/textures/farm_*` | Table row | Lookup +0.10 to +0.21 ms at 1080p, on against off, drone poses (§12 stage 4) |
| Canopy lid | `crop_lid.gdshader`, second instance of each L0 terrain chunk, `RgTerrainView` hook | Crop page, or the table | 0.042 ms on the real field, 0.084 ms flat worst case, 1080p (§12 stages 5-7) |
| Tufts | `crop_tuft.gdshader`, static MultiMesh patches of 16 m (4,096 and 1,024), ribbon art from `tools/farmgen crop_art` | Crop page, work page, or the table | 0.056 ms real field, 0.187 ms flat worst case, 1080p; ceiling 1.1 ms (§12 stages 5-7) |
| Look table | `crop_looks.h`, `data/farm/crop_looks.json` (BBCH-keyed: height, cover, colour, tuft layer, canopy tile) | — | — |
| Work grid, work pages, crop pages | `work_grid.h`, `page_*.h`, `crop_page.h`, `rg_field_view.*`, `rg_crop_view.*`, `farm_pages.gdshaderinc`, `farm_crop.gdshaderinc` | Machine passes, ps_field cells | Stages 1-7 |

FR §8 already lets tufts and the lid read "crop page, work page, **or table**". So a field with one state per field,
which is every racing_game field and every NPC field, needs only the id raster and the table.

### 2.2 What moves into racing_game

| Moves upstream (renamed `farm_*` → `field_*`) | Stays in the farm |
|---|---|
| `region_fields.h` (id raster), fed from `rg::FieldIndex` instead of the baked records | `WorkGrid`, `work_raster`, `work_replay`, `wheel_tracks` (machine passes) |
| The table row format (page_format.h's table part) and the table feed, driven by the look chain (section 3) | Work pages, crop pages (per-cell simulated state), `RgFieldView`, `RgCropView`'s page part |
| `crop_looks.h` + the look table as `data/world/crop_looks.json` (see 3.3), with the farm's 6 looks plus looks for the 13 racing_game crops | `RegionFeed`'s ps_field stepping, `FieldService`, `NpcPlan` (they become the farm look source) |
| `farm_region.gdshaderinc`, the table part of `farm_ground.gdshaderinc`, the four soil arrays and their credits | Furrows, drilled rows, tracks, swaths, worked ground (work page reads) |
| Lid and tufts with their table path; `RgTerrainView` chunk hook; `crop_art` generator moved to `tools/cropgen` (art is data, deterministic) | `field_render.json` work and page keys |
| `graphics.field_detail` setting (off / colour / low / medium / high) | `field_region.json` NPC keys |
| Minimap/full-map field colour (the `field_region_map` shader idea) feeding `docs/full_map.md`'s Fields layer | |

The terrain shader hook stays as small as the farm's: one include and one call in the natural-ground branch.
racing_game ships one empty **detail hook** include, `game/shaders/field/field_detail_hook.gdshaderinc`, which the
lid, tuft and ground shaders call. The farm replaces that one file with its page reads. That keeps merges clean:
the farm wins exactly one file.

### 2.3 Tiers and cost

| Tier | What draws | GPU, RX 7900 XT 1080p | VRAM | Where it runs |
|---|---|---|---|---|
| off | Terrain as today | 1 uniform compare | 0 | anywhere |
| **colour** (new) | Field colour from the table baked into the terrain chunk's vertex colours on the build worker (1 m vertices) | ~0 extra [E]: no fetch | ~0 | **Steam Frame default**, Compatibility |
| low | Id raster + table: ground colour with soil, no tufts, lid optional | +0.10-0.21 ms [M FR] | ~19 MiB [M FR] + soil 2 MB | low desktop |
| medium | + lid, + thin tufts to 15-30 m | + lid 0.04-0.08 [M FR] + thin tufts 0.03 [M FR bench] | + art ~1.7 MB [D FR] | desktop default |
| high | + wide tufts to 40 m, normals to 120 m | ≈0.33 ms all on, flat worst case [M FR] | ~33 MB [D] (ids 18 + table 0.5 + soil 8 + art 6.3) | strong desktop |

- **Colour tier.** It needs no new texture and no fetch. It works on every renderer and costs nothing per pixel.
  Its limit is 1 m edges and no rows. The farm rejected vertex colours (FR §14) because a field's state changes
  per cell and every day. Here the state is per field and changes at most on a day boundary, so a recolour re-runs
  the chunk colour hook for resident chunks inside the existing terrain upload budget (0.8-3 ms adaptive). At
  ×600 that is once per 144 s [D]; at ×1 once a day.
- **VR.** FR's scale rule is ×4.5 for the two eyes' 9.33 Mpx and ×20 for the Frame GPU, each good to a factor of
  2-3. By it, the lookup alone (low tier) comes to about 9-19 ms on the Frame, against a 13.9 ms frame at 72 Hz.
  That is [AS], and H5 has never run. So the Frame gets the colour tier until H5 says otherwise. The thin tufts at
  low density are the only crop type FR expects to fit the Frame; the wide ribbon does not.
- **Main thread.** The table changes once per game day for racing_game. FR's p99 0.453 ms was at 4 game days a
  second, stress. One table layer upload is at most 0.19 ms [M FR], and the first fill after open is 7-9 ms per
  layer, which belongs in the loading screen.
- **Racing camera.** Chase and bumper cameras sit 1.5-3 m up beside fields at speed. Tufts are per-patch GPU work
  with nothing per tuft on the CPU (FR §8), so speed costs nothing extra. Patch choice is a pure function of the
  camera.
- **Draws.** Medium/high add 16-24 draws to about 460 [M FR §8].

**As built in F3** (2026-11-04, branch `claude/fields-f3`; measured on the real world, Rhein-Main fields config,
81 field tiles, release build):

- **Where it runs.** The recolour runs on the **main thread**, not on the build worker as the table above says.
  `RgTerrainView` keeps a stamp per chunk key (the board version the chunk was last checked against). It sweeps
  the resident chunks when the board version or the chunk set changes. For each chunk that
  `field_colours_may_change`, it re-runs the chunk colour hook within the frame's remaining upload budget (at
  least 0.25 ms) and sends the new bytes with `mesh_surface_update_attribute_region`. A one-time check that
  the GPU bytes are RGBA8 comes first; if they are not, it falls back to a full surface upload. Measured:
  attribute updates, 0 full uploads.
- **Coverage.** 1,710 of 1,782 fields coloured. The default look gives the other 72 no colour, so they keep the terrain colour. A new day
  checks 479-485 chunks and recolours 328.
- **Cost of a new day** (`get_field_stats`, 1280×720, 328 chunk hooks per date):
  - per-chunk hook: mean 0.46-0.49 ms, worst 0.94-1.19 ms (a 4,485-vertex far chunk);
  - upload: mean 0.013-0.015 ms, worst 0.07-0.13 ms;
  - sweep frames: about 0.5 ms.
- **What the first version cost.** The paint tested every vertex against every candidate field with
  `g2m::field_polygon_contains`. That test runs an exact orientation on every edge, and real OSM fields carry
  tens to hundreds of edges. The worst chunk took 60-77 ms and sweep frames took 20-38 ms. It was the hook, not
  the upload. Two changes fixed it, and neither changes a single painted vertex:
  1. **A cell grid** over the chunk: about two candidates per cell, at most 64 × 64 cells. Each cell lists its
     fields in ascending id order, so the first hit is still `field_at`'s answer.
  2. **A y-banded edge index per field**, built the first time a vertex falls inside the field's box. Only an
     edge whose y range contains the point can hold it or flip the parity, so the answer is the reference's, bit
     for bit.

  Unit bench (65 × 65 far chunk under 1,600 fields, a third of them concave stars of 40-120 edges, some with holes):
  7.4 ms with the plain test, 2.6 ms with the grid and bands. A near chunk under 16 rectangles costs 0.40-0.44 ms.
  The reference test compares every vertex with `FieldIndex::field_at_grid`. Sabotages P6 (a field listed only in
  its first cell) and P7 (every point reads band 0) both fail it.
- **Shots for the review stop** (`game/scripts/field_shots.gd`, 13:30 local time, a high and a low view from the
  start position; dates 20 April, 21 June, 15 August, 15 October):
  - `out/field_shots/2560x1440/`
  - `out/field_shots/1280x720/`

  In April, rapeseed is very saturated yellow next to brown seedbeds. June shows green cereals next to ripening
  barley. October shows ploughed brown and stubble. Field edges follow the 1 m terrain vertices (a staircase at the
  low view, as expected for this tier). No field colour reaches along road edges.

**As built in F4** (2026-11-04, branch `claude/fields-f4`; core in 2adbecd, the glue, shaders and measurements in the
second commit; measured on the real world, Rhein-Main fields config, release build, RX 7900 XT, off screen):

- **What it is.** `graphics.field_detail` = `low` turns on `RgTerrainView.enable_field_raster`
  (`data/world/field_render.json`): `FieldRasterStreamer` builds the id pages on its worker, the view installs at most
  `id_layers_per_frame` pages and the changed table layers per frame, and `field_ground.gdshaderinc` (called from the
  natural branch of `terrain.gdshader`) draws the field. Default stays `colour`; `off` and `colour` do not touch the
  raster. The settings choices are `off`, `colour`, `low`. A world without the fields layer says so once.
- **Soil.** Four colour maps only (plough soil, fine soil, stubble, straw: `data/textures/field_*`, CC0 from the
  farm, credits `texture_farm_soil`, `texture_dry_mud_field_001`, `texture_withered_grass`, `texture_reed_roof_04`) in
  one S3TC array (`game/scripts/field/field_soil_textures.gd`, loaded on a worker, handed to the view when ready). No
  normal or roughness arrays: the farm's ground uses them for the lid and the tufts, which racing_game does not have.
  The layer is picked from the row (residue > 0.5 stubble, loosening > 0.5 plough, else fine), weighted by the bare
  share `1 - T2.B`, within `soil_range_m` 250 m of the camera. 19.4 MB VRAM for ids, slot textures and table
  (`raster_vram_bytes`).
- **Deviation: `own`.** Where the raster owns a pixel, the F3 vertex-colour field mix is switched off in the
  shader. Without it the 1 m staircase of the colour tier shows outside the exact outline (the colour is under the
  raster's edge). Only a field beyond the fade (2.5-3 km) or a pixel whose page is not installed yet keeps the vertex
  colours.
- **Deviation: near reach 1500 m, not 1800.** The toroid keeps a leading margin of 2048 m minus the reach after a
  page change: 548 m (6.6 s at 83 m/s) at 1500, 248 m (3.0 s) at 1800.
  The drive check (`rg::field_drive_late_pages`, a virtual clock at 60 Hz against the streamer's real plan order, the
  install budget of the config, 83 m/s on an axis and on the diagonals, 90 s) counts a page late when a page touching the
  reach disc is not installed:

  | raster time per page | reach 1500 | reach 1800 |
  |---|---|---|
  | 305 ms (the farm's slowest, a town page) | 0 late pages | 0 late pages |
  | first late | 1600 ms | 1000 ms |

  So the coordinator's expected sabotage (reach 1800 at 305 ms goes late) does **not** hold: both reaches are on time
  at 305 ms. 1500 is chosen for the 1.6x headroom, not because 1800 fails at the measured cost. The real pages
  cost less than 305 ms: near mean 38.6 ms / max 215 ms, far mean 9.8 ms / max 91 ms (152 pages built;
  the census rasterises 15-19 pages per site at 52-87 ms mean, 217-243 ms max). At 6000 ms a page the diagonal
  drive is late (18 near pages): the negative control.
- **Cost on the main thread** (`get_field_stats`, 152 id pages, 27 table layers): install per id page mean
  0.069 ms, max 0.184 ms; per table layer mean 0.016 ms, max 0.031 ms; the glue tick max 0.19 ms. The first fill is
  spread over frames by the install budget.
- **GPU** (`field_f4_measure.gd gpu`: the root viewport's measured render time, `field_region_on` 1 against 0
  in alternating blocks of 40 frames, 3 repeats per state, vsync off; the window is 1920 x 1061 because of the title
  bar and the 3D scale reaches the target height: 1954 x 1080 and 3917 x 2160). Total scene GPU ms, low on / off:

  | view | 1080p on | off | delta | 2160p on | off | delta |
  |---|---|---|---|---|---|---|
  | high (160 m up) | 0.772 | 0.707 | +0.064 | 1.336 | 1.153 | +0.183 |
  | low (35 m up) | 0.781 | 0.733 | +0.048 | 1.328 | 1.125 | +0.203 |
  | edge_near (3 m up at a field edge) | 0.988 | 0.909 | +0.079 | 1.280 | 1.157 | +0.123 |
  | edge_far (28 m up) | 0.996 | 0.956 | +0.040 | 1.574 | 1.335 | +0.239 |

  That is +0.04-0.08 ms at 1080p and +0.12-0.24 ms at 2160p: at or under the FR's +0.10-0.21 ms. "Off" is the
  colour tier, so the delta is what `low` adds.
- **Census on the real store** (`RgTerrainView.get_field_raster_census`, 20,000 points per level, four sites 1.5-2 km
  apart, the same function as the unit test). First run, with the farm's lookup:

  | | near p50 | near p99 | near max | near wrong | far p99 | far max | far wrong | agree |
  |---|---|---|---|---|---|---|---|---|
  | range over 4 sites | 0.016-0.017 m | 1.40-2.09 m | 9.8-11.7 m | 0.37-0.49 % | 11.6-37.8 m | 40.6-48.8 m | 0.5-4.8 % | 0.9995-1.0 |

  The large errors were all the **hop**: the farm reads a second texel one texel outward whenever the pixel is
  within one texel of the edge, and takes its extrapolated distance if larger. That texel's centre is up to 1.7
  texels from the pixel; beside a thin neighbouring field it extrapolates across the neighbour's midline and claims
  the pixel 10-49 m deep. The nearest texel's own extrapolation was right to about 0.05 m in every worst sample.
  **Deviation: the hop is bounded.** It runs only when the nearest texel says the pixel is outside its field, only
  to a different field, and its distance is capped at minus the nearest field's distance (for disjoint fields
  `sd_B(p) <= -sd_A(p)` holds exactly). An overlap inside the first texel of a field no longer goes to the
  neighbour: overlapping outlines are a data fault. Variants on the real store (worst samples within one texel of an
  edge; `[.][realdata][diag][field_census]`):

  | lookup | near wrong | near p99 / max | far wrong | far p99 / max |
  |---|---|---|---|---|
  | farm (unbounded hop) | 392 | 3.19 / 11.8 m | 900 | 29.9 / 47.6 m |
  | **shipped: outside only, other field, capped** | 330 | 2.0 / 4.8 m | 510 | 9.8 / 28 m |
  | + only across opposed normals | 281 | 1.76 / 4.48 m | 519 | 9.4 / 18.4 m |
  | no hop at all | 360 | 1.68 / 4.48 m | 674 | 9.3 / 18.4 m |

  The opposed-normal check was dropped: it refuses a legitimate thin strip abutting a field (the thin-strip bias
  test falls to 0.755) and gains little. The census at the spawn with the shipped lookup: near p99 1.23 m, max 4.7 m,
  33 wrong of 10,315; far p99 10.8 m, max 20 m, 59 wrong of 6,500; near/far agreement 12,553 of 12,554. Beside long
  edges with own corners excluded to 6 texels: near p99 1.10 m, far 5.16 m.
  The residual is resolution, not the lookup: of the near errors above 0.5 m, 1,114 of 1,415 have a different
  nearest outline piece at the pixel than at its texel centre (a texel holds one distance, so a corner or a
  neighbour's edge inside it cannot be represented) and only 211 involve the hop; field width does not explain it
  (wide fields alone still p99 1.79 m near). The real outlines meet the farm's bounds (p99 0.09 m near, 0.22 m far)
  only on synthetic scenes (near p99 0.04, far 0.16). A second-order term would not help with that; a finer near
  texel would, at four times the raster cost and VRAM.
- **Shots** (`field_f4_measure.gd shots`, 21 June 2026 13:30, tier `low` against `colour`, same four views: high,
  low, `edge_near`, `edge_far`; the edge is the longest outline edge within 2 km of the start, 427 m):
  - `out/field_shots/f4_1280x720/` and `out/field_shots/f4_1924x1061/` (after the bounded hop; the only display attached
    then was 1920 x 1080, and Godot clamps the window to it), `out/field_shots/f4_2560x1440/` (2560 x 1421, before it).
  - The edge is clean at 3 m. At 28 m up it wobbles by about a metre where two fields meet a grass strip: the
    resolution residual above, still much finer than the 1 m staircase of the colour tier.
- **Tests.** `[field_raster][fields]` adds the census case (synthetic scene, recorded sabotage R16), the drive cases
  (R17), `field_long_edges` (R18), the settings case, and the bounded hop (a thin neighbour, R19-R21).
- **Not done.** The medium and high tiers (lid, tufts, normals, art) are F5; the Frame stays on `colour`.
  The low tier needs graphics.surface_detail on (the shader's natural branch is where it is called).

### 2.4 racing_game specifics

- **Far level capped by data.** The far id level (16 m texels) is limited to `field_render.far_reach_m`, 3 km [AS],
  in racing_game, so the first-visit derive stays near 6 × 6 + a ring of tiles. Beyond it the land class colour
  shows (FR already fades to the terrain's own colour between 6 and 8 km).
- **Floating origin.** FR's `farm_origin_tile` / `farm_origin_local` scheme comes along unchanged.
- **Weather.** Wetness per field comes from the row. racing_game's default source writes the surface condition of
  the field land class from `ps::environment` (V8), the same `wr` the terrain uses, so a field does not darken twice.

### 2.5 Weather trend (owner answer 1)

Owner, 2026-11-04: "More so than seasons causing color, long-term weather trends should influence colors. But season
colors are still a good way of describing it." So the default look takes a weather-trend input as well as the date:
a dry summer browns and ripens early, a wet spring stays green longer.

- **Input.** `rg::FieldWeatherTrend` (core). It runs ps_field's `DailyWeatherSource` (links ps_environment, never
  ps_core) on the physics climate racing_game already builds from `data/world/climate.json` (`rg::ClimateConfig`,
  twelve monthly seasons of real length, the climate's seed). Per game day it keeps trailing sums of
  precipitation minus FAO-56 ET0 over 30 and 90 days, and a degree-day sum above 5 °C since 1 January [AS].
- **Anomaly, not absolute.** Each value is compared with the climate's own normal for that day of year, so an
  ordinary June looks like today's June. The normal is the mean over 10 synthetic years from the same source with
  other seeds [AS], computed once per climate on a worker and cached by the climate's hash. Each anomaly is
  squashed to -1..1 (`tanh(x / scale)`, scales [AS], data in `crop_looks.json`).
- **Effect.**
  - Timing: the BBCH date shifts by the degree-day anomaly in days of normal growth (warm year earlier), plus up
    to ±10 days from the 90-day water index for the ripening and senescence stages only [AS]; the shift is
    capped at ±14 days.
  - Colour: a dry 30-day index raises `FieldAppearance::stress` by each look's drought sensitivity, and the look
    table mixes the stressed colour (yellow-brown) by stress. A wet index stays green through the timing shift
    alone; no separate "lusher" colour.
  - Meadow and grass: the meadow look takes the same stress. The terrain's grass layer gets one global shader
    value, `rg_grass_dryness`, from the same 30-day index, so verges and lawns brown with the fields. One value
    per day, no recolour.
- **Rules kept.** A pure, deterministic function of (climate, seed, date); render-only; in no state hash. The
  player's manual weather menu does not feed it (the trend is the climate's natural weather). The farm's own source
  ignores it: its fields carry their simulated state.
- **Cost.** Per region, not per field: one region index per game day, one row per field unchanged. A
  `DailyWeather` record is 48 timeline samples [D from W3: 0.28 µs a sample sequential, 5.5 µs random] plus air
  temperature and ET0, about 0.1 ms a day [E]. The first query after load fills 90 days (about 10 ms [E]) on the
  field streamer's worker. The normal costs 10 × 365 days, about 0.4 s of one core [E], once per climate, cached.
  F3b measures all three.
- **Region.** One index for the world config's climate station. A world with several climate stations would key
  the index by station; not needed for Hessen.
- **Seam.** `FieldLookSource::appearance(field, day, out)` is unchanged: the trend is one of `DefaultFieldLooks`'
  inputs, given at construction (`std::shared_ptr<const FieldWeatherTrend>`).

Order: **F3b**, after the F3 review stop and before F4. F3's review shots show date-only colours ("season colors
are still a good way of describing it"); F3b's shots add the same dates in a dry and a wet year.

**As built in F3b** (2026-11-04, branch `claude/fields-f3b`; release build). Where it differs from the plan above:

- **Weather statistics.** racing_game's physics climate had no weather regimes, so `DailyWeatherSource` could not
  run on it. `climate.json` gained a `weather_statistics` block: the twelve monthly regime/transition tables
  copied from physics_sim `data/climates/farm_de_home.json` (DWD Frankfurt/Main 1991-2020, physics_sim a1c3583).
  Only `rg::make_trend_climate` merges it in. The session's `make_physics_climate` is unchanged, so the driving
  weather (Preset mode) and every session hash stay the same.
- **Normal of 30 years, not 10.** With 10 years the normal's 90-day water sum came out 11 mm too dry and its
  standard deviation 25 % low against 30 seeds × 30 years, so an ordinary year read up to +0.9 wet. 30 years is
  the WMO climate-normal length. It removes the bias and costs 0.38 s once per climate (`normal_years` 30 in
  `crop_looks.json`).
- **Indices scaled by the normal's spread.** `tanh(anomaly / (scale × sd))`, where sd is the standard deviation
  of that day's sum over the normal years (smoothed ±7 days, floor 1 mm). A fixed millimetre scale would treat a
  wet winter and a dry summer alike. With the spread, `scale` 1 means one standard deviation.
- **Stage date never goes back.** stage(d) = max over the last 2 × cap + 1 days of (day + shift). That equals the
  running maximum over all earlier days, so a field that ripened early in a dry July does not turn green again
  after a wet August.
- **Degree-day shift is small.** About ±1 day. ps_environment's weather has no year-level temperature anomaly, so
  the 90-day water index carries the shift (up to ±10 days). The years are generated, not the real ones (real weather
  comes later, PHYS-086). Seed 1 gives a dry year at game year 2018 (20 July: 90-day index -0.99, shift +10.2 days,
  dryness 0.81) and wet years at 2026, 2019 and 2023 (shift about -9.6 days).
- **Grass layer.** `rg_grass_dryness` = the day's dryness × `weather_trend.grass_dryness`. It is published with
  each `FieldColourSnapshot` and set as a shader global when a new board version arrives. `terrain.gdshader`
  multiplies the grass layer, and the grass part of the field mix's ground mean, by
  mix(1, `dry_grass_tint` (1.6, 1.1, 0.45) [AS], dryness). Measured natural ground in the July shot: (114, 115, 35)
  in the dry year against (94, 110, 48) in the wet year. With surface detail off, the ground keeps its vertex
  colours (no dryness).
- **Cost** (release, measured in the `[field_trend]` diag case):
  - normal: 0.38 s, on the field streamer's worker at the first publish;
  - first day after load: 42 ms (152 records);
  - each further day: 0.03 ms.
- **Year mapping.** Game year Y uses trend year max(1, Y - 1990). 29 February shares 28 February's weather.
- **Shots** (`field_shots.gd`, high and low view):
  - `out/field_shots/f3b_trend_2560x1440/`: 15 June and 20 July in a dry year (`dry_year_*`, game year 2018) and a
    wet year (`wet_year_*`, game year 2026);
  - `cmp_july_dry_wet_high_tint2.jpg`: July, dry above, wet below, with the final tint;
  - `tint2/`: the dry July retaken after the tint was raised from (1.25, 1.02, 0.62).

### 2.6 Billboard tier (owner answer 2)

Owner, 2026-11-04: "at least some settings" where crops are 2D images that rotate to face the camera, possibly
morphing to fake 3D, "especially when not very close". And: "The change from 2D to 3D crops in the same image must
not be very noticable."

- **What draws.** Camera-facing quads per 16 m patch, beyond the tufts: one clump quad per 2 × 2 m from the tuft
  reach to 120 m, one per 4 × 4 m to 300 m [AS]. Each quad samples an impostor atlas of the crop baked by
  `tools/cropgen` from the same art as the tufts (8 azimuths × 2 elevations, colour and normal), and cross-fades
  between the two nearest views, so it reads as 3D when the camera circles. Static MultiMesh patches like the
  tufts; nothing per quad on the CPU.
- **Same look.** Colour, stress, height and cover come from the same table row and look table as the tufts and
  the lid, and the quads are lit through the baked normals with the same light. Density per m² of visible crop
  matches the tufts in the handover band.
- **Handover.** A distance band (tuft reach − 10 m to tuft reach [AS]) where both draw. Each fades by a dithered
  (or alpha-to-coverage under MSAA) weight that is a smooth function of the camera distance per fragment, so the
  band follows the camera and has no line. No hard switch anywhere.
- **Settings.** `graphics.field_detail`: off / colour / low / **billboard** (low + billboards, thin tufts out to 10 m,
  no lid, the Frame candidate; the first F5 version had no tufts and left a bare ring 0-10 m round the camera, fixed
  after the owner review) / medium (lid + thin tufts + billboards beyond) / high (wide tufts + billboards beyond).
- **Cost.** About 18,000 quads in a half disc of 300 m over fields [D], one draw per patch; the vertex work is
  small and the cost is alpha-tested overdraw of 2-3 layers on the field part of the screen: 0.1-0.3 ms at
  1080p on the RX 7900 XT [E]. On the Frame it is measured against the colour tier in H5.
- **Acceptance (F5).** Still shots and a slow camera move through the band at 2560 × 1440 and 1280 × 720; a
  difference metric across the band (mean colour and crop coverage in strips on both sides of the band, with
  bounds recorded in the test); a recorded sabotage, a hard switch at the band centre, fails the metric. The owner
  reviews the band at the F5 stop.

**As built in F5** (2026-11-04, branch `claude/fields-f5`; measured on the real world, Rhein-Main fields config, release build, RX 7900 XT,
off screen, 1280 × 720 and 1924 × 1061 - the planner's sizes in place of 2560 × 1440):

- **What draws.** `graphics.field_detail` gains `billboard`, `medium` and `high` (`crops.tiers` in `data/world/field_render.json`).
  `rg/field_crops.h` holds the engine-neutral rules: the tiers, the per-plant swap, the billboard layout and the patch fit. `RgFieldCropView`
  places static MultiMesh patches of 16 m: tufts (`crop_tuft.gdshader`), the lid (`crop_lid.gdshader`, out to 300 m) and the billboard clumps
  (`crop_billboard.gdshader`, cells of 2 m and then 4 m). The art comes from `tools/cropgen`: `crop_art.py` makes the tuft layers
  (`data/textures/crop_art/`, `rg/crop_art_layers.h`) and `impostor.py` makes the impostor atlas from the same art (8 azimuths × 2
  elevations). `field_detail_hook.gdshaderinc` is an empty stub for the farm's detail layer.
- **Per-plant band (planner's change 1).** A plant does not fade per pixel. Each one swaps whole at its own distance,
  start + u · width, where u is a hash of its cell (`field_crop_swap`). The tuft test is `d < swap` and the billboard test is `d >= swap`, on
  the same distance, so at one spot exactly one of the two shows. The distance is the camera's distance to the cell's centre, camera height
  included. `field_band_mode` (a shader global) is a debug switch for the controls: 1 is a hard switch at the band centre (u = 0.5) and 2 is
  a screen-fixed dither.
- **Band width (change 2).** `band_m` is 20 m in medium (band 10-30 m) and 24 m in high (16-40 m) [M]. Each is the widest band that does
  not start inside full tuft density. The billboard tier has medium's thin tufts out to 10 m, full density to 3 m, band 7 m (3-10 m) [AS]:
  medium's shape at a third of its distances, so the swap sits at the same place on the density ramp. It keeps `lid: false` (owner
  decision pending); near tufts stand on the low tier's flat ground. Tufts in its 10 m ring: 2 full + 2 quarter patches in the seat view,
  4096 and 1024 tufts a patch, 10,240 tufts (medium in the same view: 30,720); at most about 16-21 k when the camera stands at a patch corner. The 2 m to 4 m clump swap at 120 m uses the same rule with a 20 m band. Clumps sink into the lid over
  the last 40 m of the 250 m reach (the plan said 300 m; the lid carries the crop from there).
- **Time check (change 3)** (`tools/cropgen/band_metric.py`, driven by `game/scripts/field_f5_measure.gd`). A slow camera walk along a
  field edge renders each frame twice: once as is, and once as a twin with the band test taken from the previous frame's eye (shader global
  `field_band_eye`, read only by the band test). Frame minus twin therefore isolates the band's swaps.
  The temporal change is the previous frame warped forward onto a ground plane fitted on the near strip, compared with the current frame. It
  is divided per distance bin by the motion-only change of the per-plant walk, then smoothed over 3 bins. The score is the band's worst bin
  over the mean of the strips outside the band.
  Normalising by the strips' raw change alone failed: the clean walk read 1.0-2.0 depending on which field the edge search picked. Pitfalls
  on the way: patches placed between the two renders (the harness now flushes after every camera move), and `_set_detail` re-setting the
  wind (the walk zeroes it afterwards).

  | temporal (bound 1.10) | per plant | hard switch | screen dither |
  |---|---|---|---|
  | medium, 1280 × 720 | 1.029 | 1.328 | 2.375 |
  | high, 1280 × 720 | 1.009 | 1.202 | 1.858 |
  | medium, 1924 × 1061 | 1.034 | 1.346 | 2.846 |
  | high, 1924 × 1061 | 1.007 | 1.230 | 1.620 |
  | billboard, 1280 × 720 | 1.059 | 1.265 | 2.311 |
  | billboard, 1924 × 1061 | 1.057 | 1.266 | 2.173 |

  | medium, 1280 × 720, other field | 1.015 | 1.389 | 1.791 |
  | high, 1280 × 720, other field | 1.022 | 1.157 | 1.637 |

  The first four rows are the full runs, rescored with the final metric. The two billboard rows were added with the near ring's tufts (final
  harness, same metric). The last two before them are the final harness end to end; its edge search picked different fields. Both controls
  fail the bound in every row. The band's swap share (frame against twin) is reported, not bounded.
  A band ending at 10 m needs `far_gap_m` in `band_metric.py`: a clump 1 m tall against a 1.6 m eye hides ground out to 2.7 times its
  distance, so the ground bins just beyond the band showed the band's own swaps and the far strip read 2.4 in the dither control (the
  control scored 0.95 and did not fail). The harness now starts the far strip 2 x the band's end beyond it for a band that ends within 20 m
  (billboard: strip 30-38 m); medium and high are unchanged (their numbers above did not move). The billboard tier's near strip (0-3 m)
  is below the camera's view (the ground at 2.8 m is the lowest pixel row), so only the far strip is used there.
- **Picture checks** (no pages needed, both sizes pass):
  - plants stand on the ground: feet -14 / -19 px over the ground line, against 103 / 151 px when lifted 0.3 m;
  - brown at the feet: green share 0.465 at the feet against 0.51-0.52 far out;
  - the lid sits on the terrain: worst drawn tuft patch 0.134 m and worst drawn clump patch 0.248 m (`max_patch_fit_m` 0.25). 47 of about 944
    clump patches were withheld whole in the first build (worst 2.13 m off the ground). Follow-up 4c: such a patch is now served by its four
    quarters (key kind 2, half the side, their own plane fit and their own 8 m MultiMesh of the same cells, so the cells and the band do not
    move): 47 split patches give 183-207 active quarters, of which 61-72 are still withheld, worst 2.02 m (steps in the terrain the plane
    cannot follow at 8 m either), so the withheld ground fell from 47 x 256 m2 to about 65 x 64 m2. Stats `billboard_split`,
    `billboard_quarters`; `billboard_withheld` now counts quarters only. Checks of the harness unchanged (feet 14 px over the line).
  - The lid does not pop while the camera walks: the worst frame-to-frame step of the centre box's mean colour is 0.005 (medium) and
    0.012 (high), bound 0.04. The check is about the lid, so it is not applied to the billboard tier (no lid); its centre box steps 0.09
    in the per-plant walk (0.02 hard switch, 0.01 dither) - reported, not explained: the box sits on the 5-10 m ring where tufts and clumps
    meet on flat ground.
- **GPU** (ms of the whole frame added by each layer, ceilings tufts 1.1 / lid 0.4 / billboards 0.4 / total 2.0; seat / low view):

  | | 1280 × 720 total | billboards | 1924 × 1061 total | billboards |
  |---|---|---|---|---|
  | billboard tier (before the near tufts) | 0.044 / 0.080 | -0.07 / -0.04 | 0.190 / 0.246 | 0.148 / 0.263 |
  | billboard tier (with the near tufts) | 0.201 / 0.106 | 0.140 / 0.128 | 0.42 / 0.43 | 0.32-0.43 / 0.33-0.36 |
  | medium | 0.193 / 0.226 | 0.181 / 0.070 | 0.333 / 0.406 | 0.203 / 0.335 |
  | high | 0.359 / 0.186 | 0.113 / 0.077 | 0.479 / 0.370 | 0.321 / 0.109 |

- **Deviations.**
  - The impostors carry colour only, no normal atlas: the quads are lit with an up normal, the same as the tufts' far light.
  - Clump bottoms looked scalloped where the alpha cut meets the lid or ground. Since the follow-up (4a) the alpha cut falls to 0.3 x its value over the lowest 18 % of a clump quad (`FOOT_FILL`, `FOOT_CUT` in crop_billboard.gdshader, AS), so the ragged blade bottoms fill in: the far clump rows at a field edge now end in a flat foot. Shots `out/field_shots/f5c_foot_compare.png` (before above, after below) and `f5c_after/`.
  - The owner review of the band at the F5 stop is still open.
  The near tufts cost the billboard tier +0.045 ms (720p) and +0.13 ms (1924 × 1061) in tufts at the seat. The 1924 × 1061 reruns on
  2026-11-08 read 0.32-0.66 ms for the billboards of every tier, medium and high included (code unchanged, 0.15-0.32 before), with
  Chrome running: a noisy GPU, so the 0.4 ms billboard ceiling failed there in all tiers; the 720p run passes every ceiling.
- **Shots.** `out/field_shots/f5_1280x720_sheet.png` and `f5_1924x1061_sheet.png` (tier × view), plus `f5_young_*` (young crop, seat and
  control). After the owner review (near ring): `f5b_1280x720_sheet.png`, `f5b_1924x1061_sheet.png` and the side-by-side
  `f5b_<size>_seat_compare.png` (billboard / seat against medium / seat).

### 2.7 Where per-cell accuracy ends

Owner, 2026-11-04: "multiple crop types, crop states, ... do not have to align perfectly in coarser LOD."

- **Per cell** (farm pages, `has_detail`): the near id level (4 m texels, reach 1.8 km) for ground, lid, tufts
  and billboards. The tuft-billboard band lies inside it, so both sides of the band read the same pages and the
  2D-3D rule holds.
- **Approximate:** the far id level (16 m texels, 1.8-8 km), the colour tier's vertex colours and the full map and
  minimap. They draw a field from its one row: the farm writes a `has_detail` field's row as the dominant crop and
  its mean state. The 1.8 km level boundary is the farm's existing near-far fade, not a new line.

### 2.7a Map layer (F6, as built 2026-11-08)

The minimap (and later the full map, `docs/full_map.md` section 4) draws fields from the same data as the colour tier:
a field's table-row T0 colour in the `FieldColourSnapshot` the streamer publishes. No second source, no second table.

- **Tiles.** `rg/field_map.h`: one RGBA tile per level-2 tile (1024 m), 256 texels a side = 4 m a texel [AS]
  (`data/world/field_render.json` "map": `tile_texels`, `cache_tiles`). A texel takes the field `FieldIndex::field_at`
  gives for the texel centre (`g2m::field_polygon_contains`, boundary inside, lowest id wins), so the map and the
  ground agree. A field without a colour leaves its texels transparent, as the colour tier keeps the terrain there; a
  higher id under it does not show through. Rows run north first. The row bytes are sqrt of linear light, so a map byte
  is `srgb((b/255)^2)`.
- **Worker.** `FieldMapView` (request/poll like `rg::MapView`): builds only tiles where `FieldIndex::complete_at` holds
  (a tile never shows a half-streamed field), rebuilds a tile only when its `content_key` (FNV-1a over the key, texel
  count and every (field id, colour) touching it) changed. A board version with the same content gives a new frame and
  no rebuild.
- **Godot.** `RgNavigation.poll_field_map()/get_field_map()` hands each tile's pixels over once per content key; the
  minimap keeps an `ImageTexture` per key (mipmapped, linear) and draws them in a `_FieldLayer` behind the road layer
  (same transform, redrawn only on change). Fields at 0.8 opacity over the map surface.
- **Cost.** A tile build is ~0.5-2 ms with a handful of fields (test timing); the real-world 7 x 7 tile view (3 km radius)
  built in one frame batch with 1782 fields resident. Per-frame cost is the recorded canvas replay, as the road layer.
- **Check.** `game/scripts/field_f6_measure.gd` (headless, real world): 49 tiles, 30.6 % of the texels coloured, stitched
  to `out/field_shots/f6_map.png`. Fields' outlines, north up, no tile seams.
- **Tests.** `tests/unit/test_field_map.cpp` (every texel equals `field_at` at its centre, 256 and 64 texels, overlap,
  uncoloured lowest id, content key, tile selection, the worker's complete-tile rule and rebuild rule; sabotages M1-M5
  listed in its header) and `game/scripts/minimap_field_test.gd` (tile bookkeeping; S1-S3), registered in
  `tools/test_presentation.ps1`.
- **Not done:** the full map's land/hillshade pyramid (stage 2 of `docs/full_map.md` section 11) does not exist yet; the
  field layer there reads these same tiles below 8 m/px and needs a coarser level (16 m, 64 m texels) built from the
  same function with a larger texel size, no new data.

## 3. The seam: field look sources

### 3.1 Interface (core, engine-neutral, `core/include/rg/field_looks.h`)

```cpp
namespace rg {
struct FieldKey { std::uint64_t g2m_id = 0; };   // source | OSM id | piece, from g2m.fields.geom

struct FieldInfo {                                 // what every source gets, from FieldIndex
    FieldKey key; std::string land_use, crop_tag; double area_m2 = 0, row_angle_deg = 0; /* anchor, flags */
};

struct FieldAppearance {                           // the 16-byte table row, unpacked; page_format.h packs it
    std::uint16_t look_id = 0;      // row in crop_looks.json (crop), 0 = no crop
    float bbch = 0;                 // growth stage; the look table maps it to height, cover, colour, tuft layer
    float cover = 0, height_m = 0;  // after vigour; the default source copies the look table's values
    float stress = 0, weeds = 0, lodging = 0, wetness = 0;
    float rough = 0, straw = 0;     // ground: worked soil and stubble/straw ladder (FR §6)
    float row_heading_deg = 0, row_pitch_m = 0;
    std::uint8_t pattern = 0;       // none, drilled rows, stubble rows, ...
    bool has_detail = false;        // the farm draws this field from its own pages (FR row flag "claimed")
};

class FieldLookSource {
public:
    virtual ~FieldLookSource() = default;
    // True when this source holds the field; fills `out` for game day `day`. Called on the feed worker only.
    virtual bool appearance(const FieldInfo& field, const CivilDate& day, FieldAppearance& out) const = 0;
    // Keys whose appearance changed since `since` (not counting day changes); the feed re-asks only those.
    virtual std::uint64_t revision() const = 0;
    virtual void changed_since(std::uint64_t since, std::vector<FieldKey>& out) const = 0;
};

class FieldLookChain {                              // first source that holds a field answers
public:
    void push_front(std::shared_ptr<const FieldLookSource>);   // the farm adds itself here
    bool appearance(const FieldInfo&, const CivilDate&, FieldAppearance&, int* source_index = nullptr) const;
};

class DefaultFieldLooks : public FieldLookSource;   // rg::field_look + crop_looks.json; racing_game's only source
}
```

**One row is not one crop** (owner, 2026-11-04: "even a single field may have multiple crops on it if the player
plants it so"). The seam does not assume one crop per field for the farm. A farm field with more than one crop, or
any per-cell state, sets `has_detail` and is drawn from its pages wherever pages reach; its row then carries the
dominant crop and mean state, for the levels in 2.7 that use rows only. racing_game's default source keeps one crop
per piece.

`rg::FieldTableFeed` (core, one worker) keeps the rows for every field in the `FieldIndex`. It re-asks the chain on
a day change, on `changed_since`, and when tiles arrive or leave. It packs the rows into table layers with a version
per layer. The Godot binding (`RgFields`) uploads changed layers within a budget and rasterises id pages on its
worker from `FieldIndex`. The binding holds no field logic. A UE port replaces the binding and the shaders; the
core, `page_format.h` and the data stay.

### 3.2 Rules

- **One truth per field.** The chain asks sources in order, so `field_look` is never asked about a field the farm
  holds. This replaces FR's grep test ("field_look not called in farm mode") with a unit test: a stub first source
  holding key K, and a sabotage that reverses the order fails it.
- **Renderer reads only.** The feed holds `shared_ptr<const ...>` snapshots of each source. The farm's no-feedback
  test (state hash with the feed on and off) moves upstream unchanged.
- **Determinism.** The default source is a pure function of (field, world seed, date) and must stay so (V6a). It is
  render-only and in no state hash.
- **Same key both sides.** A farm row joins on `FieldKey` = `FieldRef` (source, osm id, piece). A farm field whose
  id no longer matches the served tile (different bake) is not held by the farm source, so the default look draws
  it: visible, never wrong-looking for long. M1a logs the count.

### 3.3 One look table, two sources of stage

Today racing_game's `crops.json` has colour, height and cover per stage by day of year, while the farm's
`crop_looks.json` has them per BBCH. Two colour tables would drift, so:

- `crop_looks.json` becomes the **one** look table, upstream, with looks for all 13 racing_game crops (the farm's
  winter_wheat, winter_barley, winter_rapeseed, grain_maize, sugar_beet, meadow_grass, plus spring barley, rye,
  potatoes, field grass, fallow, orchard, vineyard). The new entries are generated from `crops.json`'s existing
  numbers, tagged `D:`, the same way the farm made its own.
- `crops.json` keeps the **calendar and rotation** only: each stage gains a `bbch` value [AS], and its `rgb`,
  `height_m` and `ground_cover` move to the look table. `field_look` returns crop + BBCH by date; the look table
  gives height, cover and colour.
- The farm's source gets BBCH from ps_field directly. Its substitutions (spring barley as winter barley, potatoes
  as sugar beet) stay farm-side in its crop-to-look map.
- `field_look` hashes the full field id (OSM id + piece), not the way id. Two pieces of one cut block are two
  fields and may grow different crops. This changes V6a's test values; nothing renders V6a yet, so nothing on
  screen moves.

As built in F2: 14 looks (the 13 crops plus a separate `meadow`, because the farm's `meadow_grass` ramp starts at
bare soil and a meadow never is; `maize` names `grain_maize` through the crop's `look` key). A stage carries `bbch`
and an optional `bbch_to`: the BBCH runs linearly from the stage's start to the next stage's start only when
`bbch_to` is given, so orchard blossom and vine budburst do not fade in over months. Stages without a crop
(stubble, cultivated, ploughed, harvested) carry `rough` and `straw`, which give their colour and row pattern.

### 3.4 The farm's source (built in M1a, described here so the seam fits)

`FarmFieldLooks : FieldLookSource`. It is a farm file and stays one.

- **NPC fields:** the published `RegionFeed` row, decoded to `FieldAppearance` (the farm's row already is the table
  row). `changed_since` = the feed's per-layer versions.
- **Player (claimed) fields:** `has_detail = true` plus the field's dominant crop and mean state. The upstream
  shaders then call the detail hook, which the farm fills with its work and crop page reads. A field the player
  planted with several crops is one field with pages; the farm never splits it into rows.
- **Unsimulated land use (meadow, orchard, vineyard, farmyard):** not held. The default source draws them as in
  racing_game. That removes the farm's own land-use-by-day rule, one of the duplicates.

## 4. Order of work and the merge

Each racing_game slice is one branch with tests and recorded sabotages, topic CI and off-screen shots (both 2560 ×
1440 and 1280 × 720 where there is UI).

| Step | Repo | Content | Done when |
|---|---|---|---|
| F1 | racing_game | `world_config` `fields` key → `LayerOptIn::fields`; `rg::FieldIndex` (tiles in, dedupe, `fields_in`, `field_at`, 3 × 3 neighbour ring for G-4); store re-derive note | Unit tests on a synthetic tile set; a real store answers `field_at` on known Hessen fields; release id change recorded |
| F2 | racing_game | `field_looks.h` seam, `DefaultFieldLooks`, look table upstream, `crops.json` BBCH, `field_look` on the full id, `FieldTableFeed` | Determinism, chain order, no-feedback and table packing tests; golden rows |
| F3 | racing_game | **Colour tier**: field colour in the chunk colour hook, day recolour in the upload budget | Shots in April, June, August, October (V6b's acceptance) on the real world; chunk build time on/off |
| F3b | racing_game | Weather trend (2.5): `FieldWeatherTrend` on ps_field's `DailyWeatherSource`, BBCH shift and stress in `DefaultFieldLooks`, `rg_grass_dryness` | Determinism; dry and wet year shots at the same dates; cost of a day, the first fill and the normal measured |
| F4 | racing_game | Low tier: id raster from `FieldIndex`, table upload, ground include + soil arrays, `graphics.field_detail` | FR's edge census and near/far agreement on the real store; GPU on/off at 1080p and 8.3 Mpx |
| F5 | racing_game | Medium/high: lid + tufts on the table path, `tools/cropgen`, detail hook stub; billboard tier and its handover band (2.6) | Contact sheet; FR's picture checks that do not need pages; tuft, lid and billboard ceilings; the band metric with its sabotage |
| F6 | racing_game | Full map and minimap Fields layer reading the same table | `docs/full_map.md` layer shows field colours |
| H5 | owner | Frame measurement of colour, low and billboard tiers | Decides the Frame default |
| **M1a** | farm | Right after F3 merges: full merge of racing_game; `FarmFieldLooks` pushed first in the chain. The farm's own layer stays as it is | The colour tier and the farm layer show the same crop and stage for every farm field (a test on the chain's answer against the farm's row); the farm's stage 4-7 shots still pass |
| **M1b** | farm | After F5: farm page reads moved into `field_detail_hook.gdshaderinc`; `RgFieldRegion`, `region_fields.h`, `farm_region.gdshaderinc`, the table part of `farm_ground`, the farm copy of the look table and loader, `farmgen crop_art` deleted; `field_region_host.gd` replaced by the upstream host; `farm_*` globals renamed `field_*` once | The farm's stage 4-7 shots (`field_region_shot.gd` plans `edges agree views perf year`, `farm_crop_shot.gd`, `farm_crop_real_shot.gd`) pass on the merged code |

Owner review stops: after F3, the season shots (April, June, August, October, real world, 2560 × 1440 and
1280 × 720) go to the owner before F4 starts; the same stop after F5.

F3 can ship alone. It fixes "fields are just grass" for both games at almost no cost, before any of the heavier tiers.

**M1a rule: vertex colour and the farm layer.** Between M1a and M1b both apply on the farm's terrain. The vertex
colour (F3) comes from the chain, and the chain asks `FarmFieldLooks` first, so under a farm field the vertex colour
is the farm's own crop and stage. The farm layer keeps drawing wherever it reaches. In the terrain shader the
decision is the farm layer's weight `farm_w`, from `farm_ground()`:

- `albedo = mix(vertex-coloured albedo, farm ground, farm_w)`.
- `farm_w` is 1 where the farm's id raster has a field texel inside its reach and fades to 0 at that reach (FR's
  6-8 km fade). It is 0 on roads and in racing mode (`farm_on == 0`).
- So the farm layer wins wherever it reaches, and the colour tier shows beyond it.

Both sides read the same chain, so the fade at the reach changes detail, not crop. The vertex colour is the look's
mean colour at 1 m, and the farm layer adds per-texel rows, tufts and work. Nothing new decides between them. M1b
removes the duplicate by moving the farm layer onto the shared table.

### 4.1 upstream.md after M1b

The "Field render" row changes from "Farm-field layer in the terrain shader (`farm_w`, `wrw`)" to:

| Area | Farm behaviour | Why |
|---|---|---|
| Field look and detail | `FarmFieldLooks` sits first in the look chain (player and NPC fields from the simulation); the farm's `field_detail_hook.gdshaderinc` reads work and crop pages | Fields are simulated in the farm; racing_game draws the default look |

Nothing else about fields stays a difference. The id raster, the table, the ground, the lid, the tufts, the look
table and the art are shared.

## 5. Risks and open questions

### Risks

| Risk | Effect | Handling |
|---|---|---|
| Frame GPU (H5 never run) | Low tier might cost 9-19 ms [AS] | Colour tier is the Frame default; H5 before any other default |
| Release id change | Stores re-derive; the playable snapshot needs a new bake | Owner question 5; layer opt-in by data so a snapshot can stay off |
| First-visit derive | Fields appear a few seconds late in new country | Request ahead of the car at Background priority; far reach capped (2.4) |
| Thin fields (FR stage 4) | 1,431 fields under 8 m wide partly missing at 4 m texels | Same as the farm; colour tier at 1 m vertices is actually better for them |
| Town pages in the raster | Up to 0.3 s per page off the main thread | A late page, not a frame; segment grid later (FR §16) |
| Rename `farm_*` → `field_*` | One noisy farm merge | Done once in M1b, by the farm side, with the farm's shots as the gate |
| Two bakes disagree on ids | A farm field drawn with the default look | Logged count in M1a; the farm re-bakes from the same release |
| Default looks judged by eye | Rounds of tuning | Contact sheets, owner review as a stop in F3 and F5 |

### Questions for the owner (each with a recommendation)

Owner answers, 2026-11-04 (through the planner), after each question. F1-F3 keep the layer opt-in by data
(`"fields"` absent = off) until the snapshot bake after the F3 review.

1. **Colour tier first?** *Recommendation:* yes. F3 alone puts every field in both games in season colour, at no
   GPU cost, before the heavier tiers.
   *Owner:* weather trends should drive the colours more than the season, though season colours describe it
   well. → 2.5, step F3b.
2. **racing_game default tier on desktop:** *Recommendation:* medium (lid + thin tufts). High is for screenshots.
   *Owner:* wants at least some settings with camera-facing 2D crops, possibly morphing to fake 3D, especially
   away from the camera; the 2D-3D change must not be very noticeable; coarse levels need not align exactly. →
   2.6, 2.7, step F5.
3. **Field rules outside Germany:** use `de.json` everywhere for now? *Recommendation:* yes, it only cuts blocks
   along tracks and hedges, which is not country-specific; regional rules when a region asks for them.
   *Owner:* does not know. `de.json` everywhere stays.
4. **Cropland without OSM fields** (much of the world): plain arable colour from WorldCover, or nothing?
   *Recommendation:* plain colour through the land class, no invented outlines (FARM-005).
   *Owner:* accepted for now.
5. **Release id change:** turn the fields layer on in the next playable snapshot, or keep the snapshot as is?
   *Recommendation:* on, with one re-bake, since the snapshot is where the owner saw the grass.
   *Owner:* map data may be rebuilt without asking, best before the owner opens the game. → on, with the G-4 pin
   bump, one bake into a new snapshot folder after the F3 review stop (1.3, 1.4).
6. **Crop rotation per piece:** pieces of one OSM block may grow different crops. *Recommendation:* yes, as real
   fields along a track do.
   *Owner:* even a single field may hold several crops if the player plants it so. → yes per piece for
   racing_game; the farm's multi-crop fields go through `has_detail` (3.1, 3.4).
