# Fields in both games: polygons, rendering and the look seam (plan, 2026-11-04)

Status: **plan only, nothing built.** It waits for the planner's and the owner's approval.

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
  - **Bundled with question 5.** Turning the layer on in the playable snapshot already re-derives the owner's
    store. If the owner says yes to that, the pin bump (the geo2map fix plus b08a6ba) is taken in the same change,
    so the store re-derives once, not twice. Until then the fix waits on its branch.
  - Measured on the Hessen store [M]: no field contains a whole tile. The largest is 2.13 km² (a tile is 1.05 km²),
    and the three LargeArea fields checked in F1 cover none. The piece gap (b) is the one that shows in this region.

### 1.4 Cost of turning the layer on

- **Release id.** It changes when the layer joins the release, as it did for `render_classes "served"`. Existing
  stores re-derive the new layer, and the playable release snapshot needs a re-bake. Owner question 5. Measured
  in F1 at pin 4700f5f [M]: `world_config_rhein_main_hessen.json` 2388fb0c…5fbf, the same config with `"fields":
  true` 8a30417e…2c55. F1 therefore ships the layer in its own config, `world_config_rhein_main_hessen_fields.json`,
  with its own derived folder `baked_fields`; the shipped configs keep their id. If the owner turns the layer on
  in the snapshot, the geo2map pin bump for G-4 (the fields fix plus b08a6ba) goes into the same change, so the
  store re-derives once (section 1.3 G-4).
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

### 2.4 racing_game specifics

- **Far level capped by data.** The far id level (16 m texels) is limited to `field_render.far_reach_m`, 3 km [AS],
  in racing_game, so the first-visit derive stays near 6 × 6 + a ring of tiles. Beyond it the land class colour
  shows (FR already fades to the terrain's own colour between 6 and 8 km).
- **Floating origin.** FR's `farm_origin_tile` / `farm_origin_local` scheme comes along unchanged.
- **Weather.** Wetness per field comes from the row. racing_game's default source writes the surface condition of
  the field land class from `ps::environment` (V8), the same `wr` the terrain uses, so a field does not darken twice.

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
- **Player (claimed) fields:** `has_detail = true` plus the field's mean state. The upstream shaders then call the
  detail hook, which the farm fills with its work and crop page reads.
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
| F4 | racing_game | Low tier: id raster from `FieldIndex`, table upload, ground include + soil arrays, `graphics.field_detail` | FR's edge census and near/far agreement on the real store; GPU on/off at 1080p and 8.3 Mpx |
| F5 | racing_game | Medium/high: lid + tufts on the table path, `tools/cropgen`, detail hook stub | Contact sheet; FR's picture checks that do not need pages; tuft and lid ceilings |
| F6 | racing_game | Full map and minimap Fields layer reading the same table | `docs/full_map.md` layer shows field colours |
| H5 | owner | Frame measurement of colour and low tiers | Decides the Frame default |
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

Planner, 2026-11-04: the recommendations for questions 1, 2, 3, 4 and 6 are the defaults until the owner overrules
them. Question 5 waits for the owner before any snapshot re-bake. F1-F3 keep the layer opt-in by data
(`"fields"` absent = off).

1. **Colour tier first?** *Recommendation:* yes. F3 alone puts every field in both games in season colour, at no
   GPU cost, before the heavier tiers.
2. **racing_game default tier on desktop:** *Recommendation:* medium (lid + thin tufts). High is for screenshots.
3. **Field rules outside Germany:** use `de.json` everywhere for now? *Recommendation:* yes, it only cuts blocks
   along tracks and hedges, which is not country-specific; regional rules when a region asks for them.
4. **Cropland without OSM fields** (much of the world): plain arable colour from WorldCover, or nothing?
   *Recommendation:* plain colour through the land class, no invented outlines (FARM-005).
5. **Release id change:** turn the fields layer on in the next playable snapshot, or keep the snapshot as is?
   *Recommendation:* on, with one re-bake, since the snapshot is where the owner saw the grass.
6. **Crop rotation per piece:** pieces of one OSM block may grow different crops. *Recommendation:* yes, as real
   fields along a track do.
