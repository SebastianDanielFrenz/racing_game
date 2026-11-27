# Grass traction

The game loads data/surfaces/surfaces.json rather than modifying the read-only
physics_sim surface table. Grass lambda_mu is 0.6. It was doubled from 0.42 to 0.84 (RACE-002),
reduced to 0.63 on 2026-10-05 after the owner found it "a bit too grippy now", and set to 0.6 on
2026-10-12 (owner decision: one uniform grass value for now; equal to dirt 0.6, the owner judges the
value by driving, and wet grass will multiply the dry value later). This scales longitudinal and lateral tyre friction; rolling resistance
stays 0.08. lambda_mu is relative to the tyre model's dry-asphalt friction, not
an absolute coefficient or guaranteed chassis acceleration.

Cenek, Jamieson and McLarin, *Frictional Characteristics of Roadside Grass Types*,
Table 4, measured locked-wheel braking from 35–45 km/h on hard underlying soil:

| Surface | Dry deceleration | Wet deceleration |
| --- | --- | --- |
| Clover | 0.21 g / 2.06 m/s² | 0.17 g / 1.67 m/s² |
| Long rye-grass | 0.36 g / 3.53 m/s² | 0.21 g / 2.06 m/s² |
| Short rye-grass | 0.38 g / 3.73 m/s² | 0.24 g / 2.35 m/s² |

Source: https://saferroadsconference.com/wp-content/uploads/2016/05/Peter-Cenek-Frictional-Characteristics-Roadside-Grass-Types.pdf

These are sliding-braking measurements, not optimum-slip powered acceleration
measurements. As a first-order traction estimate, a ≈ mu*g when all weight is
carried by driven tyres; driven-axle weight, transfer, rolling resistance,
aerodynamics, tyre slip and soil deformation change acceleration. The study's
lightly loaded tyre-drag numbers (0.68–0.80 dry) are explicitly unsuitable as
full-car friction values. The game grip is an owner-requested handling choice above the measured sliding
values, not a realism calibration.
No wet-grass weather switching is added by this change. Restart to load it.

## Soft ground (FARM-7)

`SessionConfig::soil_bearing_path` (data/soil_bearing.json, rg/soil_bearing.h) turns on physics_sim's soft-soil wheel law on the soft surface classes (dirt, field, grass, compacted, gravel, sand): the wheel sinks (Bekker), the compaction resistance joins the rolling drag and the Mohr-Coulomb thrust caps the tyre. Wetness = the class's environment `soil_moisture` / its field capacity, so rain softens the ground; with no weather it stays at field capacity. Friction stays with ConditionGrip (lambda_mu x wet factor) - the two do not overlap. Empty path = off, every hash as before. Farm side: docs/farm/soft_soil.md in farming_sim_hud. Measured on car_sedan, dirt: mean sinkage 0.019 m dry, 0.037 m after rain; speed lost coasting 4 s from 15 m/s 1.6 (no source), 5.4 (dry), 7.5 m/s (wet).
