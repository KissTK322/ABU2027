# field_2027.yaml schema (design D3.1)

All coordinates are metres/radians in the field frame (`map`): origin at the field centre on the ground,
+x toward Blue, +y toward the Mustika Pillar end. The file is written for **Blue**. `FieldSpec::load(path, Team::Red)`
mirrors every coordinate `(x, y, yaw) -> (-x, y, pi - yaw)` (yaw wrapped to (-pi, pi], rect min/max swapped).

## Provenance (mandatory on every entry)
- `src`: `R` rulebook text, `F` rulebook figure, `G` community repo `robocon2027_field`, `D` design/mechanism placeholder.
  `R+G` = dimension from the rulebook, position from the community repo.
- `src: R/appendix` = confirmed by the official Appendix V1.1 (`docs/appendix_findings.md`, 2026-12-06).
- `verified`: `true` for `[R]` values and for `R/appendix` entries. Everything else (G/F/D) stays `false` until
  checked against the Appendix or a survey (task T19). Never set `true` for a value that came only from the community repo.
- POIs: `pose` is the confirmed centre; `approach` poses are mechanism-dependent, flagged `approach_verified: false`
  (the loader reports them in `unverifiedItems()` as `poi:<id>.approach`).

## Sections under `field_spec:`
| key | content |
|---|---|
| `tiers` | `ground`, `L1`, `L2`: `z`, `region` (a shape; L1 is a `union` of the platform and the Transfer Area) |
| `areas` | map id -> shape + `tier`, optional `shared`, optional `no_turn: true` (not a floor area, the robot keeps its yaw inside and drives in straight); where the BR's vertical projection may be (RS 4) |
| `obstacles` | list: `id`, `tier`, shape, optional `h` (m above the tier surface), `note` |
| `pois` | list: `id`, `type`, `tier`, `pose [x,y,yaw]`, optional `shared`, `accessible` (false = opponent spot), `approach [[x,y,yaw],...]`, `place_from`, `earth_from` |
| `connectors` | `kind: drive` (`waypoints`, optional `hold_yaw: true`: no yaw change from the 2nd last to the last waypoint, for a ramp) or `kind: mech` (`action`, `cost_s`, `from_pose`/`to_pose` or `generator: L2_edge` + `station_offset`, `station_spacing`) |
| `constants` | name -> `{value, src, verified}` scalar dimensions (`spot_size`, ...) |

Shapes: `{type: rect, min: [x,y], max: [x,y]}`, `{type: circle, c: [x,y], r: m}`,
`{type: segment, a: [x,y], b: [x,y], w: full_width_m}`, `{type: union, parts: [shape, ...]}`.

## Rules for editing
- Approach poses, `station_offset` and `cost_s` are mechanism-dependent placeholders (marked in comments).
- POI ids are unique. `building_spot` POIs become the spots of `WorldState` (10 expected: 4 L1 exclusive, 2 L1 shared, 4 L2).
- Run `colcon test --packages-select br_core --ctest-args -R field_yaml` after any edit (`build/br_core/test_field_yaml` prints the unverified items).
- `grid_params.yaml` holds the grid resolution, robot radius, safety margin and per-tier origin/size (design D3.2).

## Notes from T4/T5
- L1 floor is 5940 x 5940 (+/-2.97): the 6000 dimension is to the OUTER face of the 30 mm barrier. The barrier opening at
  the Transfer Area is the strip `transfer_gate` x 2.97..3.0 (part of the L1 region and of the areas).
- Placeholder fixes: L1 approach poses moved inside the legal area for the 0.40 m footprint (corner spots: (2.55, -/+2.05)
  facing the spot and (2.05, -/+2.55) now facing +x instead of -x; shared spots (0.55, -/+2.55)). Climb `station_offset`
  0.45 is kept: the exact pose is valid, its grid cell is snapped (D3.4).
- Grids: `time_model.yaml` holds the D8.4 motion/handling defaults read by `TimeModel::load`.
