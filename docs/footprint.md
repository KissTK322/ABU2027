# Robot footprint placeholder (S1)

## Semantics
- Planner clearance = `robot_radius + safety_margin` (`GridParams::footprintRadius`). The robot is a circle of that
  radius: a grid cell is free if the circle fits inside the allowed areas and misses the obstacles. Towers use the
  same radius, shrunk until the approach cells stay free (`Grid::towerInflation`).
- Exception: inside the Transfer Area window (area + 0.5 m) the check uses an axis aligned square of half-extent
  `robot_radius` (no margin), otherwise the 1.0 m area would have no free cell.
- Exact approach poses and climb stations use the plain circle (`poseValid`, flag `GridApproach::valid`).
- The ramp and stairs are connectors (waypoints from the field spec). Their 1.0 m width is not checked by the grid.

## Sweep (margin 0.05, router from start_A and start_B to every accessible POI and approach, both teams)
| robot_radius | clearance | result |
|---|---|---|
| 0.35 .. 0.40 | 0.40 .. 0.45 | all reachable |
| 0.41, 0.42 | 0.46, 0.47 | L2 spots and central_pillar unreachable (climb stations) |
| 0.43 .. 0.50 | 0.48 .. 0.55 | additionally Transfer Area, all L1 spots, L1_retry unreachable |

Margin sweep at radius 0.40: margin 0 .. 0.05 all reachable, 0.06 .. 0.10 L2 lost. The limits depend on the clearance
(L2) and on the radius alone (Transfer Area), not on the individual values.

Bottlenecks:
1. L2: `station_offset: 0.45` in `field_2027.yaml` (mechanism-dependent placeholder). The inside pose of a climb
   station sits 0.45 m from the L2 edge, so clearance must be <= 0.45.
2. L1: the 1.0 m Transfer Area on the 0.25 m grid. Cell centres lie 0.075 m off the area axis, so cells need
   `robot_radius <= 0.425`; with `robot_radius > 0.375` the cell row at y = -1.375 is lost (3 -> 2 `T` cells).
3. Not limiting: the 1.5 m L1 strip (clearance up to 0.75 m) and the 1.0 m ramp (not in the grid).

Exact approach poses are valid only up to radius 0.36 (central_pillar approach at 0.55 m: 0.135 + clearance <= 0.55
from radius 0.37; L1 spot approaches from 0.38). Routing still works above that because poses snap to cells.
Default = 0.30 (0.60 m square, set by the user 2026-12-21; before: 0.35 = 0.70 m, the biggest legal start size, rule 700 mm). The model ceiling is 0.40; moving the approach poses and dropping the
3-cell Transfer check would allow 0.39 (router maximum 0.40 minus 0.01).

Placeholder values live in `br_core/config/grid_params.yaml`: `robot_radius` (inscribed radius) and
`footprint_width = 2 * robot_radius` (square W x W). br_gz box size: `W = 2 * robot_radius = footprint_width`.
NOTE: the legal start limit is 0.70 m square (radius 0.35). Bigger values (up to radius 0.40) work in the model but are not legal at the start.

## Footprint-aware check (rectangle / rotating polygon)
A circle of the inscribed radius is exact for an axis aligned square in a straight corridor (needs w >= W + 2*margin)
and optimistic at corners and while rotating (corner reach W/sqrt(2) = 0.42 m for W = 0.60).
Square at the 1.0 m ramp: passes oriented if W < 1.0 - 2*margin = 0.90 m. Square in the 1.5 m strip: W < 1.4 m.
Cost: a per-passage width check (oriented rectangle along the connector legs) is cheap, O(legs) with no grid change.
A full oriented check in A* is not cheap: state grows from (i, j) to (i, j, yaw) (x4 to x8 cells, 8-connected
search becomes 3D), or the grid is built per yaw (4 grids per tier). Not implemented. The tracker is holonomic and
keeps yaw axis aligned in transit (design D3), so the circle model with the margin is adequate until the real
dimensions are known. If W > 0.9 m or the robot must rotate on the ramp, add the passage check.

## Dimensions to confirm
Length and width (stowed, deployed), height (stowed, deployed), lidar head height (= base_link height), wheel track,
chassis size in the start zone against the 700 x 700 x 700 mm rule, and the maximum extension during play (1400 x 1000
x 1200 mm).
