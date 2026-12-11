# ABU Robocon 2027 "The Pursuit of Mustika Nusantara" - Rulebook Summary for Autonomous Robot Programming

Source: Official Rulebook V1.1 (Oct 2026), 31 pages, `tpa.or.th/robot/files/2027/ABU-Robocon-2027-Rulebook.pdf`.
Page numbers are printed page numbers. Cross-check: `github.com/thanratanak/robocon2027_field` (README + `scripts/generate_field.py`), which says it was built from Rulebook V1.1 **and the separate Appendix V1.1** (which I could NOT access; see "Ambiguities").

**Confidence legend:** [R] = stated in rulebook text; [F] = read from rulebook figure (Fig. 2/3/4, partly dimension labels); [G] = taken from the community repo (claims Appendix drawings) and consistent with the rulebook labels but not verifiable from the rulebook alone.

## 0. Coordinate frame used in this document

Same as the community sim, so numbers can be compared directly:
- Origin = field centre on the ground (z = 0 at Ground Area surface). Units metres.
- **+x toward Blue side, -x toward Red side**. **+y toward the Mustika Pillar end** (Storage Areas at +y); **-y toward the Start/Retry Zones and Ground Shared Area**. z up.
- Field is 11.0 x 11.0 m, measured to the inner face of the boundary fence, so x,y in [-5.5, 5.5].
- Red/Blue mirror: (x, y, z) -> (-x, y, z). The whole field is mirror-symmetric about the Center Divider (x = 0). (Fig. 3 / Fig. 4 view: Red left, Blue right, Storage top.) Mustika Pillar and Ground Shared Area sit on the x = 0 divider.
- A different frame (corner origin) is: x' = x + 5.5, y' = y + 5.5.

## 1. Field layout

### 1.1 Overall [R: p.7-9 definitions; Fig. 2 p.7]
- Game Field 11000 x 11000 mm. Surrounded by Game Field Boundary fence (brown). Center Divider fence along x = 0 on Ground Area and Level 1 (Red/Blue team areas). L1 Perimeter Barrier along outer L1 edges.
- Three tiers: Ground (z = 0), Level 1 (L1, top z = 0.600), Level 2 (L2, top z = 0.900). Tolerance +/-5% on dimensions (13.2, p.29).
- Detailed drawings are in a separate **Appendix document** (not read) (p.6, 13.6).

### 1.2 Tier / structure table
| Item | Size / height | Position (this frame) | Src |
|---|---|---|---|
| Ground Area | z = 0, 11x11 m | x,y in [-5.5,5.5]; Red x<0, Blue x>0 | R |
| Level 1 platform | 6000x6000 mm, top 600 mm above ground | x,y in [-3,3] (centred) | R size; G position (consistent with "2500" label = (11-6)/2) |
| Level 2 platform | 3000x3000 mm, top 300 mm above L1 (900 above ground), no stairs/ramp, BR climbs from any L1 position | x,y in [-1.5,1.5], z top 0.9 | R size; G position |
| Central Pillar (on L2) | H 800, dia 270, receptacle dia 180, depth 100; top of pillar z = 1.70 | (0, 0) | R dims, G position |
| Mustika Pillar (ground) | H 500, dia 270, receptacle dia 180 depth 100; top z = 0.50 | (0, +4.25) | R dims; G position (centre of its 1000x1000 shared area; repo notes it is "looks centred") |

### 1.3 Ground-level zones (per team; Blue shown, Red = mirror x -> -x)
| Item | Size | Extents (Blue) | Src |
|---|---|---|---|
| Start/Retry Zones (2 per team) | 700x700 each (adjacent, ~100 mm gap), one for TR and one for BR (team's choice) | x 4.0..4.7 and 4.8..5.5, y -5.5..-4.8 (in the -y corner next to boundary). Centres (4.35,-5.15) and (5.15,-5.15) | size R; position G (Fig. 2/3 show them in that corner) |
| Storage Area | 1000x2000 (exclusive), holds the team's 20 Earth Blocks | x 3.5..5.5, y 4.5..5.5 (in the +y corner, long side along the boundary). Centre (4.5, 5.0) | size R; position G; Fig 2 labels 1000/2000 agree |
| Ground Shared Area | 1200x1200, holds 5x5 grid with 12 Sky Blocks | centre (0, -4.25), x,y +/-0.6 | size R; position G |
| Mustika Pillar shared area | 1000x1000 around the pillar | centre (0, +4.25) | size R; position G |
| Center Divider on ground | fence on x = 0, openings at shared areas | gaps in the divider at y ~ -4.85..-3.65 (Ground Shared) and 3.75..4.75 (Mustika area); also gaps at the ends? G shows wall segments y -5.5..-4.85, -3.65..-3.0, 3.0..3.75, 4.75..5.5 (under L1 the divider is replaced by L1 structure) | G |
| Game Field Boundary | fence, 50 mm wide x 100 mm tall | outside +/-5.5 | G |

Note: the 2000 mm Storage Area is 11000/2 - 3500 .. 5500: stored in the far corner, 2.0 m of its length along the x axis (x from 3.5 to 5.5), 1.0 m along y.

### 1.4 Level 1 details
| Item | Size | Position (Blue; Red mirrored) | Src |
|---|---|---|---|
| L1 Retry Zone (1 per team) | 700x700 | Blue x 1.5..2.2, y 2.27..2.97 (centre (1.85, 2.62)); Red x -2.2..-1.5 | size R; position G (Fig. 3 shows it at the +y edge next to the divider) |
| Transfer Area (1 per team) | 1000x1000 flat area at L1 height (z = 0.6) at the L1 boundary, on the outer side of L1 | Blue x 3.0..4.0, y -1.8..-0.8, z 0.6 (centre (3.5,-1.3)). Red mirrored: x -4.0..-3.0 | size R; position G; Fig 2 (orange/cyan tile between stairs and ramp) |
| Stairs (Ground -> L1) | 3 steps, each 300 (length) x 1000 (width) x 150 (height) | Blue x 3..4, y -2.7..-1.8, leading up (+y) to the Transfer Area | R; position G |
| Ramp (Ground -> L1) | 3500 mm long, 1000 wide (inferred), rises 600 mm; slope = atan(0.6/3.5) ~ 9.7 deg | Blue x 3..4, from y = -0.8 (z 0.6, at Transfer Area) down to y = +2.7 (z 0) | length R; rest G. Same label also in Fig. 2 ("3500 mm") |
| Building Spots, L1 | green 500x500 squares (built-in tolerance) | corners: (+/-2.72, +/-2.72) (4 spots; each 2.47..2.97 etc.) and **L1 Shared**: (0, +/-2.72) (2 spots straddling the divider) | size R; position G (Fig 3 shows 4 corner spots + 2 shared spots at +/-y end on the divider) |
| L1 Shared Area | 1000 x 750 area on the red/blue boundary at the +y and -y ends of L1 containing the shared Building Spot | centre (0, +/-2.595), x -0.5..0.5, y 2.22..2.97 / -2.97..-2.22. (Fig. 2 labels "1000" and "750") | G+F |
| Building Spots, L2 | green 500x500, all shared (L2 Shared Area = entire L2) | corners of L2: centres (+/-1.25, +/-1.25) (x or y in 1.0..1.5) | size R; position G (Fig 3 shows spots in the 4 corners) |
| L1 Perimeter Barrier | 30 x 50 mm barrier on outer L1 edge, open at both Transfer Areas | edge of L1 at +/-3.0 | G; function R |
| L1 / L2 Side Wall | vertical sides of platforms (L1 side: 600 mm tall wall; L2: 300 mm tall step from L1) | | R |
| Center Divider on L1 | fence on x = 0 except L1 Shared Areas and L2 | segments y -2.22..-1.5 and 1.5..2.22 | G |

Summary of Building Spot count: L1 = 4 exclusive (2 per team: the two corners on each team's half) + 2 shared; L2 = 4 shared. (Counts from figure; **exact per-team count of L1 exclusive spots (2 each) comes from figure + repo, not from rulebook text**.)

L1 Retry Zone usable only if BR has completely entered L1 at least once during the match (5.3.1, p.17).

### 1.5 Which structures are on which side
Per team: the Transfer Area, stairs and ramp are on the **outer** L1 side (Blue x>3, Red x<-3) at y in [-2.7, 2.7]. Stairs start at the -y end (toward the Start/Retry zones and Ground Shared Area), Transfer Area is next to the stairs, ramp rises toward the Transfer Area from the +y end (near Storage Area and Mustika Pillar). Stairs are at the Start/Retry end; ramp descends toward the Storage end (G). [Fig 2 and Fig 3 visually agree: Red stairs bottom-left, ramp top-left, red Transfer tile between.]

## 2. Game objects

| Object | Dimensions | Weight | Count / owner | Material | Src |
|---|---|---|---|---|---|
| Earth Block | cube 350x350x350 mm (+/-5%) | ~600 g (+/-20%) | **20 per team** (colour Red or Blue per team; "refer to Appendix") | 3-layer corrugated cardboard | R p.8, p.31 |
| Sky Block | cube 200x200x200 mm (+/-5%), **red on one side, blue on the other** | ~220 g (+/-20%) | **12 total, shared**, in Ground Shared Area | 3-layer corrugated cardboard | R p.8 |
| Mustika | sphere ~210 mm dia (Mikasa V300W volleyball, size 5, circumference 65-67 cm) | 260-280 g | 1 on Mustika Pillar at a time; organiser refills (extras exist) | synthetic leather, yellow/blue | R p.9, p.31 |

### Initial placement
- **Earth Blocks:** teams place them themselves during 1-minute setup into their Storage Area; may stack up to **2 high per column**; all columns must be completely inside the Storage Area (4.1.3, p.14). Layout (which columns, orientation) is team's choice. Footprint check: 1000x2000 area fits about 2x5 columns of 350 mm => 10 columns x2 high = 20 blocks exactly (e.g. repo uses 10 columns of 2 at x = 3.7+0.4i, y = 4.775 / 5.225).
- **Sky Blocks:** placed by the organiser before setup in the Ground Shared Area, **5x5 chessboard grid, cells (r+c even), exact centre (3,3) empty**, 12 blocks (4.1.4, p.14, Fig. 4 p.15). Grid cell pitch = 1200/5 = 240 mm if the grid fills the area, or 200 mm if it is the 1000 mm interior - **ambiguous** (see section 7). Repo uses 200 mm pitch.
- Colour layout (Fig. 4, mirror-symmetric under 180 deg rotation about the centre, i.e. Red/Blue swapped across x): each occupied cell shows two half-colours split along one axis (the block lies on its side, red/blue halves visible from above). Reading Fig. 4 (rows top = +y, columns left = -x/Red side):

| Row \ Col | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| 1 (y +) | R top / B bottom | empty | R left / B right | empty | B top / R bottom |
| 2 | empty | B left / R right | empty | B left / R right | empty |
| 3 | B top / R bottom | empty | **centre empty** | empty | R top / B bottom |
| 4 | empty | R left / B right | empty | R left / B right | empty |
| 5 (y -) | R top / B bottom | empty | B left / R right | empty | B top / R bottom |

Cell centre (this frame, 200 mm pitch as in repo): x = (col-3)*0.2, y = -4.25 + (3-row)*0.2. My reading matches the community repo's `SKY_LAYOUT` for all 12 cells. (Rows 1 and 5: Fig 4 row positions confirmed visually from the extracted image.)
- **Mustika:** on the Mustika Pillar (0, 4.25) at match start (4.1.5).
- Fig. 1 (p.6) shows a few Earth Blocks near the Red Storage Area but this is illustrative.

## 3. Scoring, sequencing, auto phase, limits

### 3.1 Match [R: 3.1, 4.2, 9.1]
- 3 minutes (180 s), red vs blue, no early end even if Mustika is enshrined. Winner = higher total at the buzzer. Score evaluated from the final state at the buzzer.
- Setup: 1 minute on the field before the start; both robots completely inside the two Start/Retry Zones (nothing, incl. sensors/grippers, beyond the zone's vertical boundary). Which zone holds TR vs BR is the team's choice. 3 team members + up to 3 pit crew in setup (4.1.6).
- Start by referee buzzer/whistle (4.2.1).

### 3.2 Points [R: Sec. 8, p.22-23]
| Task | Points |
|---|---|
| Block (Earth or Sky) delivered by TR into Transfer Area (released by TR and wholly inside 1000x1000 area); only once per block, stays even if BR takes it | 5 |
| Earth Block, bottom layer on L1 / L2 Building Spot | 10 / 20 |
| Earth Block, middle (second) layer L1 / L2 | 20 / 40 |
| Sky Block, top layer, correct team colour facing up, L1 / L2 | 40 / 80 |
| Mustika enshrined on Central Pillar (stable at buzzer; only first enshrined Mustika is valid; requires Sanctuary Mandate) | 250 |

- Maximum tower value: L1 = 70, L2 = 140 (earth+earth+sky). A "Complete Tower" = exactly 2 Earth Blocks + 1 Sky Block, in that order, on one 500x500 Building Spot.
- Earth Block points belong to the team that placed it; Sky Block points belong to whichever team's colour faces up (flipping steals the 40/80 only) (8.3).
- Nothing scores if still touched/gripped/supported by a robot at the buzzer (4.6.3, 8.6.1), if not lifted/carried (dragged/pushed) (8.6.4), out of sequence (8.6.2), or knocked off the spot (8.6.3).
- Tie-breakers (9.3): Mustika enshrined > more own-colour Sky tops > more blocks on L2 > more blocks on L1 > judges.

### 3.3 Sequencing constraints
1. TR harvests Earth Blocks (Storage Area) and Sky Blocks (Ground Shared Area), carries to the Transfer Area (L1 side), max 3 blocks (3.4).
2. TR may hand directly to BR or place on the floor inside the Transfer Area. BR may touch only objects inside the Transfer Area (including airspace) (4.4.3). Contact between robots is allowed only at portions within the Transfer Area boundary.
3. BR carries max 2 blocks, builds towers on L1 / L2 Building Spots: Earth, Earth, then Sky (colour up = own).
4. Sanctuary Mandate: >= 2 Complete Towers standing simultaneously, at least one in a Shared Area (L1 Shared or L2 Shared Spot). Once met it stays met permanently (3.6.2). **TR may take the Mustika only after the mandate is met** (4.5.1, 3.6.7).
5. TR takes the Mustika from the Mustika Pillar, hands it **directly** to BR in the Transfer Area (must not touch the floor; TR releases it only when BR supports it). BR takes it to the Central Pillar on L2 (centre). A robot carrying the Mustika cannot carry any block. One Mustika per team at a time.
6. Placing a Sky Block on a tower in the L2 Shared Area needs BR physically on L2 (3.5.4).
7. Sky Block flipping on any tower is allowed (steal); lift only to flip and return to the same tower (3.5.8).
8. Blocks must be lifted and carried; no pushing/dragging along the floor (3.5.3, 4.4.1).

### 3.4 What is autonomous / manual [R: Sec. 11]
- **BR must be fully automatic** (11.3). It is started only by a team member pressing a start switch (on the robot or an excluded activation device) at the start signal or when a retry is acknowledged; no manual input afterwards (11.19, 4.2.4).
- **TR may be manually or automatically controlled** (11.2).
- There is **no separate autonomous phase**; the whole 3 minutes is one period. Only BR is required to be autonomous.
- BR must have a remote **Freeze/Resume** (pause all actuators), usable only when referee instructs/permits; not counted as manual intervention (11.4).
- **TR and BR must not communicate** with each other during the game (11.11). BR may use its own onboard sensors to observe the field, objects and other robots. No person/device may send information to BR except start switch and Freeze/Resume. Radio limited to Wi-Fi, Zigbee, Bluetooth (11.9). Venue RF quality not guaranteed (11.10).
- Practical consequence: BR cannot be told by TR when/where a block was delivered; it must detect objects in the Transfer Area by its own sensing.

### 3.5 Robot limits [R: Sec. 10-12]
| Item | Limit |
|---|---|
| Robots per team | exactly 2: 1 TR + 1 BR (11.1) |
| Start size each | within 700 x 700 x 700 mm (L x W x H) (11.5) |
| Max extended size during game (each) | 1400 x 1000 x 1200 mm (11.6, 11.7) |
| Total weight of both robots (incl. batteries, controllers, cables) | <= 60 kg (11.8); setup-only laptops/start buttons excluded and must be removed before start |
| Carry limits | TR 3 blocks, BR 2 blocks, Mustika alone (3.4, 6.4) |
| Power | batteries, compressed air (<=600 kPa, approved container), elastic force only (11.12, 11.15); battery nominal <=24 V (series total), circuit voltage <=42 V (11.13/11.14); no lead-acid, no sealed-adhesive batteries, no unsafe lasers (Class 1/2 IEC 60825-1 only) (11.16) |
| Safety | hardwired red emergency STOP on each robot (no remote e-stop) (12.2); no flying mechanisms/drones (12.6); suction allowed if no residue/damage (11.18) |
| Team | 3 students + 1 instructor; up to 3 pit crew (Sec. 10) |
| Transport box | max 1500 x 800 x 900 mm, <=180 kg (11.17) |

### 3.6 Retry and penalties [R: Sec. 5-7]
- **Retry** (5.1-5.3): team calls "Retry" (leader raises hand and shouts, referee acknowledges). Robot(s) go back by hand to their zone: **TR always to Start/Retry Zone; BR to Start/Retry Zone or L1 Retry Zone** (L1 Retry Zone only if BR has completely entered L1 at least once). Blocks held at the time may be retained; Mustika held must be removed from the field (Pillar refilled). Objects already correctly on Building Spots / Transfer Area floor stay. Robot restarts immediately after acknowledgment (BR via start switch). No score penalty is given for a retry in the rulebook (only time lost).
- **Forced Retry** called by referee for: area violation (TR crossing into L1 beyond Transfer Area or L2; any robot entering opponent's Team Area except shared areas), dropping a Sky Block, a Sky Block leaving the Ground Shared Area without being lifted/carried, Sky Block touching floor outside Ground Shared / Transfer Area / Building Spot (even while held), out-of-sequence placement, carry-limit violation (surplus block invalid), interfering with opponent in shared areas, causing a tower to collapse/displace (tower restored by referees), displacing an enshrined Mustika, moving a Sky Block lifted for a flip onto another tower, dropping a lifted Sky Block (Sec. 6).
- **Failure** (no forced retry): an Earth Block touching the floor outside the Storage Area, Transfer Area or a Building Spot (even if held), or placed out of sequence; block becomes invalid and is removed; transfer points already awarded remain (5.1.4).
- **Mustika dropped** at any time (incl. during handover) -> invalid, removed, Pillar refilled (6.2).
- **Disqualification (score 0):** intentional damage, safety violations, unsportsmanlike conduct (incl. intentional invalidation of Sky Blocks), touching robots/field/objects without referee permission or retry (Sec. 7).
- Area violations are judged by the **vertical projection** of any part of a robot (4.3.3).

## 4. Navigation-relevant data

- **TR** may drive anywhere on the Ground Area of its own side + the shared areas (Ground Shared Area, Mustika Pillar shared area) and enter its Transfer Area (L1 level, reached via stairs or ramp). Forbidden: anywhere else on L1 or L2 (vertical projection counts, including mechanisms). Any robot entering the opponent's team area (other than shared areas) = Forced Retry (6.1.2).
- **BR** may go to the Transfer Area, L1 (own half and L1 Shared Area spots), L2. It may touch the ground only during retries or while going from ground to L1 via ramp/stairs.
- **Level changes:**
  - Ground -> L1: ramp (3500 long, 600 rise, ~9.7 deg, 1000 mm wide) or 3 stairs of 150 mm rise / 300 mm tread / 1000 wide, both on the outer side of L1, joined by the Transfer Area at the top (z = 0.6).
  - L1 -> L2: no ramp/stairs, 300 mm vertical step; BR must climb (any side of L2).
  - L1 side walls 600 mm tall (no way down except at the transfer/stairs/ramp column); L1 perimeter barrier 30x50 mm.
- **Fences:** Game Field Boundary (50x100 mm), Center Divider on x = 0 (30x50 mm, with openings at the shared areas - Ground Shared Area, Mustika Pillar area, L1 Shared Areas, L2; openings per repo). Brown colour (100-62-0).
- **Obstacles:** Mustika Pillar (dia 270, 500 high) at (0, 4.25) with Mustika on it; Central Pillar (dia 270, 800 high above L2) at (0, 0) on L2 - the centre of L2 is blocked; blocks stacked in Storage Area; opponent robots (collision risk in shared areas = forced retry if interfering).
- **Shared (contested) spots:** Ground Shared Area (0,-4.25), Mustika Pillar area (0,4.25), L1 Shared Area spots (0,+/-2.72) on L1, all four L2 corners (+/-1.25, +/-1.25). On L1 the L1 Shared Spots straddle the divider at the +y and -y ends of the L1 platform.
- **Colours for vision/line sensing (Sec. 14, RGB):** Ground Red 240-210-210, Ground Blue 170-210-230, Ground Shared 245-240-200; Start/Retry Zone Red 223-34-34 / Blue 50-0-255; Storage same as ground colour (official) though figures show strong red/blue; L1 Red 235-180-160 / Blue 150-215-220; Stairs Red 235-180-160 / Blue 150-215-220; Ramp Red 200-150-140 / Blue 130-180-200; Building Spots (L1 and L2) 40-100-50 (green); L1 Shared 245-240-200; Transfer Area Red 245-170-60 / Blue 60-170-245; L1 perimeter barrier, L1/L2 side walls, L2 area 190-190-185 (grey); L1 Retry Zone same as Start/Retry colours; Mustika Pillar and Central Pillar 100-62-0 (brown, PVC dia 270 with wooden cap); boundary and Center Divider 100-62-0.
- Ground surface: plywood with water paint; Mustika is a volleyball (yellow/blue).

## 5. Coordinates quick table (this frame, metres; Blue side shown, Red = (-x, y))

| Feature | x | y | z (surface) | Note |
|---|---|---|---|---|
| TR/BR Start/Retry Zone A centre | 4.35 | -5.15 | 0 | 0.7x0.7 (G) |
| TR/BR Start/Retry Zone B centre | 5.15 | -5.15 | 0 | 0.7x0.7 (G) |
| Storage Area centre | 4.5 | 5.0 | 0 | 2.0 (x) by 1.0 (y) (G) |
| Ground Shared Area centre | 0 | -4.25 | 0 | 1.2x1.2 |
| Sky grid cell (r,c) centre | (c-3)*0.2 | -4.25+(3-r)*0.2 | 0 | 12 occupied cells |
| Mustika Pillar | 0 | 4.25 | top 0.50 | dia 0.27 |
| Stairs (3 steps) | 3..4 (centre 3.5) | -2.7..-1.8 | 0.15, 0.30, 0.45 | step 0.3 deep |
| Transfer Area centre | 3.5 | -1.3 | 0.6 | 1.0x1.0 |
| Ramp | 3..4 | top y=-0.8 (z 0.6) to bottom y=2.7 (z 0) | 0..0.6 | length 3.5 |
| L1 platform | -3..3 | -3..3 | 0.6 | |
| L1 Retry Zone centre | 1.85 | 2.62 | 0.6 | 0.7x0.7 |
| L1 exclusive Building Spot centres | 2.72 | +2.72 / -2.72 | 0.6 | 0.5x0.5 (also -2.72, +/-2.72 for Red) |
| L1 Shared Building Spot centres | 0 | +2.72 / -2.72 | 0.6 | 0.5x0.5 |
| L1 Shared Area (grey region) centre | 0 | +/-2.595 | 0.6 | 1.0 (x) x 0.75 (y) |
| L2 platform | -1.5..1.5 | -1.5..1.5 | 0.9 | |
| L2 Building Spot centres | +/-1.25 | +/-1.25 | 0.9 | 0.5x0.5 (all shared) |
| Central Pillar | 0 | 0 | top 1.70 (0.8 above L2) | receptacle dia 0.18 depth 0.10 |

## 6. Ambiguities / items I could not read
1. **Appendix V1.1 not available** (separate document, "published separately", p.6; 13.6). The rulebook says all detailed dimensions are in it. The coordinates above for platforms, spot positions, retry zones, stairs/ramp/Transfer Area location and Storage corner offset are **not stated in the rulebook text**; I took them from the figure labels (Fig. 2 shows 11000, 6000, 3000, 3500, 2500, 2000, 1900, 1200, 1000, 750, 700, 650, 600, 500, 300, 800 mm, but without clear anchoring) and from the community repo, which claims to use the Appendix. Verify against the Appendix.
2. Fig. 2 dimension labels with unclear meaning: "650 mm" (near the Blue ramp end / stairs), "2500 mm" (probably boundary-to-L1 offset = (11-6)/2), "1900 mm" (probably stairs 3x300 + Transfer 1000), "1000 mm" next to Start/Retry zone area and next to L1 near Transfer.
3. Ground Shared Area: rulebook says 1200x1200 area with a **5x5 grid** holding 12 Sky Blocks of 200 mm. A 5x5 grid of 200 mm cells is only 1000 mm, so cell pitch might be 200 mm (grid 1000 inside the 1200 border) or 240 mm. Figure 4 shows an outer border around the grid. Repo uses 200 mm pitch with a 100 mm border; check the Appendix. Sky Block initial orientation: figure shows blocks lying with red/blue halves split in each cell; whether blocks sit "on their sides" or the figure is a schematic is not stated.
4. Mustika Pillar position: rulebook says the 1000x1000 shared area is "around" the pillar, presumed centred at (0, 4.25) (between boundary 5.5 and L1 edge 3.0 centre = 4.25); the repo flags this as an assumption too.
5. Count/position of L1 Building Spots per team (2 exclusive + shared) is from figures (Fig. 3) not text. The rulebook says "L1 (exclusive and shared) and L2 (all shared)".
6. "Start of the match: 3.3.1 TR and BR must be within Start/Retry Zones" vs retry: a block 'out of sequence' = Failure or Forced Retry (Earth Block -> Failure, no retry; Sky Block -> Forced Retry) - treat as stated, wording is split between 5.1.4 and 6.3.
7. The rulebook never says how a robot self-localises; no markers/lines are specified apart from the colour table in Sec. 14. No lighting, no AprilTag/ArUco data given.
8. Block colours for Earth Blocks "refer to Appendix" - not stated in the rulebook.
9. Tower collapse by own robot: Forced Retry regardless of intent (6.6.1); referees restore tower. No numerical penalty points exist anywhere in the rulebook (only forced retry / invalidation / DQ).
10. Fig. 1 (p.6) shows a few loose cubes outside the field; assumed illustrative.
