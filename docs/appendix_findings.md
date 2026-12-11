# ABU Robocon 2027 Appendix V1.1 - findings (checked 2026-12-06)

Headline: the official **Appendix V1.1 was found and read** (10 pages, dated Oct 2026). It is NOT on tpa.or.th; it is on the Indonesian organiser site. It confirms every repo/figure-sourced coordinate in `rulebook_summary.md` that I checked. No numeric corrections were needed. A few "inferred" items are now sourced, and some ambiguities are resolved. Local copies: `/tmp/br_build/abu_appendix/` (`appendix.pdf`, `rulebook.pdf`, `redline.pdf`, rendered pages in `img/`).

## 1. Sources

| Source | URL | Contains | Opened? |
|---|---|---|---|
| Official organiser site, Rulebook page | https://aburobocon2027.id/rulebook/ | Three downloads: Rulebook V1.1, **Appendix V1.1**, Rulebook V1.1 Redline | Yes |
| **Appendix V1.1 (official)** | https://aburobocon2027.id/download/837/ (file `ABU_Robocon_2027_Appendix_V1.1-1.pdf`, 522 KB, PDF created 2026-10-20) | Sec 2 game objects; Sec 3 field drawings (Figs 3.1-3.10: overall plan, ground area, L1, L2 and pillars, side views, fences) plus a block photo/purchase page. Downloaded, text-extracted and every figure page viewed. | Yes |
| Rulebook V1.1 (official) | https://aburobocon2027.id/download/833/ | Same file as the tpa.or.th copy (md5 identical, 31 pp, created 2026-10-20) | Yes |
| Rulebook V1.1 Redline | https://aburobocon2027.id/download/843/ | Change list vs V1.0 (terminology, Sec 6/7 rewrite, Sanctuary Mandate = 2 towers, uncoloured cardboard blocks, no L1-L2 stairs) | Yes, header and change table only |
| Official FAQ page | https://aburobocon2027.id/faq/ | Only a question-submission form; **no Q&A published yet** | Yes |
| Official News page | https://aburobocon2027.id/news/ | 2026-11-24: technical questions open from **Dec 13**, "FAQ 1 will be announced shortly". 2026-10-06: weight correction (total 60 kg), "Appendix - Earth & Sky Block" PDF (https://aburobocon2027.id/wp-content/uploads/2026/10/Appendix-Earth-Sky-Block.pdf, same photo page as the last page of Appendix V1.1). No newer rulebook revision listed. | Yes (page text; the extra PDF link was not separately downloaded) |
| Official "technical" page | https://aburobocon2027.id/technical/ | "FAQ To Be Confirmed" placeholders | Yes |
| tpa.or.th/robot | https://www.tpa.or.th/robot/ | Thai national organiser page. Only Thai announcements (`files/2027/a-01..a-04-2570.pdf`: judge list, registration notices) and a line saying the Thai championship uses the ABU rules. **No Appendix, FAQ, CAD/DXF/STEP.** Guessed names `files/2027/ABU-Robocon-2027-Appendix*.pdf`, `-FAQ.pdf` etc. all 404. Rulebook is at `tpa.or.th/robot/files/2027/ABU-Robocon-2027-Rulebook.pdf` (exists). | Yes (a-01..a-04 downloaded) |
| Community repo (sim) | https://github.com/thanratanak/robocon2027_field | ROS 2/Gazebo field built from Rulebook+Appendix V1.1; coordinates match the Appendix (below). No CAD/appendix files. | Page and file list opened; `generate_field.py` not re-read |
| Community repo (CAD mesh) | https://github.com/YaoZA233/ABU-Robocon-2027-Gazebo | Gazebo model from a CAD STL (`robocon_2027_field/meshes/*.stl`, `visuals_fixed/component_*.stl`), Chinese rule translation PDF. README lists only sizes, no positions. Says Mustika diameter 200 (Appendix says approx. 210, so the README is wrong or rounded). It is the only public mesh found. **Not downloaded or measured.** | README only |
| Other repos seen in search | github.com/Adarsh4our/Robocon-2027 (rulebook markdown), Hebust-ROBOCON-2027/nav27 (404), DebugDroid-15/Robocon-2027_ITERRoboticsClub | Rulebook summaries/team repos; not checked for field data | Not opened |
| Web searches (English) | several | No Thai/Vietnamese/Indonesian community field model or forum thread surfaced. Non-English searches were not run. | n/a |

No downloadable CAD/DXF/STEP from the organisers was found. The Appendix is the only official geometry source.

## 2. Frame used

Same as `rulebook_summary.md`: origin = field centre on the ground; metres; +x Blue, -x Red; +y toward the Storage/Mustika-Pillar end (top of Appendix plan views), -y toward Start/Retry and the Ground Shared Area; z up. The Appendix plan views have Red left, Blue right, Storage on top, so the frame matches. Appendix values are mm distances from the inner face of the boundary, from the centre line, or from the outer face of the L1 barrier. Converted by me where noted ("derived").

## 3. Value table (all "G"/"F"/inferred items from rulebook_summary.md)

| Item | Value in summary | Appendix V1.1 evidence | Status |
|---|---|---|---|
| Field 11000 x 11000 to inner face of boundary | same | Figs 3.1, 3.2 caption "measured from the inner face of the Game Field Boundary" | Confirmed |
| L1 6000 x 6000, centred, top z 0.6 | same | Fig 3.1/3.3/3.6: 2500 boundary-to-L1 each end, 6000, side view 600 | Confirmed. Detail: the 6000 is measured to the **outer face of the 30 mm L1 Perimeter Barrier**; L1 floor is 5940 x 5940 (x,y in +/-2.97). The summary is only 30 mm off here. |
| L2 3000 x 3000 centred, top 0.9 | same | Figs 3.1, 3.4, 3.6 (1500/3000/1500; +300 over L1; 900 total) | Confirmed |
| Central Pillar at (0,0), dia 270, top z 1.70, receptacle dia 180 depth 100 | same | Figs 3.4, 3.5 (800 above L2, "1700 (top of pillar)") | Confirmed. Plan drawn at the centre of L2; x/y is not dimensioned beyond 1500/1500 symmetry. |
| Mustika Pillar (0, +4.25), H 500, dia 270 | same | Fig 3.2(d), 3.6: pillar centred on centre line (500/500); its 1000x1000 shared square is 750 from the boundary, L1 edge to square also 750 (derived square y 3.75..4.75) | Confirmed (see ambiguity 3) |
| Start/Retry Zones, Blue (4.0..4.7, 4.8..5.5) x (-5.5..-4.8) | same | Fig 3.2(a): 700 + 100 gap + 700, zone against the corner of the boundary, 700 deep | Confirmed |
| Storage Area x 3.5..5.5, y 4.5..5.5 | same | Fig 3.2(b): 2000 along x, 1000 along y, in the top outer corner against boundaries | Confirmed |
| Ground Shared Area 1200 sq, centre (0,-4.25) | same | Fig 3.2(c): bottom edge 650 from boundary; Fig 3.6: 650 / 1200 / 650 between boundary and L1 | Confirmed (y -4.85..-3.65) |
| Sky grid: 5x5, 200 pitch, 100 border, centre empty | repo says 200; ambiguous | Fig 3.2(c): "5 x 5 cells of 200 x 200", 100 border each side (1200 = 100+1000+100) | **Resolved: 200 mm pitch** |
| L1 Retry Zone Blue x 1.5..2.2, y 2.27..2.97 | same | Fig 3.3: 700 wide, inner edge 1500 from centre line, placed against the inner face of the barrier (text Sec 3.6) | Confirmed (y derived from 2.97 - 0.70) |
| L1 corner Building Spots centres (+/-2.72, +/-2.72) | same | Fig 3.3: 500 x 500 in all four L1 corners against barrier inner face; dimension 1970 from L1-shared-area edge (x 0.5) to spot (x 2.47) agrees | Confirmed |
| L1 Shared spots (0, +/-2.72); Shared Area 1000 x 750 | same | Fig 3.3 + Detail A: 1000 x 750 grey area on the centre line, 500 spot centred in it against the barrier. The 720 dimension (L2 edge y 1.5 to area edge) gives area edge at 2.22 | Confirmed |
| L2 Building Spots centres (+/-1.25, +/-1.25) | same | Figs 3.3, 3.4: 500 x 500 flush in the four L2 corners | Confirmed |
| Stairs y -2.7..-1.8, x 3..4, 3 steps 300x1000x150 | same | Fig 3.3 left margin: 300 / 900 stairs / 1000 transfer / 3500 ramp / 300 = 6000; Figs 3.7, 3.8 (steps 150, 300, 450 then top 600) | Confirmed. x extent derived: strip is drawn outside L1 outer face, 1000 wide. |
| Transfer Area x 3..4, y -1.8..-0.8, z 0.6 | same | Same dimension chain; Fig 3.8 shows it as the flat 1000 top at 600 | Confirmed. L1 Perimeter Barrier is open here (Fig 3.9: 1200 wall, 1000 opening, 3800 wall) |
| Ramp 3500 long, 1000 wide, y -0.8 (z 0.6) down to +2.7 (z 0), x 3..4 | width "inferred" | Fig 3.3 labels "3500 (ramp)" and "1000" width; Fig 3.7 | Confirmed (width now sourced) |
| Center Divider ground segments y +/-(4.75..5.5), +/-(3.0..3.75)... | gaps at y -4.85..-3.65 and 3.75..4.75 | Fig 3.9: 650 wall, (1200) gap, 650 wall at the -y end; 750, (1000), 750 at +y end | Confirmed |
| Center Divider on L1 y 1.5..2.22 and mirror | same | Fig 3.9: 720 wall, (780) opening at each end (opening = 750 area + 30 barrier), (3000) opening over L2 | Confirmed |
| Fence sections | Boundary 50x100, divider 30x50, L1 barrier 30x50 | Fig 3.10 | Confirmed |
| Earth Block 350, Sky Block 200, Mustika dia approx. 210 | same | Fig 2.1 | Confirmed |

Not found in the Appendix (so still unverified): Sky Block initial **orientation/colour per cell** (Fig 3.2c only marks which cells are occupied, light-yellow = checker cells with r+c even, centre empty); the Central Pillar's y/x are implied only by symmetry; exact colour RGB of blocks; any CAD/DXF/STEP; z of the divider/fence beyond 50/100 mm heights. The Fig 4 colour layout in the summary remains figure-read from the Rulebook only.

## 4. Answers to ambiguities in rulebook_summary.md

1. **Appendix not accessible**: now accessible, see Section 1. Nothing in it contradicts the community repo or the summary.
2. **Sky grid pitch**: 200 mm. The grid is 1000 x 1000 inside a 100 mm border within the 1200 area (Fig 3.2c). 240 mm is wrong.
3. **Fig 2 labels**:
   - **650**: offset from the boundary to the Ground Shared Area (650 / 1200 / 650 = 2500 up to L1). Fig 3.2(c) also shows 650 as the distance from the boundary to the bottom of the Sky grid area. It is not a ramp or stairs length.
   - **2500**: boundary to L1 edge at each y end (11000 - 6000)/2. Correct as guessed.
   - **1900**: stairs 900 (3 x 300) + Transfer Area 1000 (Fig 3.3 chain). Correct as guessed.
   - The "1000 next to the Start/Retry zone" in Fig 2 is the 1000-wide Storage Area depth or the 700+100+700... not separately identified in the Appendix; treat as not determined. Other Fig 2 labels (750, 1200, 500, 300, 800) match the Appendix items: 750 = L1 shared area depth and the 750 boundary-to-Mustika-square gap, 300 = L2 step / ramp-end offsets, 800 = Central Pillar height above L2.
4. **Mustika pillar position**: centred on the centre line (500/500), 750 mm from the boundary to the 1000 x 1000 area, 750 mm from the L1 edge to the area. So the area is y 3.75..4.75 and the pillar is drawn at its centre, (0, 4.25). The vertical centring of the pillar inside the square is drawn but not dimensioned; the x position is explicitly dimensioned.
5. **Building spot counts**: Appendix labels "Building Spot 500 x 500 (6 on Level 1)": 4 corner spots (2 per team, exclusive) + 2 on the centre line (L1 Shared Areas, one each at +y and -y). L2: 4 corner spots (all shared). Total 10.
6. **Earth Block colours**: Red team blocks = original red cardboard box, Blue = original blue box (no stickers; photos on the Appendix last page). Sky Block = red on one side and blue on the other, slightly different shade from the Earth Blocks. No RGB values given; Rulebook Sec 14 says "Refer to Appendix" without numbers.
7. **Ramp/stairs geometry**: both on the outer side of L1 (Blue x 3..4, 1000 wide). From the +y L1 edge (y = 3.0): 300 gap, ramp 3500 (y 2.7 to -0.8), Transfer Area 1000 (y -0.8 to -1.8), stairs 900 (y -1.8 to -2.7), 300 gap to y -3.0. Stairs: 3 steps, 300 long x 1000 wide x 150 high (tops at 150, 300, 450), then Transfer Area top at 600. Ramp rises from z 0 at y 2.7 to z 0.6 at y -0.8 (slope about 9.7 deg). Stairs are at the Start/Retry (-y) end.
8. **Transfer area position**: Blue x 3.0..4.0, y -1.8..-0.8, z 0.6, directly outside L1's outer face; the barrier is open for 1000 mm there (Fig 3.9). Red mirrored.

## 5. Other findings

- Only Rulebook V1.1 (Oct 2026) exists on the official site; the Redline compares V1.1 with V1.0. No V1.2 or newer revision found as of 2026-12-06.
- Appendix 1.3: if Appendix and Rulebook differ, the Rulebook prevails. The Appendix may be updated independently; re-check the official site for later versions.
- FAQ: none published yet; questions open Dec 13, 2026, so FAQ 1 is pending. Re-check https://aburobocon2027.id/faq/ later.
- Rulebook Fig 2 (p.7) is an isometric SketchUp-style image whose labels agree with the Appendix.
- Rulebook weight correction note on news page (60 kg total) already reflected in the summary.
