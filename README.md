# chitriangle

Prototype of field-priced wire and pogo routing on a tetrahedron net. The net is one large triangle split into a centre face and three flaps, with three hinges and three seams. The circuit is 12 LEDs (3 per face) and a battery on the centre face, wired as two nets, PWR and GND. The fabrication model is rigid tiles on tulle, with insulated cables threaded through holes and magnetic pogo connectors across the seams. A cable is real 22 AWG hookup wire, not a stitch: it lies on one side of the tiles and goes through a hole only to change side. Only the folded state has to be connected; nothing checks or constrains the flat state.

- `core/`: C++ geometry and routing, plus the `route` CLI.
- `web/`: TypeScript viewer (Vite, SVG flat view, three.js folded view).
- `schema/result.schema.json`: the contract between them.

## Build

```
cd core
cmake -S . -B build -G Ninja
cmake --build build
ctest --test-dir build --output-on-failure
```

CMake fetches Directional v3.0.0 (with its bundled Eigen), libigl v2.6.0, nlohmann/json and GoogleTest. The first configure needs network access.

```
cd web
npm install
npm test && npm run typecheck && npm run build
```

## Run

```
core/build/route --params params.json --out result.json
```

`params.json` may hold any subset of the keys in `core/include/chitri/params.hpp`; missing keys keep their defaults, and `--params` itself is optional. Units are mm and rad. The exit code is 0 for a verified result, 1 if the result is not verified (the JSON is still written) or on error, and 2 for bad arguments.

To run the viewer with live re-solving:

```
cd web
npm run server   # :8787; CHITRI_ROUTE overrides the binary path
npm run dev      # Vite, proxies /api to the server
```

Without the server the page loads `web/public/sample-result.json`, which is real `route` output at default params.

## Part sizes

Physical sizes come from real parts, not free parameters. `route` reads them at run time from `footprints/fab/`, copied from the FabLab KiCad library (CC BY 4.0, see `footprints/fab/LICENSE`) and parsed with the reader from the chitos repo (`core/third_party/kicad`).

| Part | Source | Sizes used |
|---|---|---|
| LED | `LED_1206` | pads 1.4 × 1.7 mm, 3.4 mm apart; courtyard 5.2 × 2.2 mm |
| Battery | `Battery-Holder_Coin-Cell_CR2032_Linx_BAT-HLD-001` | + tab 11.45 mm off centre, − pad Ø 17.8 mm under the cell; courtyard 25.73 × 16.04 mm |
| Pogo pin pitch | `PinHeader_01x02…05_P2.54mm_Horizontal_SMD` | 2.54 mm, checked equal across all four headers |
| Cable | UL1007 22 AWG 7/30, Southwire nominal OD | Ø 1.57 mm; hole Ø 1.77 mm (`holeClearance` 0.2); lane pitch 3.07 mm (`holeWeb` 1.3) |

- `wirePitch`, `holeDiameter` and `pogoPitch` are no longer inputs. `route` writes the values it used into `params` in the result.
- `cableAwg` accepts only 22.
- No hole is placed under a part's courtyard.
- The UI has no parameter sliders. The only control is the connector size per seam. Sizes come from the parts, and the cost weights are fixed at their tuned defaults; both can still be set through `route --params`. Below 50 mm the CR2032 holder does not fit on the centre face.
- **Cables go round parts.** Parts are rigid bodies. A cable on top keeps one cable radius off the coin cell (20 mm), the holder body (from the inner edge of the + tab to the far end of the footprint) and the sides of each LED package (between its pads). The viewer draws these same bodies. The holder's − pad lies under the cell, so its cable is soldered from underneath, coming up through the tile.
- Not from a part: the LED body height (0.9 mm) and holder height (1.0 mm) in the 3D view, `holeClearance`, `holeWeb`, and the pogo housing sizes below. The CR2032 cell is drawn at its standard 20 × 3.2 mm.

## Results at default params (L = 60 mm, 2-pin connectors)

| wPogo | verified | PathFinder iterations | connectors used | pogo edges (PWR/GND) | hinge crossings (PWR/GND) | cuts across inside (PWR/GND) | throughs (PWR/GND) | wire |
|------:|:--------:|:---------------------:|:---------------:|:--------------------:|:-------------------------:|:----------------------------:|:------------------:|-----:|
| 0.1   | yes      | 2                     | 3               | 0 / 2                | 2 / 1                     | 1 / 0                        | 2 / 6              | 608 mm |
| 20    | yes      | 2                     | 0               | 0 / 0                | 2 / 2                     | 1 / 1                        | 2 / 2              | 612 mm |
| 1000  | yes      | 2                     | 0               | 0 / 0                | 2 / 2                     | 1 / 1                        | 2 / 2              | 612 mm |

With `wInside` = 0 the router uses 13 cuts, no hinge crossings and 476 mm of wire.

Each face gets about 85 holes at the 22 AWG pitch, and all four faces integrate without the fallback. `wHinge` defaults to 30. Reaching a pogo pin underneath costs a pair of holes on each side of a seam, so at lower `wHinge` the router crosses hinges even when `wPogo` is near 0. Each pass through a hole costs `wThrough` (default 8 mm-equivalent). Pads sit on top and pogo pins underneath, so cables stay on top and go through only to reach a pogo pin: 0 to 6 holes per solve. A full `route` run takes 1 to 2 s.

## Deviations from the brief

- **C++20, not C++17.** Directional v3 uses `<numbers>` and other C++20 features.
- **Eigen comes from Directional.** It is the copy bundled in Directional's repo, the version that library is tested against. It is not a separate fetch.
- **libigl is used only for `igl::upsample`.** Directional v3's non-deprecated headers no longer need libigl.
- **One translation unit includes Directional** (`core/src/directional_ops.cpp`). Directional v3 defines non-inline functions in its headers (for example `shape_operator`), which breaks linking if two source files include them.
- **The pogo closing motion uses a fold order.** Flaps fold in id order, and a seam closes when its later flap swings onto the fixed earlier one.
- **Pogo pins press straight down, like a test clip.** The female housing lies on the closing (later) flap, `pogoPadSetback` from the seam, on the inner side. The male housing sits on a printed riser on the fixed flap, its face parallel to the female one when folded and `pogoStandoff` from the pad tile. Pins run along the pad tile's normal.
  - The closing flap turns about a hinge in its own plane, so its pads move along that normal: straight onto the pins, 0° off axis. The 15° rule still runs and rejects the reverse orientation, whose pins would sweep sideways at about 80°.
  - Housings are standard magnetic connectors with 2 to 5 pins per seam (`pogoPins`, set in the UI), one size per seam, with a magnet at each end. Every pin is its own routing resource, so one connector can carry both nets.
  - Housings slide along the seam in 0.25 mm steps. They may not come within `pogoConnectorGap` of another housing on the same tile, and holes under any housing or riser are removed.
  - **Fewer housings.** Opening a housing no net uses yet costs `wConnector` (default 10), so the second net takes a spare pin in a housing the first net already opened. After routing, `solve` drops the least-used housing and re-routes, keeping the drop only if the result still verifies and crosses the same seams. At low `wPogo` that leaves one housing per seam carrying both nets.
  - **Housing sizes are placeholders** (`pogoHousingWidth`, `pogoHousingEnd`, `pogoMagnetDiameter`, `pogoStandoff`). The fab library has no magnetic pogo connector, so only the 2.54 mm pin pitch comes from a footprint.
- **Lanes are contoured directly.** Lanes are integer level sets of the `integrate()` corner functions, contoured per triangle; `branched_isolines` is not used. Holes are the points where both functions are integers. The lattice fallback (aligned to the mean field direction) is implemented and tested, but it is not triggered at default params. `stats.fieldMethod` reports which one ran.
- **A cable runs straight between anchors and bends only where it is locked.** Anchors are pads, holes, hinge slots and pogo ends; every pair on one face and side is joined by a straight run of up to `maxRun` (default `L`). A run that ends at a hole goes through it, so each bend away from a pad, hinge or pin is a hole the cable is threaded through. The `sin²(2θ)` field term makes off-lane runs cost more; its default `wField` is 0.5, since a taut cable takes the short way and a strong field adds about 35% wire.
- **Cuts across the inside.** A cable may go down through a hole, straight across the inside of the folded shape, and up through a hole on another face. Everything else is threaded flat; a cut's two ends are joined through their holes after folding, so its length is the straight distance between the holes when folded.
  - Threading a cut flat would save nothing: the widest gap during the fold is the flat distance, which equals the route over the hinges. That is why cuts are finished after folding.
  - Each cut costs its length plus `wInside` (default 20), so cuts are used only where they clearly save. The field does not price cuts. Cuts are not exclusive; holes still are.
  - Cuts are not checked for collisions with parts or pogo risers inside the shape. The viewer draws them only at full fold.
- **Cables split only at solder joints.** Each new cable starts at a pad already wired and never reuses a hole, slot or pin its net holds, so there is no T-joint in a hole. An LED pad takes at most `ledPadCables` (2: in and out) and a battery holder pad `batteryPadCables` (3). The verifier rejects a cable meeting another away from a pad, or a pad over its limit.
- **Cables of two nets keep apart.** Cables may cross, one laid over the other, but two nets may not lie along the same strip of a face, and cuts across the inside may not touch. The router claims grid cells of 0.92 cable widths with a 30° direction bucket for each piece, which keeps two nets' parallel cables about one lane apart. The verifier checks the exact geometry: no two nets' cables within 0.8 widths over more than one width while within 30° of parallel, and no two cuts within 0.8 widths. This makes a solve take 1 to 2 s.
- **Cables, not running stitches.** Wires are real cables threaded by hand, not stitches, so there is no `maxStitch`: a cable stays on top and goes through a hole only to bend or to reach the underside. Pads are reached on top, and pogo pins and pads only from underneath, since both sit on the inner side. The verifier checks both rules.
- **Hinge slots are one resource with a top and a bottom crossing.** Slot nodes link to holes on their own side within 1.5 × the lane pitch. Pogo pins and pads take a wire on either side of their tile.
- **`holePaths`** gives each net's tree as chains between pads and branch points, with each chain's hole ids in the order the cable passes them. A net is a tree, not a single path.
- **Hinge slot positions** are the lane ends from both faces of a hinge, merged at least 0.8 × the lane pitch apart and kept 2 mm from the hinge ends.
- **Parts.** LEDs sit `ledInset` of the way from each face's centroid towards each corner, and the battery sits at the centre face's centroid. Each part is oriented along the local field, with its footprint's pads placed and sized from the fab library. Pads are reached on the top side only. The holder's − pad lies under the cell, so its cable ends at the pad centre, under the cell.
- **Router node cost** is charged on entering a node: `(edge_cost + history) × (1 + presentFactor × other nets on that resource)`.
- **Viewer.** Cables are drawn as tubes at the cable OD, lying on the top of the tile or under the tulle. Where GND crosses PWR on a face it is drawn lifted over it. Holes are drawn at the hole diameter.
