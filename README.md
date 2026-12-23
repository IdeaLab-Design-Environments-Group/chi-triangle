# chitriangle

Prototype of field-priced wire and pogo routing on a tetrahedron net. The net is one large triangle split into a centre face and three flaps, with three hinges and three seams. The circuit is 12 LEDs (3 per face) and a battery on the centre face, wired as two nets, PWR and GND. The fabrication model is rigid tiles on tulle, with insulated cables threaded through holes and magnetic pogo connectors across every joint between two faces. A cable is real 22 AWG hookup wire, not a stitch: it lies on one side of the tiles and goes through a hole only to change side. Only the folded state has to be connected; nothing checks or constrains the flat state. The connectors in use link the faces as a tree: each face takes both nets from one other face, so four faces use three connectors. Cables on one side of a face never cross or touch, whatever their nets.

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

`ctest --test-dir build -LE slow` skips the two full solves (about a minute) and runs in about a second.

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

The **threading** tab lists, per net, the cables in the order to thread them by hand: each starts at a pad or pogo contact an earlier cable already reached and lists every step (lay on top or underneath, pull through a hole, solder). No cable passes through a pogo pin: one cable is soldered to the male pin, and the next starts soldered to the female pad it presses on. Picking a cable highlights it on the flat net, and the folded model threads the net live: cables grow one after another in that order, down and up through their holes, each ending at a pin or pad, with play, pause, speed and a scrubber. Picking a cable jumps the animation to its start. The steps come from `plan_threading` (`core/include/chitri/threading.hpp`), which works on any routed graph and net; only the step labels (part, hole and connector names) come from this board.

## Part sizes

Physical sizes come from real parts, not free parameters. `route` reads them at run time from `footprints/fab/`, copied from the FabLab KiCad library (CC BY 4.0, see `footprints/fab/LICENSE`) and parsed with the reader from the chitos repo (`core/third_party/kicad`).

| Part | Source | Sizes used |
|---|---|---|
| LED | `LED_1206` | pads 1.4 × 1.7 mm, 3.4 mm apart; courtyard 5.2 × 2.2 mm |
| Battery | `Battery-Holder_Coin-Cell_CR2032_Linx_BAT-HLD-001` | + tab 11.45 mm off centre, − pad Ø 17.8 mm under the cell; courtyard 25.73 × 16.04 mm |
| Pogo connector | EDAC MPM-VB0-10x (male) / MPF-VB0-10x (female) drawings, 2 to 5 pins | pitch 2.50 mm; male flange (pins − 1) × 2.5 + 16.4 by 7.9 mm, 5.2 mm tall; female (pins − 1) × 2.5 + 15.4 by 6.9 mm, 4.6 mm tall; magnets Ø 4.05 mm, 4.25 mm beyond the end pins |
| Cable | UL1007 22 AWG 7/30, Southwire nominal OD | Ø 1.57 mm; hole Ø 1.77 mm (`holeClearance` 0.2); lane pitch 3.07 mm (`holeWeb` 1.3) |

- `wirePitch` and `holeDiameter` are no longer inputs. `route` writes the values it used into `params` in the result.
- `cableAwg` accepts only 22.
- No hole is placed under a part's courtyard.
- The UI has no parameter sliders. The only control is the connector size per joint. Sizes come from the parts, and the cost weights are fixed at their tuned defaults; both can still be set through `route --params`. Below 50 mm the CR2032 holder does not fit on the centre face.
- **Cables go round parts.** Parts are rigid bodies. A cable on top keeps one cable radius off the coin cell (20 mm), the holder body (from the inner edge of the + tab to the far end of the footprint) and the sides of each LED package (between its pads). The viewer draws these same bodies. The holder's − pad lies under the cell, so its cable is soldered from underneath, coming up through the tile.
- Not from a part: the LED body height (0.9 mm) and holder height (1.0 mm) in the 3D view, `holeClearance` and `holeWeb`. The fab library has no magnetic pogo connector, so its sizes come from the EDAC part drawings (https://edac.net/series/mpm). The CR2032 cell is drawn at its standard 20 × 3.2 mm.

## Results at default params (L = 60 mm, 2-pin connectors)

| wPogo | verified | PathFinder iterations | connectors used | throughs (PWR/GND) | wire |
|------:|:--------:|:---------------------:|:---------------:|:------------------:|-----:|
| 0.1   | yes      | 2                     | 4               | 10 / 25            | 838 mm |
| 20    | yes      | 1                     | 3               | 10 / 25            | 840 mm |
| 1000  | yes      | 1                     | 3               | 10 / 25            | 840 mm |

Faces connect only through pogo connectors, so no setting crosses a hinge or cuts across the inside. Each face gets about 85 holes at the 22 AWG pitch, and all four faces integrate without the fallback. Pads sit on top and pogo pins underneath, so each cable goes through a hole to reach a pin. Each pass through a hole costs `wThrough` (default 8 mm-equivalent). A `route` run takes under 1 s at L = 60 mm, 3 s at 80 mm and 9 s at 100 mm. Every pin count from 2 to 5, and L from 50 to 100 mm, verifies.

## Deviations from the brief

- **C++20, not C++17.** Directional v3 uses `<numbers>` and other C++20 features.
- **Eigen comes from Directional.** It is the copy bundled in Directional's repo, the version that library is tested against. It is not a separate fetch.
- **libigl is used only for `igl::upsample`.** Directional v3's non-deprecated headers no longer need libigl.
- **One translation unit includes Directional** (`core/src/directional_ops.cpp`). Directional v3 defines non-inline functions in its headers (for example `shape_operator`), which breaks linking if two source files include them.
- **Faces connect only through pogo connectors.** The brief let cables cross hinges and only pogo pairs cross seams. Here all six joints (3 seams, then 3 hinges) carry a connector, and no cable wraps a hinge or cuts across the inside. `wHinge` and `wInside` are left in the params but unused.
- **The pogo closing motion uses a fold order.** Flaps fold in id order. A seam closes when its later flap swings onto the fixed earlier one, and a hinge when its flap swings onto the centre.
- **Pogo pins press straight down, like a test clip.** The female housing lies on the closing face, `pogoPadSetback` from the joint, on the inner side. The male housing sits on a printed riser on the fixed face (the earlier flap at a seam, the centre at a hinge), its face parallel to the female one when folded and `pogoStandoff` from the pad tile. Pins run along the pad tile's normal.
  - The closing flap turns about a hinge in its own plane, so its pads move along that normal: straight onto the pins, 0° off axis. The 15° rule still runs and rejects the reverse orientation, whose pins would sweep sideways at about 80°.
  - Housings are standard magnetic connectors with 2 to 5 pins per joint (`pogoPins`, six values, set in the UI), with a magnet at each end. Every pin is its own routing resource, so one connector carries both nets.
  - **One housing per joint**, placed nearest the middle of the stretch where every pin passes the 15° rule, in 0.25 mm steps. It may not come within `pogoConnectorGap` of another housing on the same tile, and holes under any housing or riser are removed.
  - **Fewer housings.** Opening a housing no net uses yet costs `wConnector` (default 10), so the second net takes a spare pin in a housing the first net already opened. After routing, `solve` drops the least-used housing and re-routes, keeping the drop only if the result still verifies on fewer housings. Three joints link the four faces, so the default uses 3.
  - **A cable locks at a pogo pin as at a hole:** a cable that runs to a pin crosses on it, never bends there.
  - **Housings are EDAC MPM/MPF parts**, mated face to face: the male face rests on the female face, 4.6 mm off the pad tile. A sharp joint moves the pads in until the male housing's back clears the pin tile (7.4 mm on the tetrahedron); an obtuse one lifts the female housing on a spacer. Every joint gets one housing before any joint gets a second.
  - **Default edge length is 70 mm.** At 60 mm the male tails on the centre face come up under the CR2032 cell, and 5-pin housings do not fit the hinges.
- **Lanes are contoured directly.** Lanes are integer level sets of the `integrate()` corner functions, contoured per triangle; `branched_isolines` is not used. Holes are the points where both functions are integers. The lattice fallback (aligned to the mean field direction) is implemented and tested, but it is not triggered at default params. `stats.fieldMethod` reports which one ran.
- **A cable runs straight between anchors and bends only where it is locked.** Anchors are pads, holes and pogo ends; every pair on one face and side is joined by a straight run of up to `maxRun` (default `L`). A run that ends at a hole goes through it, so each bend away from a pad or pin is a hole the cable is threaded through. The `sin²(2θ)` field term makes off-lane runs cost more; its default `wField` is 0.5, since a taut cable takes the short way and a strong field adds about 35% wire.
- **Cables split only at solder joints.** Each new cable starts at a pad already wired and never reuses a hole or pin its net holds, so there is no T-joint in a hole. An LED pad takes at most `ledPadCables` (2: in and out) and a battery holder pad `batteryPadCables` (3). The verifier rejects a cable meeting another away from a pad, or a pad over its limit.
- **Cables of two nets keep apart.** Cables may cross, one laid over the other, but two nets may not lie along the same strip of a face. The router claims grid cells of 0.92 cable widths with a 30° direction bucket for each piece, which keeps two nets' parallel cables about one lane apart. The verifier checks the exact geometry: no two nets' cables within 0.8 widths over more than one width while within 30° of parallel. The last pin pitch before a pogo pin is left out of both checks, since two nets converge there on neighbouring pins of one housing.
- **Cables, not running stitches.** Wires are real cables threaded by hand, not stitches, so there is no `maxStitch`: a cable stays on top and goes through a hole only to bend or to reach the underside. Pads are reached on top, and pogo pins and pads only from underneath, since both sit on the inner side. The verifier checks both rules.
- **`holePaths`** gives each net's tree as chains between pads and branch points, with each chain's hole ids in the order the cable passes them. A net is a tree, not a single path.
- **Parts.** LEDs sit `ledInset` of the way from each face's centroid towards each corner, and the battery sits at the centre face's centroid. Each LED points at its corner with its PWR pad inward, so PWR rings the inside of each face and GND the outside and the two nets never need to cross; the battery is oriented along the local field. Pads are placed and sized from the fab library. `ledInset` defaults to 0.55: at 0.5 the face-0 LEDs crowd the holder's + tab. Pads are reached on the top side only. The holder's − pad lies under the cell, so its cable ends at the pad centre, under the cell; only one cable fits through the tile there, so GND runs as one chain from it.
- **Router node cost** is charged on entering a node: `(edge_cost + history) × (1 + presentFactor × other nets on that resource)`.
- **Viewer.** Cables are drawn as tubes at the cable OD, lying on the top of the tile or under the tulle. Where GND crosses PWR on a face it is drawn lifted over it. Holes are drawn at the hole diameter.
