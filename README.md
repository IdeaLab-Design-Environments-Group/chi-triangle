# chitriangle

Prototype of field-priced wire and pogo routing on a tetrahedron net. The net is one large triangle split into a centre face and three flaps, with three hinges and three seams. The circuit is 12 LEDs (3 per face) and a battery on the centre face, wired as two nets, PWR and GND. The fabrication model is rigid tiles on tulle, with insulated cables threaded through holes and magnetic pogo connectors across the seams. A cable is real wire (AWG), not a stitch: it lies on one side of the tiles and goes through a hole only to change side. Only the folded state has to be connected; nothing checks or constrains the flat state.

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

Without the server the page loads `web/public/sample-result.json`, which is real `route` output at `wPogo` = 0.

## Results at default params (L = 60 mm, 2-pin connectors)

| wPogo | verified | PathFinder iterations | connectors used | pogo edges (PWR/GND) | hinge crossings (PWR/GND) | throughs (PWR/GND) |
|------:|:--------:|:---------------------:|:---------------:|:--------------------:|:-------------------------:|:------------------:|
| 0.1   | yes      | 2                     | 2               | 2 / 2                | 6 / 6                     | 3 / 3              |
| 20    | yes      | 2                     | 0               | 0 / 0                | 6 / 6                     | 0 / 0              |
| 1000  | yes      | 2                     | 0               | 0 / 0                | 6 / 6                     | 0 / 0              |

Each face gets about 210 holes and all four faces integrate without the fallback. Each pass through a hole costs `wThrough` (default 8 mm-equivalent). Pads sit on top and pogo pins underneath, so cables stay on top and go through only to reach a pogo pin: 0 to 6 holes per solve. A full `route` run takes 0.1 to 0.5 s.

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
  - **Housing sizes are placeholders** (`pogoHousingWidth`, `pogoHousingEnd`, `pogoMagnetDiameter`, `pogoStandoff`). No datasheet has been chosen yet.
- **Lanes are contoured directly.** Lanes are integer level sets of the `integrate()` corner functions, contoured per triangle; `branched_isolines` is not used. Holes are the points where both functions are integers. The lattice fallback (aligned to the mean field direction) is implemented and tested, but it is not triggered at default params. `stats.fieldMethod` reports which one ran.
- **A cable runs straight between anchors and bends only where it is locked.** Anchors are pads, holes, hinge slots and pogo ends; every pair on one face and side is joined by a straight run of up to `maxRun` (default `L`). A run that ends at a hole goes through it, so each bend away from a pad, hinge or pin is a hole the cable is threaded through. The `sin²(2θ)` field term makes off-lane runs cost more; its default `wField` is 0.5, since a taut cable takes the short way and a strong field adds about 35% wire.
- **Cables, not running stitches.** Wires are real cables threaded by hand, not stitches, so there is no `maxStitch`: a cable stays on top and goes through a hole only to bend or to reach the underside. Pads are reached on top, and pogo pins and pads only from underneath, since both sit on the inner side. The verifier checks both rules.
- **Hinge slots are one resource with a top and a bottom crossing.** Slot nodes link to holes on their own side within 1.5 × `wirePitch`. Pogo pins and pads take a wire on either side of their tile.
- **`holePaths`** gives each net's tree as chains between pads and branch points, with each chain's hole ids in the order the cable passes them. A net is a tree, not a single path.
- **Hinge slot positions** are the lane ends from both faces of a hinge, merged at least 0.8 × wirePitch apart and kept 2 mm from the hinge ends.
- **Parts.** LEDs sit `ledInset` of the way from each face's centroid towards each corner, and the battery sits at the centre face's centroid. Each part is oriented along the local field. Pads link to holes on the top side only.
- **Router node cost** is charged on entering a node: `(edge_cost + history) × (1 + presentFactor × other nets on that resource)`.
- **Viewer.** The viewer lifts wires ±0.25 mm off the faces in 3D so that top and bottom are visible. The browser rendering itself has not been checked visually.
