# aich-swept

Plan low-speed vehicle manoeuvres and measure the space the body occupies along the route.

[![CI][ci-img]][ci] [![npm][npm-img]][npm] [![License][license-img]][license]

[![Van turning through a gate with its body and wheel paths](https://raw.githubusercontent.com/aich-live/aich-swept/main/docs/demo.webp)](https://swept.aich.live)

**[Live demo](https://swept.aich.live)** · [Guide](https://swept.aich.live/guide) · [Examples](https://swept.aich.live/examples) · [API](https://swept.aich.live/api) · [Validation](https://swept.aich.live/validation)

**Speed:** a collision-checked left turn through a gate in 4.2 ms. [Conditions and more figures](#performance)

## Why use it

<!-- #region why -->
- Plan forward and reverse moves together and see where the driver changes gear.
- Check the space between sampled positions. The planner encloses the moving body through each turn
  and reports the minimum gap to each obstacle in metres.
- Specify nose-in or reverse-in entry and check that the whole vehicle fits inside the bay margins.
- Check steps, grade, underbody clearance and headroom along the route using four wheel tracks.
- Construct parallel, perpendicular or angled targets from a bay centre and vehicle dimensions.

A failed search does not prove that a manoeuvre is impossible.
<!-- #endregion why -->

## Performance

<!-- #region performance -->
Each call plans a left turn through a 3.2 m gate on a level plot with walls, a tree and a parked car.
The time includes the body envelope and obstacle clearances. Plans per second is the reciprocal
of the median time in seconds.

Intel Xeon Platinum 8255C at 2.50 GHz (Linux x64), Node.js v22.23.3.

| Vehicle | Median ms | Plans/s |
| --- | ---: | ---: |
| Transit Custom | 4.18 | 239 |
| Yaris | 4.24 | 236 |

3 of 3 published examples matched their printed answers.
<!-- #endregion performance -->

Run `node bench/site.mjs` after building. Each vehicle gets one warm-up call, followed by
sequential calls for 28 seconds. The script checks each result against the warm-up outside the timer.

## Install

Run `npm install aich-swept`. Use ES modules with Node.js 22 or later.

## Quick start

<!-- #region quick -->
Reverse a car seven metres on an open, level site.

```js
import { car, plan } from "aich-swept";

const start = { x: 7, y: 0, heading: 0 };
const target = { x: 0, y: 0, heading: 0, direction: "reverse-in" };
const route = plan({ profile: car, start, target });
if (!route.ok) {
  throw new Error(route.reason);
}
console.log(route.length, "m");
console.log(route.directionChanges, "gear changes");
```

```text
7 m
0 gear changes
```
<!-- #endregion quick -->

## API

<!-- #region api -->
### Vehicles and coordinates

| Export | Meaning |
| --- | --- |
| `Point` | Pair `[x, y]` in metres |
| `Pose` | Rear axle midpoint `x`, `y` and nose `heading` in radians counterclockwise from +x |
| `Move` | Signed `distance` in metres (negative for reverse) and `steer` (1 left, 0 straight, −1 right) |
| `Profile` | Vehicle dimensions and terrain limits below |
| `car`, `van` | Toyota Yaris and Ford Transit Custom profiles with [documented assumptions][guide] |

A `Profile` records `basis` (source), `length`, `width`, `height`, `wheelbase`, `frontOverhang`,
`rearOverhang`, `trackWidth`, `kerbRadius`, `clearance` and `maxStep` in metres.
`maxGrade` is absolute rise divided by horizontal run.

### axleRadius

    axleRadius(v: Profile): number

| Parameter | Unit | Meaning |
| --- | --- | --- |
| v | m | Vehicle geometry |

Returns the rear axle radius in metres at full lock.
Computes √(kerbRadius² − wheelbase²) − trackWidth/2 without validation.
An impossible geometry can give NaN or a nonpositive result.

### advance

    advance(p: Pose, m: Move, radius: number): Pose

| Parameter | Unit | Meaning |
| --- | --- | --- |
| p | m, rad | Initial pose |
| m | m, steering sign | One straight or circular move |
| radius | m | Positive rear axle turn radius |

Returns the new pose with unwrapped heading. Inputs are unchecked. Zero radius can produce NaN.

### reedsShepp

    reedsShepp(p: Pose, q: Pose, radius: number, preferredGear?: number): Move[]

| Parameter | Unit | Meaning |
| --- | --- | --- |
| p | m, rad | Start |
| q | m, rad | Goal |
| radius | m | Minimum rear axle radius |
| preferredGear | sign | Break final gear ties with 1 forward, −1 reverse or 0 either (default) |

Returns the shortest candidate found in open space. Zero travel gives an empty array.
Throws `RangeError` for a nonpositive or nonfinite radius.

### lengthOf

    lengthOf(moves: Move[]): number

| Parameter | Unit | Meaning |
| --- | --- | --- |
| moves | m | Sequence of signed moves |

Returns total absolute travel in metres, including reverse. Empty input gives zero.
Distances are unchecked.

### plan

    plan(input: Site)

| Parameter | Unit | Meaning |
| --- | --- | --- |
| input | m, rad | Site with `start` pose, `target` and vehicle `profile` |

| Export | Fields and conventions |
| --- | --- |
| `Site` | Optional `obstacles`, `ground`, `headroomM`, `collisionMargin` (0 m), `poseCap` (200000) |
| `Target` | Pose with optional `direction`, `positionTolerance` (0.05 m) and `headingTolerance` (0.02 rad) |
| `Entry` | `"nose-in"` for final forward travel or `"reverse-in"` for reverse |
| `Obstacle` | Unique `id`, descriptive `kind`, `polygon` of points, `bottomM`, `topM`, optional `headroomM` |
| `Triangle` | Three `[x, y, z]` vertices in metres |
| `Ground` | Triangle array or height callback requiring positive `Site.minFeatureWidth` in metres |

`Target.bayFit` replaces pose tolerances with `length`, `width`, `sideMargin` and `endMargin` in metres.
The search combines Hybrid A* with [Reeds and Shepp (1990)][rs] curves.
See the [guide][guide] for entry rules and terrain sampling.

| Result | Fields |
| --- | --- |
| Both | `ok` and settled cell count `poseCount` |
| Success | `moves`, sampled `poses`, `length` in metres, `gearChanges` indices, `directionChanges` |
| Geometry | `envelope` as closed polygon rings (outer first), `clearances` as `id` and `distance` in metres |
| Failure | `termination`, `reason`, `ids`, nearest `pose`, `closest` score and `targetFree` |
| Optional diagnostics | `obstruction` on a blocked trial and `targetObstruction` at the goal |

Throws `RangeError` for invalid poses, inconsistent dimensions, invalid margins or tolerances,
invalid pose caps, malformed obstacle coordinates or height order, degenerate terrain triangles
and missing or excessively small callback sampling widths.

### Parking bays

`Bay` takes a `centre` pose facing along the aisle, `width` and `length` in metres, `profile` and
`direction`. Each helper returns a four-point polygon and a centred target with zero tolerances.
Reverse entry rotates the nose by π. Each throws `RangeError` if the body exceeds either dimension.

`thaiBays` provides `perpendicular`, `parallel` and `angledAbove30` sizes, `headroomM` and `basis`.
The dimensions refer to Thai Ministerial Regulation No. 41 (1994), clauses 1, 2 and 4.
See the [dimensions and exclusions][guide].

### parallel

    parallel(b: Bay): { target: Target, polygon: Point[] }

| Parameter | Unit | Meaning |
| --- | --- | --- |
| b | m, rad | Bay along the aisle |

### perpendicular

    perpendicular(b: Bay): { target: Target, polygon: Point[] }

| Parameter | Unit | Meaning |
| --- | --- | --- |
| b | m, rad | Bay across the aisle |

### angled

    angled(b: Bay, angle: number): { target: Target, polygon: Point[] }

| Parameter | Unit | Meaning |
| --- | --- | --- |
| b | m, rad | Bay at a specified angle |
| angle | rad | Counterclockwise rotation from aisle heading |
<!-- #endregion api -->

## Worked examples

<!-- #region worked -->
### Turn left through 90 degrees

A quarter circle of radius 5 m ends one radius along each axis.
Its length is 5π/2 m.

```js
import { advance } from "aich-swept";

const start = { x: 0, y: 0, heading: 0 };
const move = { steer: 1, distance: 5 * Math.PI / 2 };
const end = advance(start, move, 5);
console.log(end.x.toFixed(2), end.y.toFixed(2), move.distance.toFixed(2));
```

```text
5.00 5.00 7.85
```

### Centre a car in a parallel bay

The rear axle sits half a body length minus the rear overhang behind the bay centre.
For the [Yaris][toyota] that offset is 3.94/2 − 0.59 = 1.38 m.

```js
import { car, parallel, thaiBays } from "aich-swept";

const centre = { x: 10, y: 2, heading: 0 };
const bay = parallel({ ...thaiBays.parallel, centre, profile: car, direction: "nose-in" });
console.log(bay.target.x.toFixed(2), bay.target.y.toFixed(2));
```

```text
8.62 2.00
```
<!-- #endregion worked -->

## Validation

<!-- #region validation -->
- [Curve tests][curves] replay paths over a pose grid and compare lengths with short move sequences.
- [Envelope tests][sweeps] check containment, both steering signs and 2,000 seeded open-site plans.
- [Site tests][sites] compare a quarter turn with annulus bounds to within 2 mm.
- [Terrain tests][terrain] and [bay tests][bays] exercise ground contact and directed entry.
- The [example runner][runner] compares all three examples with their printed output.
<!-- #endregion validation -->

## Limits

<!-- #region limits -->
- A failed search cannot prove impossibility. The search cap and grid can exclude valid paths.
- A successful path need not be optimal. Conservative hulls can overstate swept area.
- Model boundaries explicitly. The planner assumes open space outside obstacles.
- The model omits suspension, tyre volume, slip and steering rate.
- Vehicle assumptions and bay dimensions alone cannot establish regulatory compliance.
<!-- #endregion limits -->

## Determinism and platforms

Equal priorities retain insertion order. Use a pure ground function for reproducible searches.
CI targets Linux x64 and arm64, macOS and Windows on Node.js 22.

## Development

Run `npm ci`, then `npm test` for numeric lint, compilation, library tests and examples.
Run `npm run build` and `node --test test/examples.mjs` to check the examples alone.
Use `npm run site:dev` for a preview and `npm run site:build` for static files.

## License

[MIT][license] OR [Apache-2.0][apache]. See [NOTICE][notice] for the Reeds–Shepp method
and dependency attribution.

<!-- #region sources -->
[ci-img]: https://github.com/aich-live/aich-swept/actions/workflows/ci.yml/badge.svg
[ci]: https://github.com/aich-live/aich-swept/actions/workflows/ci.yml
[npm-img]: https://img.shields.io/npm/v/aich-swept
[npm]: https://www.npmjs.com/package/aich-swept
[license-img]: https://img.shields.io/npm/l/aich-swept
[guide]: https://swept.aich.live/guide.html
[rs]: https://doi.org/10.2140/pjm.1990.145.367
[toyota]: https://media.toyota.co.uk/wp-content/uploads/sites/5/pdf/250327-Yaris-Tech-Specs.pdf
[license]: https://github.com/aich-live/aich-swept/blob/main/LICENSE-MIT
[apache]: https://github.com/aich-live/aich-swept/blob/main/LICENSE-APACHE
[notice]: https://github.com/aich-live/aich-swept/blob/main/NOTICE
[curves]: https://github.com/aich-live/aich-swept/blob/main/test/reeds.test.js
[sweeps]: https://github.com/aich-live/aich-swept/blob/main/test/envelope.test.js
[sites]: https://github.com/aich-live/aich-swept/blob/main/test/site.test.js
[terrain]: https://github.com/aich-live/aich-swept/blob/main/test/terrain.test.js
[bays]: https://github.com/aich-live/aich-swept/blob/main/test/parity.test.js
[runner]: https://github.com/aich-live/aich-swept/blob/main/test/examples.mjs
<!-- #endregion sources -->
