# aich-swept

Low-speed vehicle manoeuvres on planar sites, with wheel-track elevations.
ES modules for Node.js 22 or later. MIT OR Apache-2.0.

```js
import { car, plan } from "aich-swept";

const result = plan({
  profile: car,
  start: { x: 7, y: 0, heading: 0 },
  target: { x: 0, y: 0, heading: 0, direction: "reverse-in" },
  obstacles: [{
    id: "back", kind: "wall", bottomM: 0, topM: 3,
    polygon: [[-2, -2], [-1, -2], [-1, 2], [-2, 2]],
  }],
});
if (result.ok) console.log(result.length, result.envelope, result.clearances);
else console.log(result.pose, result.reason, result.ids);
```

| Quantity | Unit or convention |
| --- | --- |
| x, y | metres at rear axle midpoint in a local Cartesian frame |
| heading | radians counterclockwise from +x along the vehicle nose |
| dimensions, distances, tolerances | metres, except heading tolerance in radians |
| ground, bottomM, topM | metres above a common datum |
| headroomM | metres above ground, site-wide or inside one polygon |
| maxGrade | absolute rise divided by horizontal run |
| maxStep | metres of vertical discontinuity |
| steer | +1 left lock, 0 straight, -1 right lock |
| move distance | signed metres of rear axle travel, negative in reverse |

## Planning

Supply simple, nondegenerate obstacle polygons with distinct IDs. The kind is descriptive.
Space outside obstacles is open. Model site limits explicitly. The body spans the lowest
wheel level plus clearance to the highest wheel level plus height. A roof at exactly the
vehicle height fits. Horizontal contact with a wall blocks travel. Low objects below the belly
are clear. Tyres have no collision volume.

Ground defaults to zero. Supply a pure height function of x and y or an array of triangles
with three [x,y,z] vertices each. Triangles must tile the travel area without interior overlap.
Wheel chords are cut at triangle edges. Missing support is reported as a step.
Callback heights are sampled at quarter-chord intervals. An isolated rise much larger than
the local trend is treated as a step. Narrow features can be missed and steep transitions
can be misclassified. Wheel positions use full body width at both axles. The model omits
pitch, roll, suspension, steering rate, breakover and tyre slip.

A target accepts either final gear unless direction is nose-in (forward) or reverse-in.
Default position and heading tolerances are 0.05 m and 0.02 rad. Numerical slack is 1e-8.
The parallel, perpendicular and angled helpers take a Bay with centre pose (heading along
the aisle), width, length, profile and direction. The angled helper takes a second argument
in radians. Each returns a polygon and a centred target with zero tolerances. The helper
rotates the nose by another half turn for reverse entry. No entry edge is enforced.

The solver tries straight-bend-straight travel and analytic expansion using
[Reeds and Shepp (1990)](https://doi.org/10.2140/pjm.1990.145.367).
It solves the first-to-last circle centre vector for CSC, CCC, CCCC, CCSC, CSCC and
CCSCC words. The unobstructed distance to the exact pose supplies a lower bound before
weighting. Hybrid A* uses twice that distance plus travel and 3 m per gear change.
Cells distinguish gear, 72 headings and 0.2 m position bins. Moves are 0.5 m.
Equal priorities retain insertion order. The default poseCap is 200000 settled cells.
Analytic trials and interpolation samples do not consume extra cells.

Success includes signed moves, sampled poses, gearChanges (indices of cusp poses),
directionChanges, unsigned length, poseCount, envelope and clearances by ID.
The envelope is a MultiPolygon of closed rings, exterior first and holes following.
Straight sweeps are exact rectangles before rounding. Curves are conservative polygonal
approximations. Chords span at most 0.1 m and 0.0025 rad of turn. Each endpoint rectangle
expands by the furthest corner radius times (1 - cos(half the turn)) before convex hulling.
The hull can fill additional space inside bends. Coordinates snap to a nanometre grid
before polygon union. Clearances use the minimum Euclidean gap between the unsnapped
chord prisms and each obstacle, so curved or sloping cases can understate separation.

Failure reports the closest reachable sample (pose and closest), targetFree at the exact
target, and the reason and IDs for the blocked trial nearest the target. On budget exhaustion
the reason is search cap and obstruction retains that trial when available. Turning radius
is the fallback for exhausted motion choices without a measured obstruction.
A failed search cannot prove impossibility. Discretisation, pruning and the cap can affect
verdicts. Paths need not be optimal. Pose counts and lengths can differ from a lattice-only
bay search because analytic segments have continuous lengths and stopping uses pose tolerances.

## Vehicle data

* [Toyota UK Yaris specifications, p. 3][toyota] give length 3.940, width 1.745, height 1.500,
  wheelbase 2.560, front and rear overhangs 0.790 and 0.590 m, tyre turning radius 5.2 m
  and body turning radius 5.5 m. Clearance 0.13 m, grade 0.25 and step 0.05 m are unverified.
* [Ford UK Transit Custom L1 DCiV, 16-inch wheels][ford] gives length 5.050, width including
  mirrors 2.275, height 1.968 and wheelbase 3.100 m. Half the 10.9 m kerb circle is 5.45 m.
  Front and rear overhangs 1.00 and 0.95 m, clearance 0.15 m, grade 0.20 and step 0.06 m
  are unverified assumptions.

The estimated rear axle radius is sqrt(kerbRadius² - wheelbase²) - width/2.
This assumes the outer tyre follows the body edge. Mirror width and rectangular corners
can introduce discrepancies with measured turning circles.

[toyota]: https://media.toyota.co.uk/wp-content/uploads/sites/5/pdf/250327-Yaris-Tech-Specs.pdf
[ford]: https://www.ford.co.uk/content/dam/guxeu/uk/documents/price-list/commercial-vehicles/PL-New_Transit_Custom-20_January_2023.pdf#page=52

## Thai parking dimensions

[Ministerial Regulation No. 41 (B.E. 2537), clauses 1–4][thai] repeals clause 5 of
No. 7 (B.E. 2517). Clause 2 specifies the dimensions in thaiBays. Perpendicular bays
are 2.40 × 5.00 m, parallel or below 30° are 2.40 × 6.00 m and oblique above 30°
are 2.40 × 5.50 m. The helper data assigns no category at exactly 30°.
Clause 4 gives 2.10 m general headroom. Exceptions, circulation requirements and local
rules are outside the calculation.

[thai]: https://www.baanwan.go.th/www/file/law/file7.43.pdf

## Verification

Run `npm ci` then `npm test` for numeric lint, strict compilation and Node tests.
The garage and confined turn fixtures print elapsed milliseconds and settled counts.
The prepack script builds dist.
