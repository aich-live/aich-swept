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
A callback requires a finite positive site.minFeatureWidth in metres. Declare the narrowest
terrain feature. Wheel samples and footprint scan lines are spaced at most half that width
apart. An isolated rise much larger than the local trend is treated as a step. Very small
widths can be expensive. Calls requiring over 100000 subdivisions per axis are refused.
Triangle heights are checked at vertices of each face clipped to the swept body hull.
At each chord endpoint a least-squares plane through the four wheel heights models pitch
and roll. Both axles use trackWidth. Terrain above that plane plus clearance blocks
the body, including both overhangs. Turns use the lower of the two endpoint planes
across the swept hull, which can overstate contact at grade transitions.
The model omits suspension, steering rate and tyre slip.

A target accepts either final gear unless direction is nose-in (forward) or reverse-in.
Default position and heading tolerances are 0.05 m and 0.02 rad. Numerical slack is 1e-8.
Alternatively, target.bayFit replaces both tolerances with a rectangle centred on the body
at the target pose and aligned to the target heading. Supply length, width, sideMargin and
endMargin in metres. All four padded body corners must fit (1e-9 m slack). With direction set,
the rear axle must enter across the approach end in that gear and remain inside until the stop.
The approach end lies behind the target for nose-in and ahead of it for reverse-in.
For aich's 4.91 × 1.87 m car, use `{ length: 5.5, width: 2.6, endMargin: 0.245, sideMargin: 0.3 }`
to require a 5.40 × 2.47 m parking box. Site collisionMargin independently expands the
swept body on all sides for obstacles and envelope (default zero, 0.30 m for aich).
The parallel, perpendicular and angled helpers take a Bay with centre pose (heading along
the aisle), width, length, profile and direction. The angled helper takes a second argument
in radians. Each returns a polygon and a centred target with zero tolerances. The helper
rotates the nose by another half turn for reverse entry. These helpers ignore entry edges.

The solver tries straight-bend-straight travel and analytic expansion using
[Reeds and Shepp (1990)](https://doi.org/10.2140/pjm.1990.145.367).
It solves the first-to-last circle centre vector for CSC, CCC, CCCC, CCSC, CSCC and
CCSCC words. For the first 30 settlements Hybrid A* estimates remaining travel by exact-pose
Reeds–Shepp distance. Later it uses the larger of straight-line distance and turning radius
times heading error. Priority adds twice the estimate to travel and 3 m per gear change.
After the initial trials, every 32nd settlement within three radii tries an analytic finish.
Cells distinguish bay entry, gear, 72 headings and 0.2 m position bins. Moves are 0.5 m.
Equal priorities retain insertion order. The default poseCap is 200000 settled cells.
Analytic trials and interpolation samples do not consume extra cells.

Success includes signed moves, sampled poses, gearChanges (indices of cusp poses),
directionChanges, unsigned length, poseCount, envelope and clearances by ID.
The envelope is a MultiPolygon of closed rings, exterior first and holes following.
Straight sweeps are exact rectangles before rounding. Curves are conservative polygonal
approximations. Chords span at most 0.1 m and 0.04 rad of turn. Each endpoint rectangle
expands by the furthest corner radius times (1 - cos(half the turn)) before convex hulling.
For each turn the envelope takes the convex hull of its chords and removes a polygon
inscribed in the inner turning circle. This can include extra space near the ends of a turn.
Coordinates snap to a nanometre grid. If clipping a move or merging moves fails,
the envelope uses the convex hull of all
unsnapped parts. This can fill gaps inside turns. Collision checks are independent.
Clearances use the minimum Euclidean gap between the unsnapped
chord prisms and each obstacle, so curved or sloping cases can understate separation.

Failure reports the closest reachable sample (pose and closest), targetFree at the exact
target, and the reason and IDs for the first contact on the best blocked trial.
The termination field distinguishes start blocked, search cap and search exhausted (empty queue).
When the exact target is blocked, targetObstruction gives its reason and obstacle IDs.
Trials rank by distance at the last clear pose plus axle radius times absolute heading error.
On budget exhaustion
the reason is search cap and obstruction retains that trial when available. Turning radius
is the fallback for exhausted motion choices without a measured obstruction.
A failed search cannot prove impossibility. Discretisation, pruning and the cap can affect
verdicts. Paths need not be optimal. Pose counts and lengths can differ from a lattice-only
bay search because analytic segments have continuous lengths and stopping uses pose tolerances.

## Vehicle data

* [Toyota UK Yaris specifications, p. 3][toyota] give length 3.940, width 1.745, height 1.500,
  wheelbase 2.560, front and rear overhangs 0.790 and 0.590 m, tyre turning radius 5.2 m
  and body turning radius 5.5 m. The lower front track value is 1.521 m.
  Clearance 0.13 m, grade 0.25 and step 0.05 m are unverified.
* [Ford UK Transit Custom L1 DCiV, 16-inch wheels][ford] gives length 5.050, width including
  mirrors 2.275, height 1.968 and wheelbase 3.100 m. Half the 10.9 m kerb circle is 5.45 m.
  Track 1.73 m, front and rear overhangs 1.00 and 0.95 m, clearance 0.15 m, grade 0.20 and step 0.06 m
  are unverified assumptions.

The estimated rear axle radius is sqrt(kerbRadius² - wheelbase²) - trackWidth/2.
Mirror width and rectangular corners can introduce discrepancies with measured turning circles.

[toyota]: https://media.toyota.co.uk/wp-content/uploads/sites/5/pdf/250327-Yaris-Tech-Specs.pdf
[ford]: https://www.ford.co.uk/content/dam/guxeu/uk/documents/price-list/commercial-vehicles/PL-New_Transit_Custom-20_January_2023.pdf#page=52

## Thai parking dimensions

[Ministerial Regulation No. 41 (B.E. 2537), clauses 1–4][thai] repeals clause 5 of
No. 7 (B.E. 2517). Clause 2 specifies the dimensions in thaiBays. Perpendicular bays
(excluding one-way aisles) are 2.40 × 5.00 m, parallel or below 30° are 2.40 × 6.00 m
and oblique above 30° are 2.40 × 5.50 m. The helper data assigns no category at exactly 30°.
Clause 4 gives 2.10 m general headroom. Exceptions, circulation requirements and local
rules are outside the calculation.

[thai]: https://www.baanwan.go.th/www/file/law/file7.43.pdf

## Verification

Run `npm ci` then `npm test` for numeric lint, strict compilation and Node tests.
The garage and confined turn fixtures print elapsed milliseconds and settled counts.
The prepack script builds dist.
