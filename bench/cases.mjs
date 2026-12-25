// Inputs for the shared performance check of aich-live/.github. The plot is synthetic, in metres.
function block(id, kind, x, y, w, h) {
  return { id, kind, bottomM: 0, topM: 2, polygon: [[x, y], [x + w, y], [x + w, y + h], [x, y + h]] }
}

/** A road, a gate and a walled court with a bay across it. The other obstacles line the far side of the road. */
function plot(count) {
  const walls = [
    block('left wall', 'wall', -6, 0, 4.5, 0.2),
    block('right wall', 'wall', 1.7, 0, 5.3, 0.2),
    block('west wall', 'wall', -6.2, 0, 0.2, 10),
    block('east wall', 'wall', 7, 0, 0.2, 10),
    block('back wall', 'wall', -6.2, 10, 13.4, 0.2),
    block('tree', 'tree', -4.5, 3, 0.4, 0.4)
  ]
  return walls.concat(Array.from({ length: count - walls.length }, (_, i) =>
    block(`stone ${i}`, 'kerb', -12 + i % 60 * 0.4, -10 - Math.floor(i / 60) * 0.4, 0.3, 0.3)))
}

const ground = [[[-20, -20, 0], [20, -20, 0], [20, 20, 0]], [[20, 20, 0], [-20, 20, 0], [-20, -20, 0]]]
const start = { x: -9, y: -4, heading: 0 }
const bay = { width: 2.6, length: 5.5, sideMargin: 0.1, endMargin: 0.1 }

export default [
  {
    // A layout is accepted when the car gets from the road into the bay.
    name: 'route into a bay, by obstacles',
    size: 40,
    prepare: ({ plan, car }, size) => ({ plan, site: { profile: car, start, ground, obstacles: plot(size),
      target: { x: 3.6, y: 6.5, heading: 0, direction: 'nose-in', bayFit: bay }, collisionMargin: 0.1,
      poseCap: 20000 } }),
    run: ({ plan, site }) => plan(site)
  },
  {
    // A refusal is the longest wait: the search goes on until its budget of poses is spent.
    name: 'refusal of a closed court, by poses',
    size: 1000,
    prepare: ({ plan, car }, size) => ({ plan, site: { profile: car, start, ground,
      obstacles: [...plot(40), block('gate', 'wall', -1.5, 0, 3.2, 0.2)],
      target: { x: 0, y: 5, heading: Math.PI / 2, direction: 'nose-in', bayFit: bay }, collisionMargin: 0.1,
      poseCap: size } }),
    run: ({ plan, site }) => plan(site)
  }
]
