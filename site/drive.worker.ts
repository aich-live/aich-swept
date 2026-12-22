// Plan off the UI thread. Locate the reported gap on the same
// conservative chord hulls that the planner checks against obstacles.
import { plan, type Point, type Pose, type Profile } from '../dist/index.js'
import { chord } from '../dist/geometry.js'
import { local } from '../dist/motion.js'
import { drive } from './drive.mjs'

function closest(p: Point, a: Point, b: Point): Point {
  const dx = b[0] - a[0]
  const dy = b[1] - a[1]
  const dot = (p[0] - a[0]) * dx + (p[1] - a[1]) * dy
  const t = Math.max(0, Math.min(1, dot / (dx * dx + dy * dy || 1)))
  return [a[0] + t * dx, a[1] + t * dy]
}

function marker(poses: Pose[], profile: Profile, obstacle: Point[]) {
  let best = Infinity
  let segment: Point[] = []
  function project(vertices: Point[], ring: Point[]) {
    for (const p of vertices) {
      let a = ring.at(-1)!
      for (const b of ring) {
        const q = closest(p, a, b)
        const d = Math.hypot(p[0] - q[0], p[1] - q[1])
        if (d < best) {
          best = d
          segment = [p, q]
        }
        a = b
      }
    }
  }
  for (let i = 1; i < poses.length; i++) {
    const body = chord(poses[i - 1]!, poses[i]!, profile)
    project(body, obstacle)
    project(obstacle, body)
  }
  return segment
}

function wheels(poses: Pose[], v: Profile) {
  return [-1, 1].map(sign => {
    const offset = sign * v.trackWidth / 2
    const front = poses.map(p => local(p, v.wheelbase, offset))
    const rear = poses.map(p => local(p, 0, offset))
    return {
      band: [...front, ...rear.slice().reverse()].join(' '),
      front: front.join(' '),
      rear: rear.join(' '),
    }
  })
}

function solve(vehicle: 'car' | 'van', width: number) {
  const site = drive(vehicle, width)
  const start = performance.now()
  const result = plan(site)
  const ms = performance.now() - start
  if (!result.ok) return { ok: false as const, ms, reason: result.reason }
  const gap = result.clearances.reduce((a, b) => a.distance <= b.distance ? a : b)
  const obstacle = site.obstacles.find(o => o.id === gap.id)!
  const outline = result.envelope.flat().map(r => 'M' + r.join('L') + 'Z').join(' ')
  return {
    ok: true as const, ms, gap, outline, poses: result.poses, length: result.length,
    wheels: wheels(result.poses, site.profile),
    segment: marker(result.poses, site.profile, obstacle.polygon),
  }
}

export type Result = ReturnType<typeof solve>
self.onmessage = ({ data }) => self.postMessage(solve(data.vehicle, data.width))
