// Weighted Hybrid A* with stable insertion order for equal priorities.
// The budget counts settled cells, including the root.
import { norm, wrap, type Move, type Pose } from "./motion.js";
import { axleRadius, type Site } from "./site.js";
import { direct, lengthOf, reedsShepp } from "./reeds.js";
import { check, receipt, samples, type Fault } from "./sweep.js";

interface Node {
  pose: Pose;
  parent?: Node;
  move: Move;
  cost: number;
  rank: number;
  order: number;
  analytic: Move[];
}
const earlier = (a: Node, b: Node) => a.rank < b.rank || (a.rank === b.rank && a.order < b.order);
function push(q: Node[], n: Node) {
  let i = q.length;
  while (i && earlier(n, q[(i - 1) >> 1]!)) {
    q[i] = q[(i - 1) >> 1]!;
    i = (i - 1) >> 1;
  }
  q[i] = n;
}
function pop(q: Node[]) {
  const top = q[0]!;
  const tail = q.pop()!;
  if (!q.length) return top;
  let i = 0;
  while (2 * i + 1 < q.length) {
    let j = 2 * i + 1;
    if (q[j + 1] && earlier(q[j + 1]!, q[j]!)) j++;
    if (earlier(tail, q[j]!)) break;
    q[i] = q[j]!;
    i = j;
  }
  q[i] = tail;
  return top;
}
function trace(n: Node, suffix: Move[]) {
  const moves = [];
  while (n.parent) {
    moves.push(n.move);
    n = n.parent;
  }
  return moves.reverse().concat(suffix);
}
function key(p: Pose, gear: number) {
  const bin = Math.round(p.heading * 36 / Math.PI);
  return [Math.round(p.x * 5), Math.round(p.y * 5), (bin % 72 + 72) % 72, gear].join("/");
}

function progress(s: Site) {
  const g = s.target;
  const distance = (p: Pose) => norm(p.x - g.x, p.y - g.y);
  const gear = g.direction === "reverse-in" ? -1 : g.direction ? 1 : 0;
  const targetFault = check(s, g, g);
  let closest = distance(s.start);
  let pose = s.start;
  let blocked = Infinity;
  let fault: Fault = { reason: "turning radius", ids: [] };
  function record(p: Pose, error?: Fault) {
    const d = distance(p);
    if (error && d < blocked) {
      blocked = d;
      fault = error;
    }
    if (!error && d < closest) {
      closest = d;
      pose = p;
    }
  }
  function reached(p: Pose, direction: number) {
    return (!gear || gear === direction) && distance(p) <= (g.positionTolerance ?? 0.05) + 1e-8 &&
      Math.abs(wrap(p.heading - g.heading)) <= (g.headingTolerance ?? 0.02) + 1e-8;
  }
  function fail(poseCount: number, capped = false) {
    const reason = capped ? "search cap" as const : fault.reason;
    return { ok: false as const, poseCount, pose, closest, targetFree: !targetFault,
      reason, ids: fault.ids, obstruction: blocked < Infinity ? fault : undefined };
  }
  return { distance, gear, record, reached, fail };
}
type Progress = ReturnType<typeof progress>;

function attempt(s: Site, n: Node, moves: Move[], state: Progress, radius: number) {
  let p = n.pose;
  for (const { pose, move, index } of samples(p, moves, radius)) {
    const error = check(s, p, pose);
    if (error) {
      state.record(pose, error);
      return {};
    }
    p = pose;
    state.record(p);
    if (state.reached(p, Math.sign(move.distance))) {
      return { path: trace(n, [...moves.slice(0, index), move]) };
    }
  }
  return { end: p };
}

const primitives = [0.5, -0.5].flatMap(distance => [0, -1, 1].map(steer => ({ steer, distance })));

function expand(s: Site, n: Node, state: Progress, r: number) {
  if (!n.parent || state.distance(n.pose) < 3 * r) {
    const bend = direct(n.pose, s.target, r, state.gear || 1);
    for (const moves of [bend, n.analytic]) {
      const result = attempt(s, n, moves, state, r);
      if (result.path) return result.path;
    }
  }
}

function validate(s: Site) {
  const v = s.profile;
  const g = s.target;
  const positive = [v.length, v.width, v.height, v.wheelbase, axleRadius(v)];
  const limits = [v.rearOverhang, v.frontOverhang, v.clearance, v.maxStep, v.maxGrade,
    g.positionTolerance ?? 0, g.headingTolerance ?? 0];
  if (!positive.every(x => Number.isFinite(x) && x > 0) || !limits.every(x => Number.isFinite(x) && x >= 0)
    || Math.abs(v.length - v.wheelbase - v.frontOverhang - v.rearOverhang) > 1e-8
    || v.clearance >= v.height) throw new RangeError("vehicle or tolerances");
  if (![s.start, g].every(p => [p.x, p.y, p.heading].every(Number.isFinite))) throw new RangeError("pose");
  if (!Number.isSafeInteger(s.poseCap ?? 0) || (s.poseCap ?? 0) < 0) throw new RangeError("pose cap");
  for (const o of s.obstacles ?? []) {
    if (!(o.bottomM <= o.topM) || o.polygon.length < 3 ||
      !o.polygon.every(p => p.every(Number.isFinite))) throw new RangeError("obstacle");
  }
}

export function plan(s: Site) {
  validate(s);
  const state = progress(s);
  const r = axleRadius(s.profile);
  const initial = check(s, s.start, s.start);
  if (initial) {
    state.record(s.start, initial);
    return state.fail(0);
  }
  if (state.reached(s.start, 0)) return receipt(s, [], 0);
  const queue: Node[] = [{ pose: s.start, cost: 0, order: 0, rank: 0, move: { steer: 0, distance: 0 },
    analytic: reedsShepp(s.start, s.target, r, state.gear) }];
  const best = new Map<string, number>();
  const closed = new Set<string>();
  let order = 0;
  while (queue.length) {
    const n = pop(queue);
    const code = key(n.pose, Math.sign(n.move.distance));
    if (closed.has(code) || n.cost > (best.get(code) ?? Infinity)) continue;
    if (closed.size >= (s.poseCap ?? 200000)) return state.fail(closed.size, true);
    closed.add(code);
    const path = expand(s, n, state, r);
    if (path) return receipt(s, path, closed.size);
    for (const move of primitives) {
      const step = attempt(s, n, [move], state, r);
      if (step.path) return receipt(s, step.path, closed.size);
      if (!step.end) continue;
      const k = key(step.end, Math.sign(move.distance));
      const cost = n.cost + 0.5 + (n.move.distance * move.distance < 0 ? 3 : 0);
      if (closed.has(k) || cost >= (best.get(k) ?? Infinity)) continue;
      best.set(k, cost);
      const analytic = reedsShepp(step.end, s.target, r, state.gear);
      push(queue, { pose: step.end, parent: n, move, cost, analytic, order: ++order,
        rank: cost + 2 * lengthOf(analytic) });
    }
  }
  return state.fail(closed.size);
}
