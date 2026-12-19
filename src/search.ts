// Weighted Hybrid A* with stable insertion order for equal priorities.
// The budget counts settled cells, including the root.
import { advance, norm, wrap, relative, cos, sin, type Move, type Pose } from "./motion.js";
import { axleRadius, type Site } from "./site.js";
import { direct, lengthOf, reedsShepp } from "./reeds.js";
import { check, prepare, type Prepared, receipt, samples, type Fault } from "./sweep.js";

interface Node {
  pose: Pose;
  parent?: Node;
  entered: boolean;
  move: Move;
  cost: number;
  rank: number;
  order: number;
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
function key(p: Pose, gear: number, entered: boolean) {
  const bin = Math.round(p.heading * 36 / Math.PI);
  return [Math.round(p.x * 5), Math.round(p.y * 5), (bin % 72 + 72) % 72, gear, +entered].join("/");
}

function fits(s: Site, p: Pose) {
  const g = s.target;
  const bay = g.bayFit!;
  const v = s.profile;
  const offset = v.length / 2 - v.rearOverhang;
  const q = relative(g, p);
  const c = cos(q.heading);
  const t = sin(q.heading);
  const half = v.width / 2 + bay.sideMargin;
  const end = v.length / 2 + bay.endMargin;
  return Math.abs(q.x + offset * (c - 1)) + end * Math.abs(c) + half * Math.abs(t) <= bay.length / 2 + 1e-9 &&
    Math.abs(q.y + offset * t) + end * Math.abs(t) + half * Math.abs(c) <= bay.width / 2 + 1e-9;
}

// A directed bay is entered when the axle crosses its near short edge
// in the prescribed gear. Leaving the rectangle cancels that entry.
function entry(s: Site, a: Pose, b: Pose, inside: boolean, gear: number, direction: number) {
  const g = s.target;
  const bay = g.bayFit;
  if (!bay || !gear) return false;
  const offset = s.profile.length / 2 - s.profile.rearOverhang;
  const q = relative(g, b);
  if (Math.abs(q.x - offset) > bay.length / 2 || Math.abs(q.y) > bay.width / 2) return false;
  if (inside || direction !== gear) return inside;
  const p = relative(g, a);
  const edge = offset - gear * bay.length / 2;
  if ((p.x - edge) * gear > 0 || p.x === q.x) return false;
  const t = (edge - p.x) / (q.x - p.x);
  return Math.abs(p.y + t * (q.y - p.y)) <= bay.width / 2;
}

function progress(s: Prepared) {
  const g = s.target;
  const distance = (p: Pose) => norm(p.x - g.x, p.y - g.y);
  const gear = g.direction === "reverse-in" ? -1 : g.direction ? 1 : 0;
  const targetFault = check(s, g, g);
  let closest = distance(s.start);
  let pose = s.start;
  let blocked = Infinity;
  let fault: Fault = { reason: "turning radius", ids: [] };
  function record(p: Pose, error?: Fault, refine?: () => Fault) {
    const d = distance(p);
    const score = error ? d + axleRadius(s.profile) * Math.abs(wrap(p.heading - g.heading)) : Infinity;
    if (error && score < blocked) {
      blocked = score;
      fault = refine?.() ?? error;
    }
    if (!error && d < closest) {
      closest = d;
      pose = p;
    }
  }
  function reached(p: Pose, direction: number, entered = false) {
    if (gear && gear !== direction) return false;
    if (g.bayFit) return (!gear || entered) && fits(s, p);
    return distance(p) <= (g.positionTolerance ?? 0.05) + 1e-8 &&
      Math.abs(wrap(p.heading - g.heading)) <= (g.headingTolerance ?? 0.02) + 1e-8;
  }
  function fail(poseCount: number, termination: "start blocked" | "search cap" | "search exhausted") {
    const reason = termination === "search cap" ? termination : fault.reason;
    return { ok: false as const, poseCount, pose, closest, targetFree: !targetFault,
      termination, targetObstruction: targetFault,
      reason, ids: fault.ids, obstruction: blocked < Infinity ? fault : undefined };
  }
  return { distance, gear, record, reached, fail };
}
type Progress = ReturnType<typeof progress>;

function firstContact(s: Prepared, p: Pose, move: Move, radius: number, error: Fault) {
  let lo = 0;
  let hi = move.distance;
  for (let i = 0; i < 20; i++) {
    const distance = (lo + hi) / 2;
    const end = advance(p, { steer: move.steer, distance }, radius);
    const fault = check(s, p, end);
    if (fault) {
      hi = distance;
      error = fault;
    } else lo = distance;
  }
  return error;
}

function attempt(s: Prepared, n: Node, moves: Move[], state: Progress, radius: number) {
  let p = n.pose;
  let entered = n.entered;
  for (const { pose, move, index, delta } of samples(p, moves, radius)) {
    const error = check(s, p, pose);
    if (error) {
      state.record(p, error, () => firstContact(s, p, { steer: move.steer, distance: delta }, radius, error));
      return {};
    }
    const direction = Math.sign(move.distance);
    entered = entry(s, p, pose, entered, state.gear, direction);
    p = pose;
    state.record(p);
    if (state.reached(p, direction, entered)) {
      return { path: trace(n, [...moves.slice(0, index), move]) };
    }
  }
  return { end: p, entered };
}

const primitives = [0.5, -0.5].flatMap(distance => [0, -1, 1].map(steer => ({ steer, distance })));

function expand(s: Prepared, n: Node, state: Progress, r: number, count: number) {
  if (count <= 30 || (count % 32 === 0 && state.distance(n.pose) < 3 * r)) {
    const bend = direct(n.pose, s.target, r, state.gear || 1);
    for (const moves of [bend, reedsShepp(n.pose, s.target, r, state.gear)]) {
      const result = attempt(s, n, moves, state, r);
      if (result.path) return result.path;
    }
  }
}

function validate(s: Prepared) {
  const v = s.profile;
  const g = s.target;
  const positive = [v.length, v.width, v.height, v.wheelbase, v.trackWidth, axleRadius(v)];
  const limits = [s.collisionMargin ?? 0, v.rearOverhang, v.frontOverhang, v.clearance, v.maxStep, v.maxGrade,
    g.positionTolerance ?? 0, g.headingTolerance ?? 0];
  if (typeof s.ground === "function") positive.push(s.minFeatureWidth ?? 0);
  if (g.bayFit) {
    positive.push(g.bayFit.width, g.bayFit.length);
    limits.push(g.bayFit.sideMargin, g.bayFit.endMargin);
  }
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

export function plan(input: Site) {
  const s = prepare(input);
  validate(s);
  const state = progress(s);
  const r = axleRadius(s.profile);
  const initial = check(s, s.start, s.start);
  if (initial) {
    state.record(s.start, initial);
    return state.fail(0, "start blocked");
  }
  if (state.reached(s.start, 0)) return receipt(s, [], 0);
  const queue: Node[] = [{ pose: s.start, entered: false, cost: 0, order: 0, rank: 0,
    move: { steer: 0, distance: 0 } }];
  const best = new Map<string, number>();
  const closed = new Set<string>();
  let order = 0;
  while (queue.length) {
    const n = pop(queue);
    const code = key(n.pose, Math.sign(n.move.distance), n.entered);
    if (closed.has(code) || n.cost > (best.get(code) ?? Infinity)) continue;
    if (closed.size >= (s.poseCap ?? 200000)) return state.fail(closed.size, "search cap");
    closed.add(code);
    const path = expand(s, n, state, r, closed.size);
    if (path) return receipt(s, path, closed.size);
    for (const move of primitives) {
      const step = attempt(s, n, [move], state, r);
      if (step.path) return receipt(s, step.path, closed.size);
      if (!step.end) continue;
      const k = key(step.end, Math.sign(move.distance), step.entered);
      const cost = n.cost + 0.5 + (n.move.distance * move.distance < 0 ? 3 : 0);
      if (closed.has(k) || cost >= (best.get(k) ?? Infinity)) continue;
      best.set(k, cost);
      const angle = Math.abs(wrap(step.end.heading - s.target.heading));
      const estimate = closed.size <= 30 ? lengthOf(reedsShepp(step.end, s.target, r, state.gear)) :
        Math.max(state.distance(step.end), r * angle);
      push(queue, { pose: step.end, entered: step.entered, parent: n, move, cost, order: ++order,
        rank: cost + 2 * estimate });
    }
  }
  return state.fail(closed.size, "search exhausted");
}
