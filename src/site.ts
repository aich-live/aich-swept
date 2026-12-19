// Dimensions in metres. Profile provenance and estimated values
// are listed by field in README.md.
import { local, type Pose, type Point } from "./motion.js";

export interface Profile {
  basis: string;
  length: number;
  width: number;
  height: number;
  frontOverhang: number;
  rearOverhang: number;
  wheelbase: number;
  kerbRadius: number;
  trackWidth: number;
  clearance: number;
  maxGrade: number;
  maxStep: number;
}
export const car: Profile = {
  basis: "Toyota UK Yaris 2025, 16 inch. Clearance and terrain limits unverified.",
  length: 3.94, width: 1.745, height: 1.5, frontOverhang: 0.79, rearOverhang: 0.59,
  trackWidth: 1.521, wheelbase: 2.56,
  kerbRadius: 5.2, clearance: 0.13, maxGrade: 0.25, maxStep: 0.05,
};
export const van: Profile = {
  basis: "Ford UK Transit Custom L1 DCiV 16 inch. Overhangs, clearance and terrain limits unverified.",
  length: 5.05, width: 2.275, height: 1.968, frontOverhang: 1, rearOverhang: 0.95,
  trackWidth: 1.73, wheelbase: 3.1,
  kerbRadius: 5.45, clearance: 0.15, maxGrade: 0.2, maxStep: 0.06,
};
export function axleRadius(v: Profile) {
  return Math.sqrt(v.kerbRadius * v.kerbRadius - v.wheelbase * v.wheelbase) - v.trackWidth / 2;
}
export interface Obstacle {
  id: string;
  kind: string;
  polygon: Point[];
  bottomM: number;
  topM: number;
  headroomM?: number;
}
type Vertex = [number, number, number];
export type Triangle = [Vertex, Vertex, Vertex];
export type Ground = ((x: number, y: number) => number) | Triangle[];
export type Entry = "nose-in" | "reverse-in";
export interface Target extends Pose {
  direction?: Entry;
  bayFit?: { length: number; width: number; sideMargin: number; endMargin: number };
  positionTolerance?: number;
  headingTolerance?: number;
}
export interface Site {
  start: Pose;
  target: Target;
  profile: Profile;
  collisionMargin?: number;
  obstacles?: Obstacle[];
  ground?: Ground;
  minFeatureWidth?: number;
  headroomM?: number;
  poseCap?: number;
}
export const thaiBays = {
  basis: "Thai Ministerial Regulation No. 41 (B.E. 2537), clauses 1, 2 and 4",
  // Excludes bays on a one-way aisle.
  perpendicular: { width: 2.4, length: 5 },
  parallel: { width: 2.4, length: 6 },
  angledAbove30: { width: 2.4, length: 5.5 },
  headroomM: 2.1,
};
export interface Bay {
  centre: Pose;
  width: number;
  length: number;
  profile: Profile;
  direction: Entry;
}
export function angled(b: Bay, angle: number) {
  const { centre, width, length, profile, direction } = b;
  if (width < profile.width || length < profile.length) throw new RangeError("bay size");
  const heading = centre.heading + angle + (direction === "reverse-in" ? Math.PI : 0);
  const frame = { ...centre, heading };
  const [x, y] = local(frame, profile.rearOverhang - profile.length / 2);
  const polygon = [-1, 1].flatMap(i => [local(frame, i * length / 2, i * width / 2),
    local(frame, -i * length / 2, i * width / 2)]);
  const target: Target = { x, y, heading, direction, positionTolerance: 0, headingTolerance: 0 };
  return { target, polygon };
}
export const perpendicular = (b: Bay) => angled(b, Math.PI / 2);
export const parallel = (b: Bay) => angled(b, 0);
