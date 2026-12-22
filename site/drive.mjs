// Level plot shared by the interactive plan and timing run.
// The gate is centred on x = 0. All lengths are in metres.
import { car, van } from "../dist/index.js";

/** @typedef {import("../dist/index.js").Obstacle} Obstacle */
/** @param {string} id @param {number} x @param {number} y
 * @param {number} w @param {number} h @param {string} kind @returns {Obstacle} */
function block(id, x, y, w, h, kind = "wall") {
  return { id, kind, bottomM: 0, topM: 2,
    polygon: [[x, y], [x + w, y], [x + w, y + h], [x, y + h]] };
}

/** @param {"van" | "car"} vehicle @param {number} width */
export function drive(vehicle, width) {
  const half = width / 2;
  return {
    profile: vehicle === "van" ? van : car,
    start: { x: -8, y: -7.6, heading: 0 },
    target: { x: 0, y: 4, heading: Math.PI / 2, direction: /** @type {const} */ ("nose-in") },
    poseCap: 120,
    obstacles: [
      block("left gate post", -half - 0.3, 0, 0.3, 0.4, "post"),
      block("right gate post", half, 0, 0.3, 0.4, "post"),
      block("left return", -3, 0, 2.7 - half, 0.2),
      block("right return", half + 0.3, 0, 4.2 - half, 0.2),
      block("west wall", -3.2, 0, 0.2, 9),
      block("east wall", 4.5, 0, 0.2, 9),
      block("back wall", -3.2, 9, 7.9, 0.2),
      block("tree trunk", -2.35, 2.8, 0.4, 0.4, "tree"),
      block("parked car", 2.1, 3.6, car.width, car.length, "car"),
      block("kerb", -10, -9.6, 15, 0.15),
    ],
  };
}
