// 손끝 → 관절 (viz/web/front/ik.ts): 일곱 관절 팔에서 닿는 자세는 닿고, 한계를 안 넘고, 먼 곳은 안 닿는다고 말한다.   node tests/test_ik.mjs
import assert from 'node:assert/strict';
import { solve } from '../../../libs/openarm-srf/viz/web/front/ik.ts';

const multiply = (a, b) => a.map((row) => [0, 1, 2, 3].map((c) => row.reduce((sum, value, k) => sum + value * b[k][c], 0)));
const shift = (x, y, z) => [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]];
const rotate = (axis, angle) => {
  const c = Math.cos(angle), s = Math.sin(angle), [i, j] = [[1, 2], [2, 0], [0, 1]][axis], m = shift(0, 0, 0);
  m[i][i] = c, m[j][j] = c, m[i][j] = -s, m[j][i] = s;
  return m;
};
// z y z y z y x, 0 이면 곧게 아래로 뻗는다 (OpenArm 처럼 특이 자세에서 시작한다)
const axes = [2, 1, 2, 1, 2, 1, 0], lengths = [0.05, 0.05, 0.12, 0.12, 0.12, 0.1, 0.02];
const limits = axes.map((_, i) => (i === 3 ? { lower: 0, upper: 2.4 } : { lower: -1.6, upper: 1.6 }));
const forward = (q) => {
  let at = shift(0, 0, 0.8);
  const joints = axes.map((axis, i) => {
    at = multiply(at, rotate(axis, q[i]));
    const joint = { point: at.slice(0, 3).map((row) => row[3]), axis: at.slice(0, 3).map((row) => row[axis]) };
    at = multiply(at, shift(0, 0, -lengths[i]));
    return joint;
  });
  return { tip: multiply(at, shift(0, 0, -0.1)), joints };
};
const reach = (target, start) => {
  const { q, reached } = solve(forward, start, limits, target);
  q.forEach((value, i) => assert.ok(value >= limits[i].lower && value <= limits[i].upper));
  const { tip } = forward(q);
  return { reached, q, away: Math.hypot(...[0, 1, 2].map((k) => tip[k][3] - target[k][3])) };
};

const straight = axes.map(() => 0), bent = [0.2, 0.3, 0.1, 1.2, 0, 0.4, 0.1];
const up = multiply(shift(0, 0, 0.1), forward(straight).tip);  // 곧은 팔에서 손을 10 cm 위로: 첫 관절값으로는 길이 안 보인다
assert.ok(reach(up, straight).reached, 'straight up');
let random = 7, met = 0;
const next = () => (random = random * 16807 % 2147483647) / 2147483647;
for (let n = 0; n < 100; ++n) {
  const q = limits.map(({ lower, upper }) => lower + (upper - lower) * (0.15 + 0.7 * next()));
  const found = reach(forward(q).tip, bent);
  if (found.reached) ++met, assert.ok(found.away < 0.0021);
}
assert.ok(met >= 90, `reached ${met} of 100`);
const little = reach(multiply(shift(0.01, 0, 0.01), forward(bent).tip), bent);  // 조금 끌면 조금만 움직인다
assert.ok(little.reached && little.q.every((value, i) => Math.abs(value - bent[i]) < 0.25), String(little.q));
assert.equal(reach(multiply(shift(2, 0, 0), forward(bent).tip), bent).reached, false);
console.log(`ik ok (${met} of 100)`);
