// node web/test.js : levels.h 와 값이 같은지, 자동 제어, 물리 실험, 한계 측정이 맞는지 확인
const fs = require('fs'), path = require('path'), assert = require('assert');
const B = require('./physics.js'), Lab = require('./lab.js');

const src = fs.readFileSync(path.join(__dirname, '../src/levels.h'), 'utf8');
const rows = [...src.matchAll(/^\s*\{"([^"]+)",\s*"([^"]+)",([^}]+)\}/gm)]
  .map(m => [m[1], m[2], ...m[3].split(',').map(Number)]);
assert.deepStrictEqual(B.LEVELS.map(l => Object.values(l)), rows, 'physics.js 와 levels.h 의 난이도 값이 다름');
const cpp = name => Number(src.match(new RegExp(name + '\\s*=\\s*([\\d.]+)'))[1]);
assert.strictEqual(B.CLEAR_TIME, cpp('kClearTime'));
assert.strictEqual(B.FAIL_ANGLE, cpp('kFailAngle'));
console.log('levels.h 일치');

function rng(s) { // mulberry32
  return () => { s = s + 0x6D2B79F5 | 0; let t = Math.imul(s ^ s >>> 15, 1 | s);
    t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; };
}
const N = 50;
B.LEVELS.forEach((lv, i) => {
  let ok = 0;
  for (let s = 0; s < N; s++) {
    const g = new B.Game(rng(s)); g.autopilot = true; g.load(i);
    while (!g.fallen && !g.cleared) g.step(0);
    ok += g.cleared;
  }
  console.log(`Lv${i + 1} ${lv.ko}: 자동 제어 ${ok}/${N} 클리어`);
  assert(ok >= N * 0.9, '자동 제어 클리어율이 낮음');
});

// 일-에너지 장부
{
  const g = new B.Game(rng(3)); g.load(5);
  for (let n = 0; n < 250 && !g.fallen; n++) g.step(Math.sin(n / 20));
  assert(Math.abs(g.residual) < 1e-3 * Math.abs(g.Wmotor), '일-에너지 장부가 맞지 않음');
}

// 모든 실험을 모든 막대와 슬라이더 양 끝, 기본값으로 실행
let judged = 0;
for (const e of Lab.EXPERIMENTS) for (const lv of B.LEVELS) for (const v of [e.param.min, e.param.value, e.param.max])
  for (const r of e.run(lv, v).rows) {
    assert(Number.isFinite(r.sim) && Number.isFinite(r.theory), `${e.name} ${lv.ko} ${v}: 숫자가 아님`);
    if (r.ok === null) continue;
    judged++;
    assert(r.ok, `${e.name} ${lv.ko} ${v}: ${r.what} 이론 ${r.theory} 시뮬 ${r.sim} 오차 ${r.err}`);
  }
console.log(`실험 ${judged}개 판정 모두 통과`);

// 한계 측정이 정말 반응 시간을 재는가: 반응 시간을 아는 가상 플레이어(지연된 PD 판단, 좌우 키만 사용)로 검증
console.log('가상 플레이어 반응 시간 → 측정값 1/λc (5회 중앙값)');
let prev = 0;
for (const tau of [0.08, 0.12, 0.16, 0.2, 0.25, 0.3]) {
  const est = [];
  for (let s = 0; s < 5; s++) {
    const t = new Lab.LimitTest(), r = rng(s * 97 + 5);
    while (!t.done) {
      const g = new B.Game(r); g.use(t.level);
      const seen = [], n = Math.round(tau / B.DT);
      while (!g.fallen && g.survive < Lab.LIMIT.hold) {
        seen.push([g.theta, g.omega]);
        const [th, om] = seen.length > n ? seen.shift() : [0, 0], e = th + om / g.lam;
        g.step(Math.abs(e) < 0.03 ? 0 : -Math.sign(e) * (Math.abs(e) < 0.2 ? 0.3 : 1));
      }
      if (g.fallen) t.fail(); else t.pass();
    }
    est.push(t.result ? t.result.tau : Infinity);
  }
  const m = est.sort((a, b) => a - b)[2];
  console.log(`  ${tau.toFixed(2)}s → ${m.toFixed(3)}s (비율 ${(m / tau).toFixed(2)})`);
  assert(m >= prev, '반응 시간이 길수록 측정값도 커야 함');
  assert(m / tau > Lab.LIMIT.calibMin && m / tau < Lab.LIMIT.calibMax, '보정 계수 범위를 벗어남');
  prev = m;
}
