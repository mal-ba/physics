// node web/test.js : levels.h 와 값이 같은지, 자동 제어와 자유 낙하가 맞는지 확인
const fs = require('fs'), path = require('path'), assert = require('assert');
const B = require('./physics.js');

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
  const f = new B.Game(rng(1)); f.load(i); f.lv = { ...lv, damping: 0 }; f.theta = 0.01;
  while (Math.abs(f.theta) < 0.3) f.integrate(0);
  const theory = Math.acosh(30) / B.lambda(lv), err = f.time / theory - 1;
  assert(Math.abs(err) < 0.05, `Lv${i + 1} 낙하 시간 오차 ${err}`);
  console.log(`Lv${i + 1} ${lv.ko}: 자동 제어 ${ok}/${N} 클리어, 낙하 ${f.time.toFixed(3)}s (이론 ${theory.toFixed(3)}s)`);
  if (i < 8) assert(ok >= N * 0.9, '자동 제어 클리어율이 낮음');
});
