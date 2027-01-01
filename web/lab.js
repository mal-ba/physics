// 물리 실험실: 해석해(src/physics.h)와 시뮬레이션 비교, 그리고 한계 측정(Limit Test).
// 화면과 무관해서 Node 에서도 돌아간다.
(function (root) {
  const B = typeof module !== 'undefined' ? require('./physics.js') : root.Balance;
  const { DT, FAIL_ANGLE, inertia, lambda, energy, rk4, euler, maxTorque } = B;
  const PI = Math.PI, deg = x => x * 180 / PI, rad = x => x * PI / 180;

  // ---- 해석해 ----
  const fallLinear = (lam, a, b) => Math.acosh(b / a) / lam;
  // 정지 상태 a 에서 b 까지의 정확한 시간. θ = a + u² 치환으로 특이점을 없애고 심프슨 적분
  function fallExact(lam, a, b, n = 4000) {
    const U = Math.sqrt(b - a), h = U / n;
    // cos a - cos(a+u²) = 2 sin(a+u²/2) sin(u²/2) : 뺄셈 오차가 없는 꼴
    const f = u => u === 0 ? 2 / Math.sqrt(2 * lam * lam * Math.sin(a))
      : 2 * u / Math.sqrt(4 * lam * lam * Math.sin(a + u * u / 2) * Math.sin(u * u / 2));
    let s = f(0) + f(U);
    for (let i = 1; i < n; i++) s += (i % 2 ? 4 : 2) * f(i * h);
    return s * h / 3;
  }
  function period(w0, A) { // 4K(sin(A/2))/w0, K 는 산술-기하 평균으로
    let a = 1, b = Math.cos(A / 2);
    for (let i = 0; i < 40; i++) [a, b] = [(a + b) / 2, Math.sqrt(a * b)];
    return 2 * PI / a / w0;
  }

  // ---- 시뮬레이션 ----
  const bare = lv => ({ ...lv, damping: 0, assist: 0, delay: 0, kick: 0, kickPeriod: 0 });
  // each(t, θ, ω) 가 false 를 돌려주면 멈춘다
  function simulate(lv, th, om, tEnd, each, torque = () => 0, method = rk4) {
    const I = inertia(lv);
    for (let n = 1; n * DT <= tEnd + 1e-9; n++) {
      [th, om] = method(lv, I, th, om, torque(n - 1));
      if (each(n * DT, th, om) === false) break;
    }
  }
  const rel = (sim, th) => Math.abs(sim - th) / Math.abs(th);
  // 표 한 줄. tol 이 null 이면 근사식 참고용이라 합격 판정을 하지 않는다
  const row = (what, unit, theory, sim, tol, abs = false) => {
    const err = abs ? Math.abs(sim - theory) : rel(sim, theory);
    return { what, unit, theory, sim, err, abs, ok: tol === null ? null : err <= tol };
  };

  const EXPERIMENTS = [
    {
      id: 'fall', name: '자유 낙하', law: 'θ(t) = θ₀ cosh(λt), 정확한 해는 에너지 적분',
      note: '손을 대지 않고 쓰러뜨립니다. 작은 각 근사(cosh)는 각이 커질수록 시뮬레이션보다 앞서갑니다.',
      param: { label: '시작 각도', unit: 'rad', min: 0.01, max: 0.3, step: 0.01, value: 0.05 }, y: 'θ [rad]',
      run(base, a) {
        const lv = bare(base), lam = lambda(lv), sim = [[0, a]], rows = [], targets = [0.4, 0.8, 1.4];
        let pt = 0, pth = a, pw = 0;
        simulate(lv, a, 0, 60, (t, th, om) => {
          sim.push([t, th]);
          while (targets.length && th >= targets[0]) {
            const g = targets.shift(), c = (om - pw) / (2 * DT), // 스텝 안은 등가속으로 보간
              tc = pt + 2 * (g - pth) / (pw + Math.sqrt(pw * pw + 4 * c * (g - pth)));
            rows.push(row(`${g} rad 도달 시간, 정확한 해`, 's', fallExact(lam, a, g), tc, 1e-4));
            rows.push(row(`${g} rad 도달 시간, cosh 근사`, 's', fallLinear(lam, a, g), tc, null));
          }
          pt = t; pth = th; pw = om;
          return targets.length > 0;
        });
        rows.push(row('λ, 가는 막대 근사 √(3g/2L)', '1/s', Math.sqrt(1.5 * lv.g / lv.L), lam, null));
        const lin = sim.map(([t]) => [t, a * Math.cosh(lam * t)]).filter(p => p[1] <= 1.6);
        return { series: [['시뮬레이션', sim], ['cosh 근사', lin]], rows };
      },
    },
    {
      id: 'period', name: '진자 주기', law: 'T = 4K(sin(A/2)) / ω₀, 작은 진폭이면 2π/ω₀',
      note: '막대를 거꾸로 매달아 흔듭니다. 세웠을 때 넘어지는 지수 λ가 그대로 진동수 ω₀가 됩니다.',
      param: { label: '진폭', unit: '°', min: 5, max: 170, step: 5, value: 90 }, y: 'φ [°]',
      run(base, d) {
        const lv = bare(base), w0 = lambda(lv), A = rad(d), T = period(w0, A), sim = [[0, d]], cross = [];
        let prev = A;
        simulate(lv, PI + A, 0, 6 * T, (t, th) => {
          const p = th - PI;
          if (t <= 3 * T) sim.push([t, deg(p)]);
          if (prev > 0 && p <= 0) cross.push(t - DT + prev / (prev - p) * DT);
          prev = p;
        });
        const Ts = (cross.at(-1) - cross[0]) / (cross.length - 1);
        return {
          series: [['시뮬레이션', sim], ['작은 진폭 근사', sim.map(([t]) => [t, d * Math.cos(w0 * t)])]],
          rows: [row('주기, 타원적분', 's', T, Ts, 1e-4), row('주기, 작은 진폭 근사', 's', 2 * PI / w0, Ts, null)],
        };
      },
    },
    {
      id: 'energy', name: '에너지 보존', law: 'E = ½Iω² + mg(L/2)cosθ = 일정',
      note: '10초 동안 놔두고 에너지 오차를 봅니다. Euler는 출렁이지만 쌓이지 않고, 게임이 쓰는 RK4는 거의 0입니다.',
      param: { label: '시작 각도', unit: 'rad', min: 0.1, max: 3, step: 0.1, value: 0.3 }, y: '(E − E₀) / mgL',
      run(base, a) {
        const lv = bare(base), I = inertia(lv), E0 = energy(lv, I, a, 0), series = [], rows = [];
        // Euler 오차는 λ·DT 에 비례하므로 허용치도 막대에 맞춘다
        for (const [name, m, tol] of [['Euler', euler, lambda(lv) * DT], ['RK4', rk4, 1e-5]]) {
          const pts = [[0, 0]]; let worst = 0;
          simulate(lv, a, 0, 10, (t, th, om) => {
            const e = (energy(lv, I, th, om) - E0) / (lv.mass * lv.g * lv.L);
            worst = Math.max(worst, Math.abs(e)); pts.push([t, e]);
          }, undefined, m);
          series.push([name, pts]);
          rows.push(row(`최대 오차 / mgL, ${name}`, '', 0, worst, tol, true));
        }
        return { series, rows };
      },
    },
    {
      id: 'work', name: '일-에너지', law: 'ΔE = ∫τω dt − ∫bω² dt',
      note: '0.2초마다 바뀌는 무작위 토크와 감쇠를 걸고, 해 준 일의 합이 에너지 변화와 같은지 봅니다.',
      param: { label: '토크 크기 τmax / (mgL/2)', unit: '', min: 0.1, max: 1.5, step: 0.1, value: 0.8 }, y: '에너지 [J]',
      run(base, k) {
        const lv = { ...bare(base), authority: k }, I = inertia(lv), tm = maxTorque(lv);
        lv.damping = 0.1 * I * lambda(lv);
        let s = 7, u = 0, w = 0, Wm = 0, Wd = 0, worst = 0, big = 0;
        const rnd = () => (s = s * 48271 % 2147483647) / 2147483647 * 2 - 1;
        const E0 = energy(lv, I, 0.2, 0), dE = [[0, 0]], wm = [[0, 0]], wd = [[0, 0]];
        simulate(lv, 0.2, 0, 6, (t, th, om) => {
          Wm += u * (w + om) / 2 * DT; Wd += lv.damping * (w * w + om * om) / 2 * DT; w = om;
          const e = energy(lv, I, th, om) - E0;
          worst = Math.max(worst, Math.abs(e - (Wm - Wd))); big = Math.max(big, Math.abs(Wm), Math.abs(Wd));
          dE.push([t, e]); wm.push([t, Wm]); wd.push([t, -Wd]);
        }, n => n % 100 ? u : u = rnd() * tm);
        return {
          series: [['ΔE', dE], ['토크가 한 일', wm], ['감쇠가 한 일', wd]],
          rows: [row('6초 뒤 ΔE와 일의 합', 'J', Wm - Wd, dE.at(-1)[1], null), row('최대 |ΔE − ΣW| / 최대 일', '', 0, worst / big, 1e-3, true)],
        };
      },
    },
    {
      id: 'damped', name: '감쇠 진동', law: 'γ = b/2I, ω_d = √(ω₀² − γ²)',
      note: '마찰을 넣고 작게 흔듭니다. 진폭이 e^(−γt) 포락선을 따라 줄어듭니다.',
      param: { label: '감쇠비 γ/ω₀', unit: '', min: 0.02, max: 0.2, step: 0.01, value: 0.08 }, y: 'φ [rad]',
      run(base, z) {
        const lv = bare(base), I = inertia(lv), w0 = lambda(lv), g = z * w0, wd = Math.sqrt(w0 * w0 - g * g), A = 0.03;
        lv.damping = 2 * I * g;
        const sim = [[0, A]], tp = [], ap = []; let pw = 0;
        simulate(lv, PI + A, 0, 6.5 * 2 * PI / wd, (t, th, om) => {
          sim.push([t, th - PI]);
          if (pw > 0 && om <= 0) { tp.push(t - DT + pw / (pw - om) * DT); ap.push(Math.log(th - PI)); }
          pw = om;
        });
        const n = tp.length, mt = tp.reduce((a, b) => a + b) / n, ma = ap.reduce((a, b) => a + b) / n;
        let sxy = 0, sxx = 0;
        tp.forEach((t, i) => { sxy += (t - mt) * (ap[i] - ma); sxx += (t - mt) ** 2; });
        const env = s => sim.map(([t]) => [t, s * A * w0 / wd * Math.exp(-g * t)]);
        return {
          series: [['시뮬레이션', sim], ['이론 포락선', [...env(1), null, ...env(-1)]]],
          rows: [row('감쇠율 γ', '1/s', g, -sxy / sxx, 1e-2), row('감쇠 진동수 ω_d', 'rad/s', wd, 2 * PI * (n - 1) / (tp.at(-1) - tp[0]), 1e-3)],
        };
      },
    },
    {
      id: 'recover', name: '회복 한계각', law: 'θmax = asin(2τmax / mgL)',
      note: '기울어진 채 정지한 막대를 최대 토크로 세워 봅니다. 한계각에서 1° 차이로 운명이 갈립니다.',
      param: { label: '토크 비율 τmax / (mgL/2)', unit: '', min: 0.1, max: 0.95, step: 0.05, value: 0.5 }, y: 'θ [°]',
      run(base, k) {
        const lv = { ...bare(base), authority: k }, tm = maxTorque(lv), th0 = Math.asin(k);
        const go = (a, pts) => {
          let up = false;
          simulate(lv, a, 0, 10, (t, th) => { pts?.push([t, deg(th)]); up = th <= 0; return !up && th < PI / 2; }, () => -tm);
          return up;
        };
        let lo = 0, hi = PI / 2;
        for (let i = 0; i < 30; i++) { const m = (lo + hi) / 2; if (go(m)) lo = m; else hi = m; }
        const line = d => { const p = [[0, deg(th0) + d]]; go(th0 + rad(d), p); return p; };
        const a = line(-1), b = line(1), end = Math.max(a.at(-1)[0], b.at(-1)[0]);
        return {
          series: [['한계각 − 1°', a], ['한계각 + 1°', b], ['이론 한계각', [[0, deg(th0)], [end, deg(th0)]]]],
          rows: [row('한계각', '°', deg(th0), deg(lo), 0.05, true)],
        };
      },
    },
  ];

  // ---- 한계 측정 (Limit Test) ----
  // 단계마다 막대를 짧게 해서 λ 만 키운다. 토크 비율, 시작 각, 외란(ω/λ)은 무차원으로 고정하므로
  // 단계 사이의 차이는 "λ × 반응 시간" 하나뿐이다.
  const LIMIT = { stages: 21, first: 1.2, ratio: 1.12, hold: 5, tries: 3, calib: 1.5, calibMin: 1.3, calibMax: 1.9 };
  // calib: 반응 시간을 아는 가상 플레이어로 재면 1/λc 가 반응 시간의 1.3~1.9배(대체로 1.5배)로 나온다 → 나눠서 보정
  function limitLevel(stage) {
    const target = LIMIT.first * LIMIT.ratio ** stage;
    const lv = { ko: '한계 측정', en: 'Limit', L: 1, g: 9.81, mass: 1, authority: 2, damping: 0, assist: 0, delay: 0, kick: 0.15 * target, kickPeriod: 1.5, tilt0: 0.05 };
    let lo = 0.005, hi = 4; // λ(L) 은 단조 감소. 캡슐 관성까지 포함해 L 을 맞춘다
    for (let i = 0; i < 50; i++) { lv.L = (lo + hi) / 2; if (lambda(lv) > target) lo = lv.L; else hi = lv.L; }
    return lv;
  }
  class LimitTest {
    constructor() { this.stage = 0; this.tries = LIMIT.tries; this.done = false; }
    get level() { return limitLevel(this.stage); }
    pass() { this.stage++; this.tries = LIMIT.tries; if (this.stage >= LIMIT.stages) this.done = true; }
    fail() { if (--this.tries <= 0) this.done = true; }
    // 마지막으로 버틴 λ 와 처음 실패한 λ 사이에 한계 λc 가 있다
    get result() {
      if (!this.stage) return null;
      const lam = s => LIMIT.first * LIMIT.ratio ** s, open = this.stage >= LIMIT.stages;
      const lc = open ? lam(this.stage - 1) : lam(this.stage - 0.5);
      return {
        lambda: lc, tau: 1 / lc, reaction: 1 / lc / LIMIT.calib,
        low: open ? 0 : 1 / lam(this.stage) / LIMIT.calibMax, high: 1 / lam(this.stage - 1) / LIMIT.calibMin,
      };
    }
  }

  const api = { EXPERIMENTS, LIMIT, LimitTest, limitLevel, fallExact, fallLinear, period };
  if (typeof module !== 'undefined') module.exports = api; else root.Lab = api;
})(globalThis);
