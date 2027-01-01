// Balance Lab 물리 (src/main.cpp 의 Game 을 브라우저용으로 옮긴 것). 화면과 무관해서 Node 에서도 돌아간다.
// 난이도 값은 src/levels.h 와 같아야 한다. 어긋나면 `node web/test.js` 가 실패한다.
(function (root) {
  const LEVELS = [
    //  ko            en              L     g      m    k     damp  assist delay  kick kickT tilt0
    ['기초', 'Basic', 1.20, 5.00, 1.0, 1.60, 0.80, 0.60, 0.000, 0.0, 0.0, 0.03],
    ['초급', 'Beginner', 1.00, 9.81, 1.0, 1.40, 0.40, 0.30, 0.000, 0.0, 0.0, 0.05],
    ['중급', 'Intermediate', 0.80, 9.81, 1.0, 1.20, 0.15, 0.00, 0.000, 0.3, 4.0, 0.05],
    ['상급', 'Upper', 0.65, 9.81, 1.0, 1.00, 0.05, 0.00, 0.020, 0.5, 3.5, 0.06],
    ['고급', 'Advanced', 0.50, 9.81, 1.0, 0.85, 0.00, 0.00, 0.030, 0.7, 3.0, 0.06],
    ['심화', 'Deep', 0.45, 11.00, 1.0, 0.75, 0.00, 0.00, 0.040, 0.9, 3.0, 0.07],
    ['최상위', 'Elite', 0.40, 13.00, 1.0, 0.65, 0.00, 0.00, 0.050, 1.0, 2.5, 0.07],
    ['전문가', 'Expert', 0.35, 15.00, 1.0, 0.55, 0.00, 0.00, 0.045, 1.2, 2.5, 0.08],
    ['마스터', 'Master', 0.30, 18.00, 1.0, 0.50, 0.00, 0.00, 0.040, 1.3, 2.0, 0.08],
    ['그랜드마스터', 'Grandmaster', 0.25, 24.79, 1.0, 0.45, 0.00, 0.00, 0.035, 1.4, 2.0, 0.08],
    ['전설', 'Legend', 0.20, 30.00, 1.0, 0.40, 0.00, 0.00, 0.030, 1.5, 1.8, 0.09],
    ['신', 'God', 0.15, 40.00, 1.0, 0.35, 0.00, 0.00, 0.022, 1.5, 1.5, 0.10],
  ].map(([ko, en, L, g, mass, authority, damping, assist, delay, kick, kickPeriod, tilt0]) =>
    ({ ko, en, L, g, mass, authority, damping, assist, delay, kick, kickPeriod, tilt0 }));

  const DT = 0.002, CLEAR_TIME = 20, FAIL_ANGLE = 1.4;
  const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
  const maxTorque = lv => lv.authority * lv.mass * lv.g * lv.L / 2;
  const recoverAngle = lv => lv.authority >= 1 ? FAIL_ANGLE : Math.asin(lv.authority);

  // 피벗 기준 관성 모멘트. MuJoCo 의 capsule(원기둥 + 양끝 반구)과 같은 식이라 mL²/3 보다 조금 크다.
  function inertia(lv) {
    const L = lv.L, r = Math.max(0.012, L * 0.025);
    const ms = lv.mass * (4 * r / 3) / (L + 4 * r / 3), mc = lv.mass - ms;
    return mc * (3 * r * r + L * L) / 12 + ms * (0.4 * r * r + L * L / 4 + 3 * L * r / 8)
      + lv.mass * L * L / 4;
  }

  // 넘어지는 지수 λ = sqrt(mg(L/2)/I). 1/λ 가 넘어지는 시간 상수다.
  const lambda = lv => Math.sqrt(lv.mass * lv.g * lv.L / 2 / inertia(lv));
  const accel = (lv, I, th, om, torque) => (lv.mass * lv.g * lv.L / 2 * Math.sin(th) + torque - lv.damping * om) / I;
  const energy = (lv, I, th, om) => I * om * om / 2 + lv.mass * lv.g * lv.L / 2 * Math.cos(th);

  // MuJoCo 의 RK4 와 같은 순서 (게임의 적분기)
  function rk4(lv, I, th, om, u) {
    const h = DT / 2, a1 = accel(lv, I, th, om, u);
    const v2 = om + h * a1, a2 = accel(lv, I, th + h * om, v2, u);
    const v3 = om + h * a2, a3 = accel(lv, I, th + h * v2, v3, u);
    const v4 = om + DT * a3, a4 = accel(lv, I, th + DT * v3, v4, u);
    return [th + DT / 6 * (om + 2 * v2 + 2 * v3 + v4), om + DT / 6 * (a1 + 2 * a2 + 2 * a3 + a4)];
  }
  // MuJoCo 기본 적분기: semi-implicit Euler, 감쇠 항만 implicit (에너지 비교 실험용)
  function euler(lv, I, th, om, u) {
    om += DT * accel(lv, I, th, om, u) * I / (I + DT * lv.damping);
    return [th + DT * om, om];
  }

  class Game {
    constructor(random = Math.random) { this.random = random; this.autopilot = false; this.load(0); }

    get residual() { return this.dE - (this.Wmotor - this.Wdamp + this.Wpush); }

    load(i) {
      this.level = clamp(i, 0, LEVELS.length - 1);
      this.use(LEVELS[this.level]);
    }

    use(lv) {
      this.lv = lv;
      this.I = inertia(lv);
      this.lam = lambda(lv);
      this.reset();
    }

    reset() {
      this.theta = this.random() < 0.5 ? this.lv.tilt0 : -this.lv.tilt0;
      this.omega = 0;
      this.time = 0;
      // 일-에너지 장부: ΔE = W_motor - W_damp + W_push
      this.E0 = energy(this.lv, this.I, this.theta, 0);
      this.dE = this.Wmotor = this.Wdamp = this.Wpush = 0;
      this.trail = [];
      this.tick = 0;
      this.survive = 0;
      this.fallen = this.cleared = false;
      this.applied = 0;
      this.delayBuf = [];
      this.kickAt = -1;
      this.kickDir = 0;
      this.scheduleKick();
    }

    scheduleKick() {
      const T = this.lv.kickPeriod;
      this.nextKick = T > 0 ? this.time + T * (0.6 + 0.8 * this.random()) : Infinity;
    }

    pdTorque() {
      const lv = this.lv, I = this.I, lam = this.lam;
      const ld = Math.min(lam * lv.delay, 1);
      return -(3 - 1.5 * ld) * I * lam * lam * this.theta - (1.6 - 0.4 * ld) * I * lam * this.omega;
    }

    integrate(torque) {
      const w0 = this.omega;
      [this.theta, this.omega] = rk4(this.lv, this.I, this.theta, w0, torque);
      this.time += DT;
      if (this.fallen) return;
      this.Wmotor += torque * (w0 + this.omega) / 2 * DT;
      this.Wdamp += this.lv.damping * (w0 * w0 + this.omega * this.omega) / 2 * DT;
      this.dE = energy(this.lv, this.I, this.theta, this.omega) - this.E0;
      if (++this.tick % 5 === 0) {
        this.trail.push([this.theta, this.omega]);
        if (this.trail.length > 600) this.trail.shift();
      }
    }

    step(input) {
      const lv = this.lv, tmax = maxTorque(lv);
      let cmd = 0;
      if (!this.fallen) cmd = this.autopilot ? this.pdTorque() : input * tmax + lv.assist * this.pdTorque();
      this.delayBuf.push(clamp(cmd, -tmax, tmax));
      this.applied = this.delayBuf.length > Math.round(lv.delay / DT) ? this.delayBuf.shift() : 0;

      if (!this.fallen && this.time >= this.nextKick) {
        this.kickDir = this.random() < 0.5 ? 1 : -1;
        const before = this.omega;
        this.omega += this.kickDir * lv.kick;
        this.Wpush += this.I * (this.omega * this.omega - before * before) / 2;
        this.kickAt = this.time;
        this.scheduleKick();
      }
      this.integrate(this.applied);

      if (!this.fallen) {
        this.survive += DT;
        if (this.survive >= CLEAR_TIME) this.cleared = true;
        if (Math.abs(this.theta) > FAIL_ANGLE) this.fallen = true;
      } else if (Math.abs(this.theta) > Math.PI / 2) { // 바닥판에 부딪힘 (연출용, 기록과 무관)
        this.theta = Math.sign(this.theta) * Math.PI / 2;
        this.omega *= -0.3;
      }
    }
  }

  const api = { LEVELS, DT, CLEAR_TIME, FAIL_ANGLE, maxTorque, lambda, recoverAngle, inertia, energy, rk4, euler, Game };
  if (typeof module !== 'undefined') module.exports = api; else root.Balance = api;
})(globalThis);
