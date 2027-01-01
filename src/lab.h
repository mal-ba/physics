#pragma once
// 물리 법칙 실험실: MuJoCo 시뮬레이션 결과를 physics.h 의 해석해와 정량 비교한다.
//   balance_game --lab        결과 표 출력 (실패가 있으면 종료 코드 1)
//   balance_game --lab --csv  보고서용 시계열 CSV 도 저장 (lab_*.csv)
//
// main.cpp 에서 buildModel / poleRadius 정의 뒤에 include 된다.

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "levels.h"
#include "physics.h"

namespace lab {

// 한 번의 비교 결과
struct Row {
    std::string law;       // 법칙
    std::string what;      // 비교 대상
    double theory, sim;    // 이론값, 시뮬레이션 값
    double err;            // 비교 오차 (상대 또는 절대, unit 참고)
    double tol;            // 허용 오차 (<0 이면 참고용: 판정 안 함)
    const char* unit;      // "rel" / "abs" / "deg"
};

// RAII 시뮬레이션 핸들
struct Sim {
    mjModel* m = nullptr;
    mjData* d = nullptr;
    double I = 0, mass = 0, g = 0, L = 0;
    explicit Sim(const Level& lv, int integrator = mjINT_EULER) {
        m = buildModel(lv);
        m->opt.integrator = integrator;
        d = mj_makeData(m);
        mj_forward(m, d);
        I = d->qM[0];  // 관절 기준 관성 모멘트 (MuJoCo 가 질량 분포로 계산한 값)
        mass = lv.mass; g = lv.g; L = lv.L;
    }
    ~Sim() { mj_deleteData(d); mj_deleteModel(m); }
    Sim(const Sim&) = delete;
    Sim& operator=(const Sim&) = delete;

    void set(double theta, double omega) {
        mj_resetData(m, d);
        d->qpos[0] = theta;
        d->qvel[0] = omega;
        mj_forward(m, d);
    }
    double th() const { return d->qpos[0]; }
    double om() const { return d->qvel[0]; }
    double dt() const { return m->opt.timestep; }
    double E() const { return phys::energy(I, mass, g, L, th(), om()); }
    double lam() const { return phys::lambda(I, mass, g, L); }
};

// 실험용 기본 막대: 감쇠·보조·지연·외란 없음, 토크 한계는 넉넉히
inline Level baseLevel(int idx = 4) {
    Level lv = kLevels[idx];
    lv.damping = 0; lv.assist = 0; lv.delay = 0; lv.kick = 0; lv.kickPeriod = 0;
    return lv;
}

inline double rel(double a, double b) { return std::fabs(a - b) / std::max(std::fabs(b), 1e-300); }

// ---------------------------------------------------------------------------
// 1. 관성 모멘트 + 평행축 정리
// ---------------------------------------------------------------------------
inline void inertia(std::vector<Row>& out) {
    for (int idx : {0, 4, 11}) {
        Level lv = baseLevel(idx);
        Sim s(lv);
        double r = poleRadius(lv);
        double Icap = phys::inertiaCapsule(lv.mass, lv.L, r);
        double Irod = phys::inertiaThinRod(lv.mass, lv.L);
        char what[96];
        std::snprintf(what, sizeof(what), "I capsule L=%.2f r=%.3f [kg m2]", lv.L, r);
        out.push_back({"Parallel axis I=Icm+md^2", what, Icap, s.I, rel(s.I, Icap), 1e-6, "rel"});
        std::snprintf(what, sizeof(what), "  thin rod mL^2/3 (approx) L=%.2f", lv.L);
        out.push_back({"", what, Irod, s.I, rel(s.I, Irod), -1, "rel"});
    }
}

// ---------------------------------------------------------------------------
// 2. 회전 운동 방정식 I θ'' = m g (L/2) sin θ + τ − b ω  (무작위 상태 200개)
// ---------------------------------------------------------------------------
inline void newton(std::vector<Row>& out) {
    Level lv = baseLevel(4);
    lv.damping = 0.07;
    lv.authority = 3.0;
    Sim s(lv);
    double tmax = s.m->actuator_ctrlrange[1];
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> uth(-phys::kPi, phys::kPi), uom(-10, 10), utau(-1, 1);
    double worst = 0, scale = 0;
    for (int i = 0; i < 200; ++i) {
        s.set(uth(rng), uom(rng));
        double tau = utau(rng) * tmax;
        s.d->ctrl[0] = tau;
        mj_forward(s.m, s.d);
        double a = phys::angularAccel(s.I, lv.mass, lv.g, lv.L, lv.damping, s.th(), s.om(), tau);
        worst = std::max(worst, std::fabs(s.d->qacc[0] - a));
        scale = std::max(scale, std::fabs(a));
    }
    out.push_back({"Newton (rotation) I a = sum tau", "max |qacc - formula| / max|a|",
                   0.0, worst / scale, worst / scale, 1e-9, "abs"});
}

// ---------------------------------------------------------------------------
// 3. 역진자 자유 낙하: 선형 cosh 해 vs 비선형 정확 해(에너지 적분) vs 시뮬레이션
// ---------------------------------------------------------------------------
inline void freeFall(std::vector<Row>& out, bool csv) {
    Level lv = baseLevel(4);
    Sim s(lv, mjINT_RK4);
    const double th0 = 0.01;
    const double lamRod = std::sqrt(3.0 * lv.g / (2.0 * lv.L));
    const double lam = s.lam();
    s.set(th0, 0.0);
    std::ofstream f;
    if (csv) { f.open("lab_freefall.csv"); f << "t,theta_sim,theta_linear\n"; }
    const double targets[] = {0.1, 0.3, 0.8, 1.4};
    int k = 0;
    double prevT = 0, prevTh = th0;
    while (k < 4) {
        mj_step(s.m, s.d);
        double t = s.d->time, th = s.th();
        if (csv) f << t << "," << th << "," << th0 * std::cosh(lam * t) << "\n";
        while (k < 4 && th >= targets[k]) {
            double tc = prevT + (targets[k] - prevTh) / (th - prevTh) * (t - prevT);  // 선형 보간
            double tex = phys::fallTimeExact(lam, th0, targets[k]);
            double tlin = phys::fallTimeLinear(lam, th0, targets[k]);
            char what[96];
            std::snprintf(what, sizeof(what), "fall time 0.01 -> %.1f rad, exact (energy) [s]", targets[k]);
            out.push_back({k == 0 ? "Inverted pendulum fall" : "", what, tex, tc, rel(tc, tex), 1e-4, "rel"});
            std::snprintf(what, sizeof(what), "  linear acosh(th/th0)/lambda (approx)");
            out.push_back({"", what, tlin, tc, rel(tc, tlin), -1, "rel"});
            ++k;
        }
        prevT = t; prevTh = th;
    }
    out.push_back({"", "  lambda: thin rod sqrt(3g/2L) vs capsule [1/s]", lamRod, lam,
                   rel(lam, lamRod), -1, "rel"});
}

// ---------------------------------------------------------------------------
// 4. 역학적 에너지 보존 (제어·감쇠 없음, 10 s 동안 크게 회전)
//    적분기마다 에너지 오차가 어떻게 다른지도 비교
// ---------------------------------------------------------------------------
inline void energyConservation(std::vector<Row>& out, bool csv) {
    Level lv = baseLevel(4);
    const int integ[] = {mjINT_EULER, mjINT_RK4};
    const char* names[] = {"Euler (semi-implicit)", "RK4"};
    // Euler 는 O(dt) 크기로 진동하지만 누적되지 않는다(심플렉틱). RK4 는 O(dt^4).
    const double tols[] = {1e-2, 1e-6};
    const double driftTols[] = {1e-3, 1e-6};
    std::vector<std::vector<double>> traces(2);
    double t_end = 10.0, dt = 0;
    for (int i = 0; i < 2; ++i) {
        Sim s(lv, integ[i]);
        s.set(0.3, 0.0);
        dt = s.dt();
        double E0 = s.E(), scale = lv.mass * lv.g * lv.L;  // m g L = 위치에너지 변화 폭
        double worst = 0;
        while (s.d->time < t_end) {
            mj_step(s.m, s.d);
            double dE = (s.E() - E0) / scale;
            worst = std::max(worst, std::fabs(dE));
            traces[i].push_back(dE);
        }
        char what[96];
        std::snprintf(what, sizeof(what), "max |E-E0| / mgL, %s", names[i]);
        out.push_back({i == 0 ? "Energy conservation" : "", what, 0.0, worst, worst, tols[i], "abs"});
        // 장기 표류: 처음 1 s 평균과 마지막 1 s 평균의 차이 (진동은 있어도 누적되면 안 됨)
        const std::vector<double>& tr = traces[i];
        size_t w = (size_t)(1.0 / dt);
        double a0 = 0, a1 = 0;
        for (size_t j = 0; j < w; ++j) { a0 += tr[j]; a1 += tr[tr.size() - 1 - j]; }
        double drift = std::fabs(a1 - a0) / w;
        std::snprintf(what, sizeof(what), "  secular drift over 10 s, %s", names[i]);
        out.push_back({"", what, 0.0, drift, drift, driftTols[i], "abs"});
    }
    if (csv) {
        std::ofstream f("lab_energy.csv");
        f << "t,dE_euler,dE_rk4\n";
        for (size_t j = 0; j < traces[0].size(); ++j)
            f << (j + 1) * dt << "," << traces[0][j] << "," << traces[1][j] << "\n";
    }
}

// ---------------------------------------------------------------------------
// 5. 일-에너지 정리: ΔE = W_motor − W_damping  (무작위 토크 + 감쇠)
// ---------------------------------------------------------------------------
inline void workEnergy(std::vector<Row>& out) {
    Level lv = baseLevel(4);
    lv.damping = 0.05;
    lv.authority = 1.5;
    Sim s(lv, mjINT_RK4);
    double tmax = s.m->actuator_ctrlrange[1];
    std::mt19937 rng(3);
    std::uniform_real_distribution<double> u(-1, 1);
    s.set(0.2, 0.0);
    double E0 = s.E(), Wm = 0, Wd = 0, worst = 0, maxW = 0;
    double tau = 0;
    for (int i = 0; i < 5000; ++i) {
        if (i % 100 == 0) tau = u(rng) * tmax;   // 0.2 s 마다 토크 바꿈
        s.d->ctrl[0] = tau;
        double w0 = s.om();
        mj_step(s.m, s.d);
        double w1 = s.om(), dt = s.dt();
        Wm += tau * 0.5 * (w0 + w1) * dt;                          // ∫ τ ω dt (사다리꼴)
        Wd += lv.damping * 0.5 * (w0 * w0 + w1 * w1) * dt;         // ∫ b ω² dt
        double res = (s.E() - E0) - (Wm - Wd);
        worst = std::max(worst, std::fabs(res));
        maxW = std::max({maxW, std::fabs(Wm), std::fabs(Wd)});
    }
    out.push_back({"Work-energy theorem", "max |dE - (Wmotor - Wdamp)| / max|W|",
                   0.0, worst / maxW, worst / maxW, 1e-4, "abs"});
}

// ---------------------------------------------------------------------------
// 6. 매달린 진자의 주기: 작은 진폭 2π/ω0 vs 타원적분 4K(sin(A/2))/ω0
// ---------------------------------------------------------------------------
// φ = θ − π 가 아래로 0 을 지나는 시각들로 주기 측정
inline double measurePeriod(Sim& s, double amp, int periods, std::ofstream* f = nullptr) {
    s.set(phys::kPi + amp, 0.0);
    std::vector<double> cross;
    double prevPhi = amp, prevT = 0;
    while ((int)cross.size() < periods + 1 && s.d->time < 200) {
        mj_step(s.m, s.d);
        double phi = s.th() - phys::kPi, t = s.d->time;
        if (f) *f << t << "," << phi << "\n";
        if (prevPhi > 0 && phi <= 0) cross.push_back(prevT + prevPhi / (prevPhi - phi) * (t - prevT));
        prevPhi = phi; prevT = t;
    }
    return (cross.back() - cross.front()) / periods;
}

inline void pendulum(std::vector<Row>& out, bool csv) {
    Level lv = baseLevel(4);
    Sim s(lv, mjINT_RK4);
    double w0 = s.lam();  // 뒤집으면 같은 λ 가 진동수
    bool first = true;
    for (double deg : {5.0, 30.0, 90.0, 150.0}) {
        double A = deg * phys::kPi / 180;
        std::ofstream f;
        if (csv && deg == 90.0) { f.open("lab_pendulum90.csv"); f << "t,phi\n"; }
        double T = measurePeriod(s, A, 5, f.is_open() ? &f : nullptr);
        double Tex = phys::pendulumPeriod(w0, A), T0 = phys::pendulumPeriodSmall(w0);
        char what[96];
        std::snprintf(what, sizeof(what), "period, amplitude %3.0f deg, elliptic K [s]", deg);
        out.push_back({first ? "Pendulum period (hanging)" : "", what, Tex, T, rel(T, Tex), 1e-4, "rel"});
        std::snprintf(what, sizeof(what), "  small-angle 2pi/w0 (approx)");
        out.push_back({"", what, T0, T, rel(T, T0), -1, "rel"});
        first = false;
    }
}

// ---------------------------------------------------------------------------
// 7. 감쇠 진동: 감쇠율 γ = b/2I, 감쇠 진동수 ωd = sqrt(ω0² − γ²)
// ---------------------------------------------------------------------------
inline void dampedOscillation(std::vector<Row>& out) {
    Level lv = baseLevel(4);
    Sim probe(lv);
    double w0 = probe.lam();
    lv.damping = 2.0 * probe.I * 0.08 * w0;   // γ = 0.08 ω0 (약한 감쇠)
    Sim s(lv, mjINT_RK4);
    double gamma = phys::dampingRate(s.I, lv.damping), wd = phys::dampedFreq(w0, gamma);
    s.set(phys::kPi + 0.03, 0.0);   // 작은 진폭 (선형 근사 성립)
    // 극대점(φ' 가 + → −)을 포물선 보간 없이 속도 부호 변화 시점의 φ 로 기록
    std::vector<double> tp, ap;
    double prevW = 0;
    while (tp.size() < 8) {
        mj_step(s.m, s.d);
        double w = s.om();
        if (prevW > 0 && w <= 0) {
            double frac = prevW / (prevW - w);
            tp.push_back(s.d->time - (1 - frac) * s.dt());
            ap.push_back(s.th() - phys::kPi);
        }
        prevW = w;
    }
    // ln(진폭) 의 최소제곱 기울기 = −γ, 극대 간격 = 2π/ωd
    double n = tp.size(), sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (size_t i = 0; i < tp.size(); ++i) {
        double y = std::log(ap[i]);
        sx += tp[i]; sy += y; sxx += tp[i] * tp[i]; sxy += tp[i] * y;
    }
    double slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
    double Td = (tp.back() - tp.front()) / (tp.size() - 1);
    out.push_back({"Damped oscillation", "decay rate gamma = b/2I [1/s]", gamma, -slope, rel(-slope, gamma), 1e-2, "rel"});
    out.push_back({"", "damped freq wd = sqrt(w0^2-gamma^2) [rad/s]", wd, 2 * phys::kPi / Td,
                   rel(2 * phys::kPi / Td, wd), 1e-3, "rel"});
}

// ---------------------------------------------------------------------------
// 8. 정적 토크 평형: 최대 토크로 버틸 수 있는 한계 각도 θmax = asin(2τmax/mgL)
//    정지 상태에서 시작해 최대 토크로 세우기를 시도, 이분법으로 한계 각도를 찾는다
// ---------------------------------------------------------------------------
inline void recoverLimit(std::vector<Row>& out) {
    bool first = true;
    for (int idx : {4, 8, 11}) {
        Level lv = baseLevel(idx);
        Sim s(lv);
        double tmax = s.m->actuator_ctrlrange[1];
        auto recovers = [&](double th0) {
            s.set(th0, 0.0);
            while (s.d->time < 10) {
                s.d->ctrl[0] = -tmax;   // 똑바로 세우는 방향 최대 토크
                mj_step(s.m, s.d);
                if (s.th() <= 0) return true;
                if (s.th() > kFailAngle) return false;
            }
            return false;
        };
        double lo = 0.01, hi = 1.3;
        for (int i = 0; i < 40; ++i) {
            double mid = 0.5 * (lo + hi);
            (recovers(mid) ? lo : hi) = mid;
        }
        double th = phys::recoverAngle(tmax, lv.mass, lv.g, lv.L) * 180 / phys::kPi;
        double sim = lo * 180 / phys::kPi;
        char what[96];
        std::snprintf(what, sizeof(what), "Lv%d max recoverable angle [deg]", idx + 1);
        out.push_back({first ? "Static torque balance" : "", what, th, sim, std::fabs(sim - th), 0.05, "deg"});
        first = false;
    }
}

// ---------------------------------------------------------------------------
// 9. 토크 = r × F, 각충격량 = 각운동량 변화  (막대 끝을 수평으로 한 번 친다)
// ---------------------------------------------------------------------------
inline void impulse(std::vector<Row>& out) {
    Level lv = baseLevel(4);
    Sim s(lv);
    s.set(0.0, 0.0);
    int body = mj_name2id(s.m, mjOBJ_BODY, "pole");
    const double F = 30.0;  // [N], 한 스텝 동안
    mjtNum force[3] = {F, 0, 0}, torque[3] = {0, 0, 0};
    mjtNum tip[3] = {s.d->xpos[3 * body], s.d->xpos[3 * body + 1], s.d->xpos[3 * body + 2] + lv.L};
    mju_zero(s.d->qfrc_applied, s.m->nv);
    mj_applyFT(s.m, s.d, force, torque, tip, body, s.d->qfrc_applied);
    double tau = s.d->qfrc_applied[0];
    mj_step(s.m, s.d);
    out.push_back({"Torque = r x F", "generalized torque from tip force [N m]", F * lv.L, tau,
                   rel(tau, F * lv.L), 1e-9, "rel"});
    double J = F * lv.L * s.dt();
    out.push_back({"Angular impulse dL = J", "omega jump J/I [rad/s]", phys::omegaJump(s.I, J), s.om(),
                   rel(s.om(), phys::omegaJump(s.I, J)), 1e-6, "rel"});
}

// ---------------------------------------------------------------------------
// 10. 선형화: MuJoCo 유한차분 전이 행렬 A 의 고유값 → 연속시간 극점 ±λ
// ---------------------------------------------------------------------------
inline void linearization(std::vector<Row>& out) {
    Level lv = baseLevel(4);
    Sim s(lv);   // mjd_transitionFD 는 RK4 를 지원하지 않음 → 기본 Euler
    s.set(0.0, 0.0);
    mjtNum A[4], B[2];
    mjd_transitionFD(s.m, s.d, 1e-6, 1, A, B, nullptr, nullptr);
    // 2x2 고유값: tr/2 ± sqrt(tr²/4 − det)
    double tr = A[0] + A[3], det = A[0] * A[3] - A[1] * A[2];
    double disc = std::sqrt(std::max(0.0, tr * tr / 4 - det));
    double eig = tr / 2 + disc;
    double lamSim = std::log(eig) / s.dt();
    out.push_back({"Linearization (FD Jacobian)", "unstable pole ln(eig)/dt = lambda [1/s]", s.lam(), lamSim,
                   rel(lamSim, s.lam()), 1e-4, "rel"});
    out.push_back({"", "input gain d(omega)/d(tau) = dt/I", s.dt() / s.I, B[1], rel(B[1], s.dt() / s.I), 1e-2, "rel"});
}

// ---------------------------------------------------------------------------
inline int run(bool csv) {
    std::vector<Row> rows;
    inertia(rows);
    newton(rows);
    freeFall(rows, csv);
    energyConservation(rows, csv);
    workEnergy(rows);
    pendulum(rows, csv);
    dampedOscillation(rows);
    recoverLimit(rows);
    impulse(rows);
    linearization(rows);

    int pass = 0, fail = 0;
    std::printf("\n%-32s %-48s %13s %13s %10s  %s\n", "Law", "Quantity", "Theory", "Simulation", "Error", "");
    std::printf("%s\n", std::string(128, '-').c_str());
    for (const Row& r : rows) {
        const char* mark = "  (ref)";
        if (r.tol >= 0) {
            bool ok = r.err <= r.tol;
            mark = ok ? "  PASS" : "  FAIL";
            (ok ? pass : fail)++;
        }
        char err[32];
        if (!std::strcmp(r.unit, "rel")) std::snprintf(err, sizeof(err), "%.2e", r.err);
        else if (!std::strcmp(r.unit, "deg")) std::snprintf(err, sizeof(err), "%.3f deg", r.err);
        else std::snprintf(err, sizeof(err), "%.2e", r.err);
        std::printf("%-32s %-48s %13.6g %13.6g %10s%s\n", r.law.c_str(), r.what.c_str(), r.theory, r.sim, err, mark);
    }
    std::printf("\n%d passed, %d failed   (ref = approximation shown for comparison, not judged)\n", pass, fail);
    if (csv) std::printf("CSV: lab_freefall.csv, lab_energy.csv, lab_pendulum90.csv\n");
    return fail ? 1 : 0;
}

}  // namespace lab
