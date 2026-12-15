#pragma once
// 해석해 모음: 끝점이 고정된 막대(길이 L, 질량 m, 반지름 r)의 물리 법칙.
// 각도 θ 는 위쪽 수직에서 잰 값 (θ = 0: 똑바로 섬, θ = π: 매달림).
// MuJoCo 에 의존하지 않는 순수 수식만 둔다 → lab.h 에서 시뮬레이션과 비교.

#include <cmath>

namespace phys {

constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// 1. 관성 모멘트
// ---------------------------------------------------------------------------

// 가는 막대, 끝점 회전축: I = m L² / 3
inline double inertiaThinRod(double m, double L) { return m * L * L / 3.0; }

// 캡슐(원기둥 + 반구 두 개), 아래쪽 반구의 중심(= 원기둥 아래 면 중심)이 회전축.
// 질량은 부피 비율로 나누고, 각 부분은 평행축 정리 I = I_cm + m d² 로 옮긴다.
inline double inertiaCapsule(double m, double L, double r) {
    const double Vc = kPi * r * r * L;            // 원기둥
    const double Vh = 2.0 / 3.0 * kPi * r * r * r;  // 반구 하나
    const double V = Vc + 2.0 * Vh;
    const double mc = m * Vc / V, mh = m * Vh / V;
    // 원기둥: 중심축에 수직인 축 기준 mc (r²/4 + L²/12), 중심까지 거리 L/2
    const double Ic = mc * (r * r / 4.0 + L * L / 12.0) + mc * (L / 2.0) * (L / 2.0);
    // 반구: 평평한 면 중심 기준 (2/5) mh r², 질량중심은 면에서 3r/8
    const double a = 3.0 * r / 8.0;
    const double IhCm = 0.4 * mh * r * r - mh * a * a;
    const double IhBottom = IhCm + mh * a * a;                // 질량중심이 축에서 3r/8
    const double IhTop = IhCm + mh * (L + a) * (L + a);       // 질량중심이 축에서 L + 3r/8
    return Ic + IhBottom + IhTop;
}

// ---------------------------------------------------------------------------
// 2. 회전 운동 방정식 (뉴턴 제2법칙의 회전판)
//    I θ'' = m g (L/2) sin θ + τ − b θ'
// ---------------------------------------------------------------------------
inline double angularAccel(double I, double m, double g, double L, double b,
                           double theta, double omega, double tau) {
    return (m * g * 0.5 * L * std::sin(theta) + tau - b * omega) / I;
}

// 선형화 특성값 λ = sqrt(m g (L/2) / I)  (가는 막대면 sqrt(3g / 2L))
inline double lambda(double I, double m, double g, double L) {
    return std::sqrt(m * g * 0.5 * L / I);
}

// ---------------------------------------------------------------------------
// 3. 역진자: 선형 해 θ(t) = θ0 cosh(λt), 및 비선형 정확 해(에너지 적분)
// ---------------------------------------------------------------------------
inline double fallTimeLinear(double lam, double theta0, double thetaF) {
    return std::acosh(thetaF / theta0) / lam;
}

// 정지 상태 θ0 에서 θF 까지의 정확한 시간 (제어/감쇠 없음):
//   ω(θ)² = 2 λ² (cos θ0 − cos θ),   t = ∫ dθ / ω(θ)
// θ0 근처의 1/sqrt 특이점은 θ = θ0 + u² 치환으로 제거한 뒤 심프슨 적분.
inline double fallTimeExact(double lam, double theta0, double thetaF, int n = 20000) {
    const double U = std::sqrt(thetaF - theta0);
    auto f = [&](double u) {
        if (u == 0.0) return 2.0 / std::sqrt(2.0 * lam * lam * std::sin(theta0));
        const double th = theta0 + u * u;
        return 2.0 * u / std::sqrt(2.0 * lam * lam * (std::cos(theta0) - std::cos(th)));
    };
    if (n % 2) ++n;
    const double h = U / n;
    double s = f(0.0) + f(U);
    for (int i = 1; i < n; ++i) s += (i % 2 ? 4.0 : 2.0) * f(i * h);
    return s * h / 3.0;
}

// ---------------------------------------------------------------------------
// 4. 역학적 에너지 (기준: 피벗 높이)
//    E = ½ I ω² + m g (L/2) cos θ
// ---------------------------------------------------------------------------
inline double energy(double I, double m, double g, double L, double theta, double omega) {
    return 0.5 * I * omega * omega + m * g * 0.5 * L * std::cos(theta);
}

// ---------------------------------------------------------------------------
// 5. 매달린 진자 (θ = π 근처): 같은 λ 가 이번에는 진동수 ω0 = λ 가 된다.
//    작은 진폭 T0 = 2π / ω0,  큰 진폭 T = 4 K(k) / ω0,  k = sin(A/2)
//    K 는 산술-기하 평균(AGM)으로 계산: K(k) = π / (2 AGM(1, sqrt(1 − k²)))
// ---------------------------------------------------------------------------
inline double ellipticK(double k) {
    double a = 1.0, b = std::sqrt(1.0 - k * k);
    for (int i = 0; i < 40 && std::fabs(a - b) > 1e-15 * a; ++i) {
        const double an = 0.5 * (a + b);
        b = std::sqrt(a * b);
        a = an;
    }
    return kPi / (2.0 * a);
}

inline double pendulumPeriodSmall(double omega0) { return 2.0 * kPi / omega0; }

inline double pendulumPeriod(double omega0, double amplitude) {
    return 4.0 * ellipticK(std::sin(0.5 * amplitude)) / omega0;
}

// ---------------------------------------------------------------------------
// 6. 감쇠 진동 (작은 진폭):  φ'' + 2γ φ' + ω0² φ = 0,  γ = b / (2I)
//    감쇠 진동수 ωd = sqrt(ω0² − γ²), 진폭은 e^{−γt} 로 줄어든다.
// ---------------------------------------------------------------------------
inline double dampingRate(double I, double b) { return b / (2.0 * I); }
inline double dampedFreq(double omega0, double gamma) {
    return std::sqrt(omega0 * omega0 - gamma * gamma);
}

// ---------------------------------------------------------------------------
// 7. 정적 토크 평형: |τ| ≤ τmax 일 때 회복 가능한 최대 각도
//    m g (L/2) sin θmax = τmax  →  θmax = asin(2 τmax / (m g L))
// ---------------------------------------------------------------------------
inline double recoverAngle(double tmax, double m, double g, double L) {
    const double k = 2.0 * tmax / (m * g * L);
    return k >= 1.0 ? kPi / 2.0 : std::asin(k);
}

// ---------------------------------------------------------------------------
// 8. 각충격량-각운동량 정리: Δω = J / I
// ---------------------------------------------------------------------------
inline double omegaJump(double I, double J) { return J / I; }

}  // namespace phys
