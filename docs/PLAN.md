# Project plan: Balance Lab — "the game is the physics experiment"

## Concept in one line
While playing a pole-balancing game, **the player becomes the test subject**.
The game record is used to work back to *my reaction time*, and simulation results are **compared with closed-form solutions**.

## How it differs from the reference (MuJoCo): new ideas
| MuJoCo example | This project |
|---|---|
| A controller balances the pole | **A human** balances it; controllers (PD / LQR) are the comparison |
| Only shows the simulation | **Quantitative comparison** with the closed-form solution (linearized equation of motion) |
| Fixed physical constants | Varies gravity, length and mass to measure **"the limit of what a human can balance"** |

## Core physics
Equation of motion of the pole (length L, mass m, rotating about its end):

    I θ'' = m g (L/2) sin θ + τ,   I = m L² / 3

With the small-angle approximation (sin θ ≈ θ) and τ = 0:

    θ(t) = θ₀ cosh(λt),   λ = sqrt(3g / 2L)

- **1/λ = time constant of the fall.** For L = 0.5 m and g = 9.81, 1/λ ≈ 0.18 s, close to human reaction time (about 0.2 s).
  → **Predict with the formula, then confirm in the game,** that shorter poles and stronger gravity are harder to balance.
- **Torque limit and recoverable angle:** if |τ| ≤ τmax, then θ_max = asin(2 τmax / (m g L)).
  Past this angle the pole falls whatever you do → shown in the HUD as the "unrecoverable zone".
- **Energy:** E = ½ I ω² + m g (L/2) cos θ, work done by the player's torque W = ∫ τ ω dt → check energy conservation.

## Modes
1. **Free Fall experiment** — let the pole fall without control, record θ(t) and overlay it on cosh(λt) (validates the simulator).
2. **Play** — torque with ←/→. Survival time = score.
3. **Limit Test (key idea)** — each time you hold on, the pole gets shorter or gravity gets stronger.
   Estimate *my effective reaction time* ≈ 1/λ_c from λ_c at the point of failure.
4. **Human vs Machine** — compare human / PD / LQR performance under the same disturbance
   (LQR is obtained by linearizing with MuJoCo's `mjd_transitionFD`).

## HUD / visualization
- Phase-space plot (θ, ω) + unrecoverable boundary (`mjr_figure`)
- Energy graph, current g · L · λ values
- Save experiment results as CSV → graphs for the report

## 3-week schedule (1 person)
| Week | Goal | Done when |
|---|---|---|
| 1 | Keyboard torque input, fall detection, score, structure for changing parameters (g, L, m), CSV logging | Play mode works |
| 2 | Free Fall experiment + closed-form comparison, phase-space / energy HUD, Limit Test mode | Simulation vs closed-form error graph |
| 3 | PD / LQR comparison mode, disturbances, cleanup, report, demo video | Ready to present |

If time remains: double pendulum (chaos, sensitivity to initial conditions), control with a moving base (cart-pole).
