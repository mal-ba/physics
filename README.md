https://mal-ba.github.io/physics


# Balance Game (MuJoCo + C++)

A 3D balancing game where you keep a pole upright, with a browser version and a physics lab.

## Folder structure
```
BalanceGame/
├─ CMakeLists.txt
├─ README.md
├─ index.html       (redirects to web/ for GitHub Pages)
├─ assets/
│  └─ balance.xml   (model template: level values are filled in at run time)
├─ docs/
│  └─ PLAN.md       (project plan)
├─ src/
│  ├─ levels.h      (difficulty table)
│  ├─ physics.h     (closed-form physics laws, independent of MuJoCo)
│  ├─ lab.h         (closed-form vs simulation experiments, --lab)
│  └─ main.cpp
└─ web/             (browser version)
   ├─ index.html
   ├─ physics.js    (equation of motion, game rules)
   ├─ lab.js        (closed-form solutions, experiments, limit test)
   └─ test.js
```

## Web version
Play it at https://mal-ba.github.io/physics/, or open `web/index.html` in a browser. No install or build is needed, and both keyboard and touch work. It is all static files, so the `web` folder can be hosted as is.

- **Limit test (한계 측정)**: each time you hold the pole for 5 seconds it gets shorter, which raises only λ. Your reaction time is estimated from λc, the λ of the stage you fail three times.
  The torque ratio, starting angle and push (ω/λ) are held constant in dimensionless form, so the only thing that differs between stages is `λ × reaction time`.
  Tests with virtual players of known reaction time show that `1/λc` is proportional to reaction time but 1.3–1.9 times too large (usually about 1.5), so the reaction time shown on screen is `1/(1.5 λc)`.
- **Physics lab (실험실)**: plots free fall, pendulum period, energy conservation, work-energy, damped oscillation and the recoverable angle against their closed-form solutions, and copies the data as CSV.
  The moment of inertia, equation of motion, angular impulse and linearization checks from `--lab` are left out. The web version computes directly from those formulas, so it would only be comparing them with themselves.
- Physics is computed by `web/physics.js`, a JS port of the same equation of motion and RK4 integration, instead of MuJoCo.
- When you change level values, edit both `src/levels.h` and `web/physics.js`, then check with `node web/test.js`.
- Differences from the C++ version: the game does not start until your first input, and autopilot runs do not count towards the best time.

## Prerequisites (Windows)
- Visual Studio 2022 with the "Desktop development with C++" workload
- CMake (the version bundled with VS works)
- Optional: "C++ Clang tools" (according to the MuJoCo docs, Clang gave better performance on Windows)

## Build
MuJoCo is pinned to the `3.9.0` tag in `CMakeLists.txt` and is downloaded automatically on the first configure.

```
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

To use Clang, configure like this:
```
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -T ClangCL
```

## Run
```
build\Release\balance_game.exe
```
The build copies the `assets` folder next to the executable.

Pass a number to start from that level, for example `build\Release\balance_game.exe 8`.

## Difficulty (12 levels)
| Lv | Name | L [m] | g [m/s²] | 1/λ [s] | Recoverable angle | Input delay | Push | Notes |
|---|---|---|---|---|---|---|---|---|
| 1 | Basic (기초) | 1.20 | 5.00 | 0.400 | any angle | 0 ms | none | 60 % assist |
| 2 | Beginner (초급) | 1.00 | 9.81 | 0.261 | any angle | 0 ms | none | 30 % assist |
| 3 | Intermediate (중급) | 0.80 | 9.81 | 0.233 | any angle | 0 ms | 0.3 rad/s | |
| 4 | Upper (상급) | 0.65 | 9.81 | 0.210 | any angle | 20 ms | 0.5 rad/s | |
| 5 | Advanced (고급) | 0.50 | 9.81 | 0.184 | 58° | 30 ms | 0.7 rad/s | unrecoverable zone appears |
| 6 | Deep (심화) | 0.45 | 11.0 | 0.165 | 49° | 40 ms | 0.9 rad/s | |
| 7 | Elite (최상위) | 0.40 | 13.0 | 0.143 | 41° | 50 ms | 1.0 rad/s | |
| 8 | Expert (전문가) | 0.35 | 15.0 | 0.125 | 33° | 45 ms | 1.2 rad/s | |
| 9 | Master (마스터) | 0.30 | 18.0 | 0.105 | 30° | 40 ms | 1.3 rad/s | |
| 10 | Grandmaster (그랜드마스터) | 0.25 | 24.79 | 0.082 | 27° | 35 ms | 1.4 rad/s | Jupiter gravity |
| 11 | Legend (전설) | 0.20 | 30.0 | 0.067 | 24° | 30 ms | 1.5 rad/s | |
| 12 | God (신) | 0.15 | 40.0 | 0.050 | 21° | 22 ms | 1.5 rad/s | 1/4 of human reaction time (~0.2 s) |

- **λ = sqrt(3g / 2L)**: the shorter the pole and the stronger the gravity, the faster it falls (1/λ = time constant of the fall).
- **Recoverable angle θmax = asin(2τmax / mgL)**: past this angle (the red line on screen) the pole falls whatever you do.
- **λ · delay**: grows with level. At the God level (≈0.44) it is close to the limit of what the built-in PD autopilot can hold.
- Hold for 20 seconds to **clear** a level. Best times per level are saved in `progress.txt`.
- Tune values in `src/levels.h` (and in `web/physics.js` for the web version).

## Controls
| Key | Action |
|---|---|
| ← / → (A / D) | Torque |
| Shift | Fine control (30 % torque) |
| ↑ / ↓, 1–9, 0, -, = | Change level (0 = Lv10, - = Lv11, = = Lv12) |
| R | Restart |
| P | PD autopilot on/off (human vs machine) |
| F | Phase plot on/off |
| Space | Pause |
| Esc | Quit |

### Physics on the game screen
- **Top right: work-energy ledger.** `E = ½Iω² + mg(L/2)cosθ`, `ΔE = W_motor + W_damping + W_push`.
  The law holds when the last line, `dE - sum W`, is close to 0 (what remains is trapezoidal error in the work integral, ~0.1 % of ΔE).
- **Bottom right: phase space (θ, ω).** Shows the trajectory with the linearized manifolds `ω = ∓λθ` and the recovery limits `±θmax`.
  On the green line (`ω = −λθ`, the stable manifold) the pole glides to upright even if you let go.
  Along the purple line (`ω = +λθ`) it falls exponentially.
- `1/lambda` in the HUD uses the actual capsule moment of inertia (the table above uses the thin-rod approximation `sqrt(3g/2L)`).

The HUD is in English because MuJoCo fonts only support ASCII. The Korean level name appears in the window title.

## Self-test
```
build\Release\balance_game.exe --selftest
```
Runs every level without a window under the PD autopilot to check that it can be cleared, then runs all the physics experiments below.

## Physics law lab (`--lab`)
```
build\Release\balance_game.exe --lab
build\Release\balance_game.exe --lab --csv
```
Compares MuJoCo simulation results with the closed-form solutions in `src/physics.h` and prints a PASS/FAIL table (exit code 1 on any failure).
With `--csv` it also saves time series for reports: `lab_freefall.csv`, `lab_energy.csv` and `lab_pendulum90.csv`.
Lines marked `(ref)` show how far off an approximation is. They are for reference and are not judged.

| # | Law | Closed form | Measured in simulation | Measured error |
|---|---|---|---|---|
| 1 | Moment of inertia + parallel axis theorem | capsule = cylinder + 2 hemispheres, `I = I_cm + md²` | MuJoCo mass matrix `qM` | ~1e-16 |
| 2 | Rotational equation of motion | `Iθ'' = mg(L/2)sinθ + τ − bω` | `qacc` at 200 random states | ~1e-16 |
| 3 | Inverted pendulum fall (exact nonlinear solution) | `t = ∫dθ/ω(θ)`, `ω² = 2λ²(cosθ0 − cosθ)` | time from 0.01 rad to 0.1/0.3/0.8/1.4 rad | ~1e-6 |
| 4 | Conservation of mechanical energy | `E = ½Iω² + mg(L/2)cosθ` constant | maximum error over 10 s + long-term drift (Euler vs RK4) | Euler 4e-3 (no accumulation), RK4 1e-10 |
| 5 | Work-energy theorem | `ΔE = ∫τω dt − ∫bω² dt` | random torque + damping | ~5e-6 |
| 6 | Pendulum period (hanging) | `T = 4K(sin(A/2))/ω0`, `ω0 = λ` | period at amplitudes 5°/30°/90°/150° | ~1e-9 |
| 7 | Damped oscillation | `γ = b/2I`, `ωd = sqrt(ω0² − γ²)` | log slope and spacing of the peaks | ~5e-6 |
| 8 | Static torque balance | `θmax = asin(2τmax/mgL)` | limit angle by bisection, raising the pole at maximum torque | < 0.001° |
| 9 | Torque = r × F, angular impulse | `τ = F·L`, `Δω = J/I` | horizontal hit on the pole tip for one step | ~1e-16 |
| 10 | Linearization | poles `±λ` | eigenvalues of the `mjd_transitionFD` transition matrix | ~5e-6 |

What the experiments confirmed:
- **The thin-rod approximation `I = mL²/3` is off by 1.7–6 %** (because of the hemispheres at the capsule ends; worse for shorter poles).
  Most of the "about 1 % error" in fall time reported by the earlier `--selftest` came from this approximation. With the capsule inertia it drops to 1e-6.
- The linear solution `θ0 cosh(λt)` is off by 0.007 % up to 0.1 rad and 0.75 % up to 1.4 rad, which shows numerically where the small-angle approximation breaks down.
- The small-amplitude period `2π/ω0` is off by 1.7 % at 30°, 18 % at 90° and 76 % at 150°.
- The exponent `λ` at which the upright pole falls becomes the oscillation frequency `ω0` when the pole hangs (the same `sqrt(mg(L/2)/I)`).
- With MuJoCo's default (semi-implicit) Euler, energy oscillates by O(dt) but does not accumulate (symplectic). The game uses RK4.

## Linux build notes
Linking can fail with GCC and MuJoCo's default LTO. Configuring with Clang fixes it.
```
sudo apt install libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev libgl-dev
CC=clang CXX=clang++ cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DGLFW_BUILD_WAYLAND=OFF
cmake --build build
```

## Plan
See [docs/PLAN.md](docs/PLAN.md) for the full concept, physics model and 3-week schedule.
