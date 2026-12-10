# Real-Time Vehicle Dynamics Constrained MPC & Robust Tube-MPC (+ 12 C++17 Labs)

[![Full 14-in-1 Source on Gumroad](https://img.shields.io/badge/Gumroad-Full%2014--in--1%20Source%20%2439%20Launch-FF90E8?style=for-the-badge&logo=gumroad&logoColor=black)](https://gumroadalbert.gumroad.com/l/vehicle-tube-mpc-cpp17)
[![Free ROS 2 Debug Skill](https://img.shields.io/badge/Free%20%240%2B-ROS%202%20Autonomy%20Debug%20Skill-22C55E?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/autonomy-debug)

> **Showcase & Whitepaper Repository:** This public repository hosts the live demonstration media, wet-road crosswind head-to-head benchmarks, and both LaTeX theory manuals. Full **C++17 (Eigen3 only) + Pure-NumPy Python + 0-Toolbox Base MATLAB + 12 Progressive C++17 MPC Labs** source code is available on [Gumroad (Launch price: $39)](https://gumroadalbert.gumroad.com/l/vehicle-tube-mpc-cpp17).

![Vehicle Dynamics Robust Tube-MPC Showdown](docs/media/tube_mpc_demo.gif)

---

> 🇨🇳 **国内用户便捷获取（B站小店 · 微信/支付宝）**：欢迎前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。

## Head-to-Head Showdown: Plain Nominal MPC vs. Dual-Robust Tube-MPC

On dry asphalt, a plain nominal MPC tracks a 64.8 km/h ISO double-lane-change to **`0.8 mm` RMS**. Drop tire cornering stiffness by **-45% / -50%** (`m +9.8%`) and hit the vehicle with sustained **`3.7 m/s²` crosswind gusts**, and nominal MPC drifts to `0.3337 m` peak error.

Our **Zero-OSQP Pure Eigen3 Adaptive-Restart FISTA Box-QP** Dual-Robust Tube-MPC (`|v| <= 12°` tightened nominal + ancillary feedback `u = v - K_tube*(x - z)`) cuts lateral RMS error by **-81.5%** and peak deviation by **-80.0%** in **`2.17–2.78 µs/step`**!

| Benchmark Case | Controller | Steady / Lateral RMS | Peak Deviation `Max \|e_d\|` | C++17 Solve Time |
|---|---|---:|---:|---:|
| **Project 01 · DLC + S-Curve (`54 km/h`, `+1.20 m` init, `±20°` bound)** | Hard-Constrained MPC (DARE `P`) | **`1.28 mm`** | **`2.37 mm`** (`20.00°` sat) | **`~17.2 µs/step`** |
| **Project 02 · Dry Baseline (`64.8 km/h` ISO DLC)** | Plain Nominal MPC | `0.8 mm` (`0.0008 m`) | `1.9 mm` (`0.0019 m`) | — |
| **Project 02 · Wet `-45%` Grip + `3.7 m/s²` Crosswind** | Plain Nominal MPC | `0.2013 m` | `0.3337 m` | — |
| **Project 02 · Wet `-45%` Grip + `3.7 m/s²` Crosswind** | **Dual-Robust Tube-MPC** | **`0.0373 m` (-81.5%)** | **`0.0668 m` (-80.0%)** | **`2.17–2.78 µs/step`** |

### Benchmark Plots & Live Dark-HUD Captures (Flagship + 12 Progressive Labs)

![Vehicle Dynamics MPC & Tube-MPC Benchmark](docs/media/03_Benchmark_Overview_EN.png)

![Live Dark-HUD Showcase](docs/media/04_Live_Frames_Showcase_EN.png)

- **Theory Manual 1 (Vehicle Dynamics MPC & Tube-MPC):** [docs/Manual_Vehicle_Dynamics_MPC_and_Robust_TubeMPC.md](docs/Manual_Vehicle_Dynamics_MPC_and_Robust_TubeMPC.md)
- **Theory Manual 2 (12 Progressive MPC Labs):** [docs/Manual_12_Progressive_MPC_Labs.md](docs/Manual_12_Progressive_MPC_Labs.md)
- **Full 1080p MP4 Demo:** [docs/media/02_Demo_1080p_Vehicle_TubeMPC_EN.mp4](docs/media/02_Demo_1080p_Vehicle_TubeMPC_EN.mp4)

---

## Get the Complete 14-in-1 Source Bundle

👉 **[Download C++17 + Pure NumPy + 0-Toolbox MATLAB + 12 C++ Labs ZIP (Launch price: $39)](https://gumroadalbert.gumroad.com/l/vehicle-tube-mpc-cpp17)**

---

## Related Autonomous Driving & Robotics Tools

| Project | Highlights | Links |
|---|---|---|
| **PNC-Diag MCP (OSS + Pro)** | Offline ROS 2 `.mcap`/`.db3` root-cause diagnosis & CI KPI gates (`uvx pnc-diag-mcp`) | [GitHub OSS](https://github.com/VictorLiu0725/pnc-diag-mcp) · [Pro ($39)](https://gumroadalbert.gumroad.com/l/pnc-diag-pro) |
| **Autonomy Debug (Agent Skill)** | **FREE ($0+ PWYW)** — 73-file evidence-gated ROS 2 debugging workflow for AI coding agents | [Free Download ($0+)](https://gumroadalbert.gumroad.com/l/autonomy-debug) |
| **3D Spatiotemporal DP + AL-iLQR** | 5-State RK4 (`7.71e-10`), `<= 0.5 mm` stop-line accuracy (`-225x` vs CILQR), >200 Hz 3-Lang | [GitHub Showcase](https://github.com/VictorLiu0725/spatiotemporal-dp-al-ilqr-benchmark) · [Source ($39)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang) |
| **GameCILQR C++17 (6 Scenes)** | Continuous game-theoretic planner, `0.074–0.101 ms/step`, 60/60 Monte-Carlo 0 collisions | [GitHub Showcase](https://github.com/VictorLiu0725/gamecilqr-autonomous-driving) · [Source ($39)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17) |
| **AL-SQP NMPC (Drone + Vehicle)** | Zero-solver C++17 + Pure NumPy + 0-Toolbox MATLAB (`0.22–1.00 ms/step`) | [GitHub Showcase](https://github.com/VictorLiu0725/nmpc-al-sqp-quadrotor-vehicle) · [Source ($39)](https://gumroadalbert.gumroad.com/l/nmpc-al-sqp-3lang) |
| **ROS-Free EUDM Behavioral Planner** | EPSILON-style 5-Layer DCP-Tree, `0.47–1.08 ms/step` C++17 + Python + MATLAB, 6 scenes | [GitHub Showcase](https://github.com/VictorLiu0725/eudm-ros-free-behavior-planner) · [Source ($39)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang) |
| **Vehicle Dynamics MPC & Tube-MPC** | Zero-OSQP `2.2 us/step` C++17, `-81.5%` wet+crosswind RMS + 12 Progressive MPC Labs | [GitHub Showcase](https://github.com/VictorLiu0725/vehicle-dynamics-tube-mpc-cpp17) · [Source ($39)](https://gumroadalbert.gumroad.com/l/vehicle-tube-mpc-cpp17) |
| **Anti-Carsickness Lattice Pro** | 3-tier 0-toolbox MATLAB multi-lane Lattice, `-61.6%` mean motion sickness at 70 km/h | [GitHub Showcase](https://github.com/VictorLiu0725/anti-carsickness-lattice-planner) · [Source ($34)](https://gumroadalbert.gumroad.com/l/anti-carsickness-lattice) |
| **Apollo EM Planner + Eigen3 FEM** | Standalone SL+ST closed-loop + `0.29 ms` Zero-OSQP Eigen3 FEM smoother (`-89.8%` peak `\|kappa\|`) | [GitHub Showcase](https://github.com/VictorLiu0725/apollo-em-planner-eigen-fem) · [Source ($34)](https://gumroadalbert.gumroad.com/l/apollo-em-planner-fem) |

> 🇨🇳 **国内用户便捷获取（B站小店 · 微信/支付宝）**：欢迎前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。
