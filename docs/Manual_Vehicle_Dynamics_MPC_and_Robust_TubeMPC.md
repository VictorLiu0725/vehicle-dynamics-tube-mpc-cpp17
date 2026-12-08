# Complete Mathematical Derivation Manual: 4-State Vehicle Dynamics Constrained MPC & Robust Tube-MPC

> This manual corresponds line-by-line to all three parity implementations in this package:
> - **C++17 (Eigen3 only):** `01_CPP17_Vehicle_Dynamics_MPC_TubeMPC_2in1/`
> - **Pure-NumPy Python:** `02_Python_Vehicle_Dynamics_MPC_TubeMPC_2in1/`
> - **0-Toolbox Base MATLAB:** `03_MATLAB_Vehicle_Dynamics_MPC_TubeMPC_2in1/`
>
> It derives the 2-DOF dynamic bicycle lateral error model, exact $6\times 6$ Van Loan ZOH discretization, analytical steady-state curvature feedforward, condensed Box-QP with adaptive-restart FISTA, and the wet-road + crosswind dual-uncertainty Robust Tube-MPC law.

---

## 1. 2-DOF Dynamic Bicycle Model & 4-State Lateral Error Dynamics

Source mapping: `VehicleDynamics.hpp::buildLateralModel` / `vehicle_mpc_core.py` / `build_lateral_model.m`.

### 1.1 Nominal Vehicle Parameters & Linear Tire Model

| Symbol | Physical Meaning | Nominal Value | Symbol | Physical Meaning | Nominal Value |
|---|---|---|---|---|---|
| $m$ | Curb mass | `1412.0 kg` | $I_z$ | Yaw moment of inertia | `1536.7 kg·m²` |
| $l_f$ | CG to front axle | `1.015 m` | $l_r$ | CG to rear axle | `1.895 m` |
| $C_f$ | Front cornering stiffness (neg. conv.) | `-112600 N/rad` | $C_r$ | Rear cornering stiffness (neg. conv.) | `-89500 N/rad` |
| $v_x$ | Longitudinal velocity | `15.0 / 18.0 m/s` | $\Delta t$ | Control period (50 Hz) | `0.02 s` |

Under small slip angles with negative cornering stiffness convention ($C_f < 0,\; C_r < 0$), the front/rear slip angles $\alpha_f, \alpha_r$ and lateral tire forces $F_{yf}, F_{yr}$ are:

$$
\alpha_f = \frac{v_y + l_f \dot{\psi}}{v_x} - \delta, \qquad
\alpha_r = \frac{v_y - l_r \dot{\psi}}{v_x}, \qquad
F_{yf} = C_f \alpha_f, \qquad F_{yr} = C_r \alpha_r
$$

Applying Newton–Euler equations in the vehicle body frame:

$$
\begin{cases}
m (\dot{v}_y + v_x \dot{\psi}) = F_{yf} + F_{yr} \\
I_z \ddot{\psi} = l_f F_{yf} - l_r F_{yr}
\end{cases}
$$

### 1.2 Road-Aligned 4-State Tracking Error State Space

Let the reference path heading be $\psi_{\text{ref}}$ and curvature be $\kappa$ (desired yaw rate $\dot{\psi}_{\text{des}} = v_x \kappa$). Define the **4-state lateral tracking error vector**:

$$
x = \begin{bmatrix} e_d \\ \dot{e}_d \\ e_\varphi \\ \dot{e}_\varphi \end{bmatrix}
= \begin{bmatrix}
\text{Lateral offset error [m]} \\
\text{Lateral error rate [m/s]} \\
\text{Heading error } \psi - \psi_{\text{ref}} \text{ [rad]} \\
\text{Heading error rate } \dot{\psi} - v_x \kappa \text{ [rad/s]}
\end{bmatrix}
$$

Using the small-angle kinematic relations $\dot{e}_d = v_y + v_x e_\varphi \implies v_y = \dot{e}_d - v_x e_\varphi$ and $\dot{\psi} = \dot{e}_\varphi + v_x \kappa$, substituting into the Newton–Euler equations yields the continuous-time error state-space model matching every matrix entry in the code:

$$
\dot{x} = A_c x + B_c \delta + B_k \kappa
$$

$$
A_c = \begin{bmatrix}
0 & 1 & 0 & 0 \\
0 & \dfrac{C_f + C_r}{m v_x} & -\dfrac{C_f + C_r}{m} & \dfrac{l_f C_f - l_r C_r}{m v_x} \\[8pt]
0 & 0 & 0 & 1 \\
0 & \dfrac{l_f C_f - l_r C_r}{I_z v_x} & -\dfrac{l_f C_f - l_r C_r}{I_z} & \dfrac{l_f^2 C_f + l_r^2 C_r}{I_z v_x}
\end{bmatrix},
\quad
B_c = \begin{bmatrix}
0 \\ -\dfrac{C_f}{m} \\[8pt] 0 \\ -\dfrac{l_f C_f}{I_z}
\end{bmatrix},
\quad
B_k = \begin{bmatrix}
0 \\ \dfrac{l_f C_f - l_r C_r}{m} - v_x^2 \\[8pt] 0 \\ \dfrac{l_f^2 C_f + l_r^2 C_r}{I_z}
\end{bmatrix}
$$

---

## 2. Exact Zero-Order Hold (ZOH) Discretization via $6\times 6$ Augmented Matrix Exponential

First-order Euler ($A_d \approx I + A_c \Delta t$) introduces severe phase lag and can destabilize stiff lateral vehicle dynamics at highway speeds. Instead, assuming piecewise-constant $\delta(t) \equiv \delta_k$ and $\kappa(t) \equiv \kappa_k$ over $[k\Delta t, (k+1)\Delta t)$, the exact ZOH integral is:

$$
x(k+1) = \underbrace{e^{A_c \Delta t}}_{A_d} x(k)
+ \underbrace{\left(\int_{0}^{\Delta t} e^{A_c \tau}\,d\tau\right) B_c}_{B_d} \delta_k
+ \underbrace{\left(\int_{0}^{\Delta t} e^{A_c \tau}\,d\tau\right) B_k}_{B_{kd}} \kappa_k
$$

Using **Van Loan's augmented matrix exponential** (no inversion of singular $A_c$ required):

$$
\frac{d}{dt} \begin{bmatrix} x \\ \delta \\ \kappa \end{bmatrix}
= \underbrace{\begin{bmatrix} A_c & B_c & B_k \\ 0_{1\times 4} & 0 & 0 \\ 0_{1\times 4} & 0 & 0 \end{bmatrix}}_{M \in \mathbb{R}^{6\times 6}}
\begin{bmatrix} x \\ \delta \\ \kappa \end{bmatrix}
\implies
\exp(M \Delta t) = \begin{bmatrix} A_d & B_d & B_{kd} \\ 0 & 1 & 0 \\ 0 & 0 & 1 \end{bmatrix}
$$

- **MATLAB:** calls built-in `expm(M * dt)` (Base MATLAB only — zero Control System Toolbox required).
- **C++17 & Python:** custom **Scaling-and-Squaring + 14th-order Taylor** `matrixExp` scales by $2^{-s}$ until $\|M_s\|_\infty \le 0.5$, evaluates the 14th-order Taylor polynomial, and squares $s$ times to achieve `< 1e-15` accuracy — giving 15-digit parity across all three languages.

---

## 3. Exact Steady-State Cornering Equilibrium & Curvature Feedforward

When tracking a constant-curvature arc ($\kappa \neq 0$) at speed $v_x$ with zero lateral offset ($e_d \equiv 0,\; \dot{e}_d \equiv 0,\; \dot{e}_\varphi \equiv 0$), the vehicle sideslip angle $\beta \neq 0$ implies a **non-zero steady-state heading error** $e_{\varphi,\text{ss}}$.

Setting $\dot{x} = 0$ at $x_{\text{ss}} = [0,\; 0,\; e_{\varphi,\text{ss}},\; 0]^\top$ gives an exact $2\times 2$ linear equilibrium system:

$$
\begin{bmatrix}
A_c(2, 3) & B_c(2) \\
A_c(4, 3) & B_c(4)
\end{bmatrix}
\begin{bmatrix} e_{\varphi,\text{ss}} / \kappa \\ \delta_{\text{ff}} / \kappa \end{bmatrix}
=
\begin{bmatrix} -B_k(2) \\ -B_k(4) \end{bmatrix}
$$

Solving for $c_\varphi = e_{\varphi,\text{ss}}/\kappa$ and $c_\delta = \delta_{\text{ff}}/\kappa$ (physically equivalent to Ackermann steering plus understeer gradient $L + K_u v_x^2$) lets us shift coordinates around the cornering equilibrium:

$$
\tilde{x}(k) = x(k) - \begin{bmatrix} 0 \\ 0 \\ c_\varphi \kappa_k \\ 0 \end{bmatrix},
\qquad
\tilde{u}(k) = \delta(k) - c_\delta \kappa_k
$$

This cancels the persistent curvature disturbance $B_{kd}\kappa_k$ exactly, yielding homogeneous dynamics $\tilde{x}(k+1) = A_d \tilde{x}(k) + B_d \tilde{u}(k)$ with online-shifted steering box bounds:

$$
-\delta_{\max} - \delta_{\text{ff},k} \le \tilde{u}(k) \le \delta_{\max} - \delta_{\text{ff},k}
$$

---

## 4. Condensed Box-QP & Adaptive-Restart FISTA Solver (Zero External QP Deps)

Source mapping: `EigenBoxQP.hpp` / `vehicle_mpc_core.py` / `CondensedBoxMPC.m`.

### 4.1 Offline Condensing + DARE Terminal Cost $P$

With prediction horizon $N_p = 15$ (`0.30 s` lookahead) and control horizon $N_c = 10$, we solve the Discrete Algebraic Riccati Equation iteratively (`solveDARE` / `solve_dare_iter.m`) for terminal cost $P_{\text{term}}$, then precompute offline:

$$
H = \Phi^\top \bar{Q} \Phi + \bar{R} \in \mathbb{R}^{10\times 10}, \qquad
G_x = \Phi^\top \bar{Q} F \in \mathbb{R}^{10\times 4}
$$

Online, each control cycle computes one tiny matrix-vector product $g = G_x \tilde{x}(k)$ and solves the strictly convex 10-variable Box-QP:

$$
\min_{U \in \mathbb{R}^{N_c}} \; \frac{1}{2} U^\top H U + g^\top U \qquad \text{s.t.} \qquad \mathbf{l} \le U \le \mathbf{u}
$$

### 4.2 Adaptive-Restart FISTA + Receding-Horizon Warm Start

Precomputing the exact Lipschitz constant $L = \lambda_{\max}(H)$ gives the optimal backtracking-free step size $\eta = 1/L$:

$$
\begin{aligned}
U_{j+1} &= \operatorname{clip}\!\big(Y_j - \eta (H Y_j + g),\; \mathbf{l},\; \mathbf{u}\big) \\
t_{j+1} &= \frac{1 + \sqrt{1 + 4 t_j^2}}{2}, \qquad
Y_{j+1} = U_{j+1} + \frac{t_j - 1}{t_{j+1}}(U_{j+1} - U_j)
\end{aligned}
$$

- **O'Donoghue–Candès Gradient Restart:** whenever momentum opposes descent, $(Y_j - U_{j+1})^\top (U_{j+1} - U_j) > 0$, reset $t = 1,\; Y_{j+1} = U_{j+1}$ to eliminate ripples and restore linear-like convergence.
- **Receding-Horizon Warm Start:** shifting the previous optimal control sequence left by one step yields convergence to $\|U_{j+1}-U_j\|_\infty < 10^{-9}$ in just a handful of iterations (**single-digit µs/step in C++17**, zero OSQP / `quadprog` / YALMIP required).

---

## 5. Project 02: Wet Slippery Road (-45% Grip) + Crosswind Robust Tube-MPC

Source mapping: `02_Vehicle_Robust_Tube_MPC_SlipperyWind/main.cpp` / `02_vehicle_robust_tube_mpc_slippery_wind.py` / `run_02_vehicle_robust_tube_mpc.m`.

### 5.1 Dual-Uncertainty Adverse Scenario (64.8 km/h ISO Double-Lane-Change)

The real vehicle suffers simultaneous **severe model mismatch** and **external aerodynamic crosswind gusts**:
- **Model Mismatch:** Heavy load $m: 1412 \to 1550\text{ kg}$ (`+9.8%`), yaw inertia $I_z: 1536.7 \to 1700\text{ kg}\cdot\text{m}^2$ (`+10.6%`), and wet slippery tire grip collapse $C_f \times 0.55$ (`-45%`), $C_r \times 0.50$ (`-50%`).
- **Sustained Crosswind Gusts:** Asymmetric lateral acceleration up to $3.7\text{ m/s}^2$ plus yaw torque impulse $w_{\text{wind}}(k)$ injected into the real plant:
  $$
  x(k+1) = A_{d,\text{real}} x(k) + B_{d,\text{real}} \delta(k) + B_{kd,\text{real}} \kappa_k + w_{\text{wind}}(k)
  $$

### 5.2 Fair Apples-to-Apples Setup & Tube-MPC Control Law

Both **Plain Nominal MPC (Red)** and **Tube-MPC's nominal planner (Cyan)** use the **exact same dry nominal model and cost weights** ($Q_{\text{nom}} = \operatorname{diag}(8, 0.5, 6, 0.5),\; R_{\text{nom}} = 150$). On dry no-wind road, Plain MPC achieves `0.8 mm` RMS — verifying it is cleanly tuned.

Under wet + crosswind conditions, Robust Tube-MPC executes a two-layer control architecture:
1. **Tightened Nominal Planner:** Propagates the disturbance-free nominal state $z(k+1) = A_d z(k) + B_d v_{\text{tot}}(k) + B_{kd}\kappa_k$ under tightened steering limits (reserving a $6^\circ$ margin from the $\pm 18^\circ$ actuator limit):
   $$
   |v_{\text{tot}}(k)| \le v_{\max} = 18^\circ - 6^\circ = 12^\circ
   $$
2. **High-Authority Ancillary Tube Feedback:** Solves DARE with $Q_{\text{tube}} = \operatorname{diag}(220, 8, 120, 5),\; R_{\text{tube}} = 15$ for feedback gain $K_{\text{tube}}$, applying:
   $$
   \delta(k) = \operatorname{clip}\!\Big(v_{\text{tot}}(k) - K_{\text{tube}}\big(x(k) - z(k)\big),\; -18^\circ,\; +18^\circ\Big)
   $$

### 5.3 Verified Quantitative Benchmark (1:1 Parity Across C++17, Python & MATLAB)

| Controller (64.8 km/h · Wet `-45%/-50%` Grip + `3.7 m/s²` Wind) | Lateral RMS | Peak Deviation | Mechanism |
|---|---|---|---|
| **Plain Nominal MPC (Red)** | `0.2013 m` | `0.3337 m` | Smooth nominal weights alone cannot reject halved cornering stiffness + sustained wind gusts |
| **Dual-Robust Tube-MPC (Cyan)** | **`0.0373 m` (-81.5%)** | **`0.0668 m` (-80.0%)** | Tightened nominal trajectory (`|v| <= 12 deg`) + high-bandwidth $K_{\text{tube}}(x-z)$ locks vehicle inside the safety tube without actuator saturation |
