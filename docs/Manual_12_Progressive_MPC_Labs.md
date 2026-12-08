# Advanced Model Predictive Control (MPC) Theory & 12 Progressive C++17 Labs Manual

> This manual corresponds lab-by-lab to `04_CPP17_Advanced_MPC_12_Progressive_Labs/`, covering the complete progression from **Constrained QP Formulation → Terminal Equality/Inequality Lyapunov Stability → Luenberger & Dual Optimal Observers → Separation Principle → Minimal Robust Positively Invariant (mRPI) Sets, Pontryagin Constraint Tightening, and Dual-Uncertainty Robust Tube-MPC**.
> (For the 4-state vehicle dynamics flagship, see `../01_CPP17_Vehicle_Dynamics_MPC_TubeMPC_2in1/Manual_Vehicle_Dynamics_MPC_and_Robust_TubeMPC.md`.)

---

## 0. Benchmark Plant & Structural Properties

All 12 labs share a unified 2D open-loop unstable discrete-time linear benchmark (with model mismatch and nonlinear disturbances injected in Labs 10–12):

$$
x(k+1) = A x(k) + B u(k), \qquad
A = \begin{bmatrix} 1.1 & 2.0 \\ 0 & 0.95 \end{bmatrix}, \quad
B = \begin{bmatrix} 0 \\ 0.079 \end{bmatrix}
$$

- **Open-loop eigenvalues:** $\lambda_1 = 1.1 > 1,\; \lambda_2 = 0.95 < 1$ (open-loop unstable).
- **Controllability:** $\operatorname{rank}[B,\; AB] = 2$ (fully controllable).
- **Observability** (for $C = [1,\; 0]$): $\operatorname{rank}\begin{bmatrix} C \\ CA \end{bmatrix} = 2$ (fully observable).

---

## Stage 1: Basic Constrained MPC & Standard QP Condensing (Lab 01)

### 1.1 Multi-Step Prediction Equations (`mpc::mpcgain`)

Over prediction horizon $N_p$ and control horizon $N_c$, stack future outputs $Y_k \in \mathbb{R}^{N_p n_y}$ and future controls $U_k = [u(k|k)^\top, \dots, u(k+N_c-1|k)^\top]^\top \in \mathbb{R}^{N_c n_u}$:

$$
Y_k = F x(k) + \Phi U_k
$$

$$
F = \begin{bmatrix} CA \\ CA^2 \\ \vdots \\ CA^{N_p} \end{bmatrix}, \qquad
\Phi = \begin{bmatrix}
CB & 0 & \cdots & 0 \\
CAB & CB & \cdots & 0 \\
\vdots & \vdots & \ddots & \vdots \\
CA^{N_p-1}B & CA^{N_p-2}B & \cdots & CA^{N_p-N_c}B
\end{bmatrix}
$$

### 1.2 Reduction to Strictly Convex Quadratic Program (QP)

With block-diagonal weights $\bar{Q} = \operatorname{diag}(Q, \dots, Q)$ and $\bar{R} = \operatorname{diag}(R, \dots, R)$:

$$
J(x(k), U_k) = Y_k^\top \bar{Q} Y_k + U_k^\top \bar{R} U_k
= \frac{1}{2} U_k^\top \underbrace{2(\Phi^\top \bar{Q} \Phi + \bar{R})}_{H \succ 0} U_k
+ \underbrace{\big(2 \Phi^\top \bar{Q} F x(k)\big)^\top}_{g(x(k))^\top} U_k + \text{const}
$$

Each step solves:

$$
\min_{U_k} \ \frac{1}{2} U_k^\top H U_k + g(x(k))^\top U_k \quad \text{s.t.} \quad U_{\min} \le U_k \le U_{\max}
$$

Only the first control $u(k) = U_k^*(0)$ is applied, repeating every step in receding-horizon fashion.

---

## Stage 2: Closed-Loop Stability — Terminal Constraints & DARE Terminal Cost (Labs 02–04)

Short-horizon MPC on an unstable plant ($\lambda_1 = 1.1$) does not automatically guarantee closed-loop stability.

### 2.1 Terminal Equality Constraint & Lyapunov Proof (Lab 02)

Enforcing $x(k+N_p|k) = A^{N_p} x(k) + \Phi_{\text{last}} U_k = 0 \iff \Phi_{\text{last}} U_k = -A^{N_p} x(k)$ allows constructing a feasible shifted candidate $\tilde{U}_{k+1} = [u_1^*, \dots, u_{N_p-1}^*, 0]^\top$ at step $k+1$ satisfying:

$$
V^*(x(k+1)) \le J(x(k+1), \tilde{U}_{k+1}) = V^*(x(k)) - x(k)^\top Q x(k) - u_0^{*\top} R u_0^*
$$

Thus $V^*(x)$ is a strictly decreasing Lyapunov function guaranteeing $x(k) \to 0$, though the exact equality narrows the feasible region.

### 2.2 Terminal Inequality Set + Discrete Riccati Terminal Cost $P$ (Labs 03–04)

Solving the Discrete Algebraic Riccati Equation (`RiccatiSolver.h::solveRiccatiIterationD`):

$$
P = A^\top P A - A^\top P B (R + B^\top P B)^{-1} B^\top P A + Q,
\qquad
K = (R + B^\top P B)^{-1} B^\top P A
$$

1. **Infinite-tail absorption:** Replacing the terminal block of $\bar{Q}$ with $P$ gives $V_f((A-BK)x) - V_f(x) = -(x^\top Q x + (Kx)^\top R (Kx))$.
2. **Terminal invariant polytope $\mathcal{X}_f$:** Requiring $x(k+N_p|k) \in \mathcal{X}_f = \{x \mid M_f x \le b_f\}$ expands into the linear QP inequality $(M_f \Phi_{\text{last}}) U_k \le b_f - M_f A^{N_p} x(k)$.
3. **Expanded feasibility with Lyapunov stability:** The shifted candidate $\tilde{U}_{k+1} = [u_1^*, \dots, u_{N_p-1}^*, -K x(k+N_p|k)]^\top$ remains feasible and strictly decreases $V^*(x)$, while greatly enlarging the domain of attraction compared to Lab 02.

---

## Stage 3: Output-Feedback Observers, Separation Principle & Prediction-Error Feedback (Labs 05–08)

When only $y(k) = C x(k) = x_1(k)$ is measured, a discrete Luenberger observer reconstructs the full state:

$$
\hat{x}(k+1) = A \hat{x}(k) + B u(k) + L \big(y(k) - C \hat{x}(k)\big)
$$

The estimation error $e_o(k) = x(k) - \hat{x}(k)$ evolves autonomously as $e_o(k+1) = (A - LC)e_o(k)$.

### 3.1 Pole-Placement vs. Dual Optimal Observer (Labs 05–06, Eigen3 Only)

- **Lab 05 (Pole Placement):** Places eigenvalues of $A - LC$ at $0.5 \pm 0.5j$, giving $L = [1.050,\; 0.226]^\top$ paired with analytical unconstrained MPC $u(k) = -k_{\text{mpc}}\hat{x}(k)$.
- **Lab 06 (Duality Principle):** Exploits $\operatorname{eig}(A - LC) = \operatorname{eig}(A^\top - C^\top L^\top)$ by feeding $(A^\top, C^\top)$ into DARE + `mpcgain`, yielding optimal dual gain $L = H_{\text{mpc}}[0, :]^\top$ that drops the step-5 estimation error norm from `0.407` down to `0.0003`.

### 3.2 Constrained Output Feedback & Separation Principle (Lab 07)

Feeds $\hat{x}(k)$ directly into the constrained terminal-inequality QP (`|u| <= 4.0`). While unsaturated, closed-loop poles equal the exact union of controller and observer poles; under constraints, rapid dual-observer convergence preserves recursive feasibility.

### 3.3 Nominal Prediction-Error Feedback Bridge (Lab 08)

Introduces a deterministic nominal state $z(k+1) = A z(k) + B v(k)$ planned by the online QP, plus ancillary feedback on the discrepancy:

$$
u(k) = v(k) - K \big(\hat{x}(k) - z(k)\big)
$$

This nominal-plus-ancillary decomposition forms the exact backbone of Robust Tube-MPC.

---

## Stage 4: Robust Tube-MPC — mRPI Tubes & Constraint Tightening (Labs 09–12)

Under simultaneous bounded disturbance $w(k) \in \mathcal{W}$ and model mismatch $(\Delta A, \Delta B)$:

$$
x(k+1) = (A + \Delta A)x(k) + (B + \Delta B)u(k) + w(k) = A x(k) + B u(k) + \delta(k), \qquad \delta(k) \in \mathcal{D}
$$

### 4.1 Nominal System, Error Dynamics & Minimal RPI (mRPI) Tube

1. **Deterministic Nominal System:** $z(k+1) = A z(k) + B v(k)$.
2. **Tube Control Law:** $u(k) = v(k) - K e(k)$, where $e(k) \triangleq x(k) - z(k)$ and $A_K \triangleq A - BK$ is Schur stable.
3. **Error Dynamics:** Subtracting nominal from real dynamics gives $e(k+1) = A_K e(k) + \delta(k)$.
4. **Robust Positively Invariant (RPI) Tube:** Any set $\mathcal{Z}$ satisfying $A_K \mathcal{Z} \oplus \mathcal{D} \subseteq \mathcal{Z}$ (with minimal set $\mathcal{Z}_\infty = \bigoplus_{i=0}^\infty A_K^i \mathcal{D}$) guarantees that if $x(0) \in z(0) \oplus \mathcal{Z}$, then $x(k) \in z(k) \oplus \mathcal{Z}$ for **all** $k \ge 0$ and **all** admissible disturbances.

### 4.2 Pontryagin Difference Constraint Tightening

To keep the physical actuator strictly inside $\mathcal{U}$ and states inside $\mathcal{X}$, tighten the nominal constraints via the Pontryagin set difference ($\ominus$):

$$
\bar{\mathcal{X}} = \mathcal{X} \ominus \mathcal{Z}, \qquad
\bar{\mathcal{U}} = \mathcal{U} \ominus (-K\mathcal{Z})
$$

For scalar box input bounds $|u| \le u_{\max}$, reserving margin $\Delta u_{\text{margin}} = \max_{e \in \mathcal{Z}} |K e|$ tightens the nominal QP to $|v(k)| \le u_{\max} - \Delta u_{\text{margin}}$, guaranteeing $|u(k)| = |v(k) - Ke(k)| \le u_{\max}$ with **zero additional online QP complexity**.

> **Labs 10–12 Parameter Mapping:** Physical actuator bound $|u| \le 4.0$, tightened nominal bound $|v| \le 2.5$ (`1.5` reserved for $-K(x-z)$), achieving recursive feasibility, zero bound violations, and Input-to-State Stability (ISS).

### 4.3 Lab 09–12 Progression

| Lab | Directory | Verification Target |
|---|---|---|
| **Lab 09** | `09_Constrained_Robust_MPC_Base` | Disturbance-free nominal $z$ + tube feedback $u = v - K(x-z)$ baseline |
| **Lab 10** | `10_Constrained_Robust_MPC_Bounded_Disturbance` | Bounded random disturbance $\|w\|_\infty \le 0.1$ (`srand(42)`), state locked inside RPI tube |
| **Lab 11** | `11_Constrained_Robust_MPC_Model_Uncertainty` | Parameter mismatch between real $(A, B)$ and nominal $(\bar{A}, \bar{B})$ |
| **Lab 12** | `12_Constrained_Robust_MPC_Uncertainty_And_Disturbance` | Simultaneous nonlinear state/input mismatch + disturbance dual-robust Tube-MPC |
