<div align="center">

# Sampled-Data-Based Iterative Cost-Learning MPC<br>for T–S Fuzzy Systems

**Learning MPC that keeps improving across repeated tasks while staying provably stable under aperiodic (networked) sampling**

[![IEEE TSMC](https://img.shields.io/badge/IEEE%20Trans.%20SMC%3A%20Systems-vol.54%20no.8%20(2024)-1f6feb)](https://doi.org/10.1109/TSMC.2024.3388853)
![JCR](https://img.shields.io/badge/JCR-Top%205%25-0d9488)
![Robots](https://img.shields.io/badge/robots-TurtleBot3%20×2-6b7280)
![Stack](https://img.shields.io/badge/MATLAB%20%7C%20YALMIP%20%7C%20ROS-informational)

<img src="assets/iclmpc_tracking.gif" width="86%" alt="ICLMPC vs H2 on the leader-follower experiment">

<sub>Leader–follower tracking on real mobile robots after 10 iterations. ICLMPC (blue) stays closer to the leader's S-shaped path and finishes with <b>52 % less accumulated cost</b> than a sampled-data <i>H</i><sub>2</sub>-optimal controller (orange).</sub>

</div>

---

## TL;DR

**Learning MPC** (Rosolia & Borrelli, 2018) improves performance on repetitive tasks by reusing data from previous iterations. It assumes a discrete-time model with a **fixed** sampling period. In a **networked control system** the sampling interval varies (delay, packet loss), and that assumption breaks stability.

**ICLMPC** extends learning MPC to **aperiodic sampled-data T–S fuzzy systems**. The key ingredient is a new terminal cost:

```math
H^{j-1}(x)=\underbrace{R^{j-1}(x)}_{\text{iteratively minimized function (learned from data)}}+\underbrace{W(x)}_{\text{Lyapunov fn. with looped-functional}}
```

- $R^{j-1}$ makes the cost **decrease monotonically over iterations**, as in learning MPC.
- $W$ makes the closed loop **asymptotically stable for any sampling interval** $h_k\in[h_m,h_M]$, with $h_M$ obtained from LMIs.
- No hand-made reference trajectory and no discretization of the continuous-time plant are needed.

| Example | Outcome |
|---|---|
| Van der Pol oscillator, periodic $h_k=0.5$ | cost converges to 99.629 (= finite-horizon lower bound) |
| Van der Pol oscillator, **aperiodic** $h_k\in(0,0.5]$ | cost converges to 99.665 in 3 iterations, stable |
| WMR leader–follower (sim.) | feasible up to $h_M=0.1$ (LMPC: 0.05), with less data and computation |
| **WMR experiment** | total cost **8.985 vs 18.776** ($H_2$-optimal), **−52 %** |

---

## How one iteration works

```mermaid
flowchart TB
    A["Iteration j−1 data<br/>(x, u) at aperiodic t_k"] --> SS["Sampled safe set SSʲ⁻¹"]
    A --> R["Iteratively minimized function<br/>Rʲ⁻¹(x) = min cost-to-go"]
    LMI["LMIs (looped-functional)<br/>→ P, S₁, S₂, Y, Z, h_M"] --> W["W(x) + invariant set 𝒫"]
    SS --> OCP
    R --> OCP
    W --> OCP
    OCP["Finite-horizon OCP at t_k<br/>min ∫L dt + Hʲ⁻¹(x(t_k+T_p))<br/>s.t. T–S fuzzy dynamics, x∈X, u∈U,<br/>x(t_k+T_p) ∈ 𝒫 ∩ SSʲ⁻¹"] --> U["Apply first input<br/>(zero-order hold)"]
    U --> P(["Plant over network<br/>h_k ∈ [h_m, h_M]"])
    P --> D["Store iteration j data"]
    D -. "next iteration" .-> A
```

---

## Method

### Aperiodic sampled-data T–S fuzzy model

```math
\begin{aligned}
&\dot x(t)=\sum_{i=1}^{n_r}\rho_i(\theta(t))\big[A_i x(t)+B_i u(t)\big],\\
&u(t)=\kappa\big(\rho(t_k),x(t_k)\big),\quad t\in[t_k,t_{k+1}),\quad h_k=t_{k+1}-t_k\in[h_m,h_M]
\end{aligned}
```

### ICLMPC problem at sampling instant $t_k$ of iteration $j$

```math
\begin{aligned}
J^{\mathrm{ICLMPC},j}_{t_k\to t_k+T_p} = \min_{u(\cdot)}\ & \int_{t_k}^{t_k+T_p} \big(x^\top Qx+u^\top Gu\big)\,ds + H^{j-1}\big(x_{t_k+T_p|t_k}\big)\\
\text{s.t.}\ & \dot x=\textstyle\sum_i\rho_i(\theta)(A_ix+B_iu),\quad x\in\mathcal X,\ u\in\mathcal U,\\
& x_{t_k|t_k}=x^j(t_k),\qquad x_{t_k+T_p|t_k}\in\mathcal P\cap\mathcal{SS}^{j-1}
\end{aligned}
```

### Terminal cost: looped-functional + iteratively minimized function

```math
\begin{aligned}
W(x_t)={}&x_t^\top P x_t+(t_{k+1+n_p}-t)\Big[\zeta^\top S_1\zeta+\mathrm{Sym}\{\zeta^\top S_2x_{t_{k+n_p}}\}+\int_{t_{k+n_p}}^{t}\dot x_s^\top Y\dot x_s\,ds\Big]\\
&+(t-t_{k+n_p})\,x_{t_{k+n_p}}^\top Z\,x_{t_{k+n_p}},\qquad \zeta=x_t-x_{t_{k+n_p}}
\end{aligned}
```

```math
R^{j}(x)=\min_{(i,s)\in\mathcal F^j(x)}\ \sum_{s}\int_{t_s}^{t_{s+1}}L\big(x^i(t_s),u^i(t_s)\big)\,dl
```

The looped part vanishes at both ends of every sampling interval, so it does not need to be positive. That makes it less conservative than a Lyapunov–Krasovskii functional and gives a larger maximum allowable sampling interval. Since $\dot H^{j-1}\le-L$, the optimal cost is non-increasing along time (Theorem 1, asymptotic stability) and across iterations (Remark 6).

---

## Results

### Real-robot experiment (leader–follower, 10 iterations)

<p align="center"><img src="assets/experiment_results.png" width="100%" alt="Experiment results"></p>

Setup: $T_p=10$ s, $h_M=0.1$ s, $Q=I_3$, $G=0.1I_2$, $v_F\in[0,0.3]$ m/s, $\omega_F\in[-\pi/4,\pi/4]$ rad/s, leader $v_L=0.1$ m/s, $\omega_L=\mathrm{sgn}(t-5)\,\pi/5$.

| Controller | Total cost |
|---|---|
| Sampled-data $H_2$-optimal (structured gain) | 18.776 |
| **ICLMPC (iteration 10)** | **8.985** |

### Experiment snapshots (ICLMPC, iteration 10)

<p align="center"><img src="assets/experiment_snapshots.jpg" width="100%" alt="Experiment snapshots t = 0, 2, 6, 9, 10 s"></p>

---

## Repository structure

```
├── matlab/
│   ├── experiment/
│   │   ├── main_looped_success_WMR.m   # LMI design (looped-functional) + ICLMPC for the WMR
│   │   ├── Nplant.m, rk6.m             # plant model and integrator
│   │   ├── state_traj_graph.m          # trajectory figure
│   │   └── cost_graph.m                # accumulated-cost figure
│   └── comparison_lmpc/                # Example 2: LMPC vs ICLMPC (feasibility, computation time)
│       ├── main.m, LMPC.m, FTOCP.m, solve_CFTOCP.m, DefineSystem.m, ComputeCost.m
│       └── plot_comtime.m
├── ros_experiment/                     # ROS nodes for leader / follower TurtleBot3
├── data/                               # logged experiment data (H2, iteration 10, leader, feasible)
└── assets/
```

Requirements: MATLAB with [YALMIP](https://yalmip.github.io/) and SeDuMi (LMIs) and an NLP solver for the finite-horizon OCP.

---

## Citation

```bibtex
@article{han2024sampled,
  title   = {Sampled-Data-Based Iterative Cost-Learning Model Predictive Control for {T--S} Fuzzy Systems},
  author  = {Han, Seungyong and Park, Sejun and Lee, Sangmoon},
  journal = {IEEE Transactions on Systems, Man, and Cybernetics: Systems},
  volume  = {54}, number = {8}, pages = {4701--4712}, year = {2024},
  doi     = {10.1109/TSMC.2024.3388853}
}
```

Co-authored with Seungyong Han (first author) and Prof. Sangmoon Lee, Physical Intelligence Laboratory, Kyungpook National University. Supported by the National Research Foundation of Korea (NRF-2022R1A4A1023248).
