---
sidebar: auto
---

# 3. Theory & Math

In this project, we solve multi-agent trajectory optimization by convexifying each agent’s dynamics and collision constraints.  This page lays out the continuous model, discretization, cost terms, and two coordination schemes (Nash vs. ADMM) with both formal definitions and intuitive explanations.

---

## 3.1 Agent Dynamics: The Unicycle Model

### 3.1.1 Physical Interpretation  
We model each robot as a “unicycle” that can move forward/backward and steer, but cannot slide sideways.  This captures many differential-drive or car-like platforms.

### 3.1.2 Continuous-Time Equations  
Let agent \(i\) have state
\[
X_i(t) = 
\begin{bmatrix}
x_i(t) \\[3pt] y_i(t) \\[3pt] \theta_i(t)
\end{bmatrix}, 
\quad
\text{controls }
u_i(t) = 
\begin{bmatrix}
v_i(t) \\[3pt] \omega_i(t)
\end{bmatrix}.
\]
Here:
- \((x_i,y_i)\in\mathbb R^2\) is position in the plane.
- \(\theta_i\in[-\pi,\pi]\) is heading (orientation).
- \(v_i\) is linear speed along the robot’s forward axis.
- \(\omega_i\) is angular rate (turning speed).

The continuous kinematics are
\[
\dot x_i = v_i\cos\theta_i,\quad
\dot y_i = v_i\sin\theta_i,\quad
\dot \theta_i = \omega_i.
\]
- **Why?**  Change in \(x,y\) follows heading \(\theta\); turning rate \(\omega\) directly rotates the vehicle.

---

## 3.2 Discretization via First-Order Hold

To optimize numerically, we sample time \(t\in[0,T]\) at \(K\) equally spaced nodes \(t_k = k\,\Delta t\).  We assume controls \(u_i(t)\) vary linearly between samples (first-order hold).  Then each agent’s dynamics linearize to

\[
X_{i,k+1} 
= A_k\,X_{i,k} \;+\; B_k\,U_{i,k} \;+\; C_k,
\quad
k=0,\dots,K-1,
\]
where
- \(X_{i,k}\approx X_i(t_k)\in\mathbb R^3\),
- \(U_{i,k}\approx u_i(t_k)\in\mathbb R^2\),
- Matrices \(A_k,B_k,C_k\) come from integrating the nonlinear model about a reference trajectory.

> **Key insight.**  By updating these matrices at each SCvx iteration, we keep each subproblem convex while tracking the true nonlinear dynamics.

---

## 3.3 Cost Function Components

Each agent minimizes a weighted sum of intuitive penalties:

1. **Control Effort**  
   \[
   J_{\rm effort}
   = \sum_{k=0}^{K-1}\|U_{i,k}\|_2^2,
   \]
   which discourages large speeds or sharp turns.

2. **Control-Rate Smoothness**  
   \[
   J_{\rm rate}
   = \sum_{k=0}^{K-2}\|\,U_{i,k+1}-U_{i,k}\|_2^2,
   \]
   penalizes sudden changes (jerk) in the control profile.

3. **Heading-Curvature**  
   \[
   J_{\rm curve}
   = \sum_{k=0}^{K-2}(\theta_{i,k+1}-\theta_{i,k})^2,
   \]
   keeps the robot’s heading transitions smooth.

4. **Inertia Regularization**  
   \[
   J_{\rm inertia}
   = \sum_{k=0}^{K}\|X_{i,k} - X_{i,k}^{(\rm prev)}\|_2^2,
   \]
   holds the new trajectory near the linearization point \(X^{(\rm prev)}\).

> **Total cost** with weights \(w_u,w_{\dot u},w_\theta,w_{\rm in}\):  
> \[
> J_i = w_u\,J_{\rm effort}
>     + w_{\dot u}\,J_{\rm rate}
>     + w_\theta\,J_{\rm curve}
>     + w_{\rm in}\,J_{\rm inertia}.
> \]

---

## 3.4 Hard Collision Constraints

### 3.4.1 Safety Margin  
To avoid collisions, any two agents \(i\neq j\) must maintain
\[
\|p_{i,k}-p_{j,k}\|_2 \;=\;
\bigl\|\,(x_{i,k},y_{i,k})-(x_{j,k},y_{j,k})\bigr\|_2 
\;\ge\; d_{\min}.
\]

### 3.4.2 Successive Convexification (Linearization)  
Directly enforcing \(\|p_i-p_j\|\ge d_{\min}\) is nonconvex.  At each SCvx iteration, we linearize about the previous iterate 
\(p_{i,k}^{(\ell)},p_{j,k}^{(\ell)}\) via first-order Taylor:

\[
n_{ij,k}
= \frac{p_{i,k}^{(\ell)} - p_{j,k}^{(\ell)}}{\|p_{i,k}^{(\ell)} - p_{j,k}^{(\ell)}\|_2},
\]
\[
\underbrace{n_{ij,k}^\top\bigl(p_{i,k} - p_{j,k}^{(\ell)}\bigr)}_{\text{affine in }p_{i,k}}
\;\ge\; d_{\min}.
\]

> **Why it works.**  This affine lower bound under‐estimates distance but preserves convexity; SCvx trust‐regions ensure validity of the approximation.

---

## 3.5 Coordination Schemes

### 3.5.1 Iterative Best Response (Nash)

- **Goal.**  Find a profile \(\{X_i^*\}\) where no agent can unilaterally lower its cost.
- **Step for agent \(i\):**  
  \[
    X_i^{(t+1)}
    = \arg\!\min_{X_i} \;J_i\bigl(X_i\,;\,X_{-i}^{(t)}\bigr)
    \quad\text{s.t. dynamics + linearized collisions}.
  \]
- **Stopping** when \(\max_i\|X_i^{(t+1)}-X_i^{(t)}\|<\epsilon\).

> **Intuition.**  Each agent “reacts” to fixed trajectories of others, converging to a Nash equilibrium if changes diminish.

### 3.5.2 ADMM-Wrapped SCvx

We introduce global consensus variables \(Z_i\) for each agent and Lagrange multipliers \(\Lambda_i\).  The augmented Lagrangian is
\[
\mathcal L_\rho
= \sum_i J_i(X_i)
  + \sum_i \Lambda_i^\top\,(X_i - Z_i)
  + \tfrac{\rho}{2}\sum_i\|X_i - Z_i\|_2^2.
\]
Then we iterate:
1. **Primal update:** For each \(i\), solve SCvx subproblem
   \(\min_{X_i}J_i(X_i)+\tfrac\rho2\|X_i - Z_i + \Lambda_i/\rho\|^2\).  
2. **Consensus:** \(Z_i \leftarrow \tfrac1N\sum_j(X_j + \Lambda_j/\rho)\).  
3. **Dual update:** \(\Lambda_i\leftarrow \Lambda_i + \rho\,(X_i - Z_i)\).

> **Why this helps.**  We maintain convexity subproblem-by-subproblem, share only trajectories via \(Z\), and exploit ADMM’s convergence in convex settings.

---

*Next:*  
- **Algorithms** page will present detailed pseudocode, complexity analysis, and practical tips for trust-region tuning.