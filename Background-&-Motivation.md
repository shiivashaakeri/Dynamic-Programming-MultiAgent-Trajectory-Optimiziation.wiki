# Background & Motivation

## 1. The Multi-Agent Motion-Planning Challenge
Coordinating multiple robots (or vehicles) is much harder than single-agent planning:

- **State dimensionality explodes.** Each new agent adds its own position, heading, and control history.  
- **Coupled safety constraints.** Collision avoidance induces nonconvex constraints across agents.  
- **Real-world examples**  
  - Intersection management for autonomous cars  
  - Warehouse robot fleets navigating shared aisles  
  - Drone swarms performing coordinated surveys  

## 2. Dynamics & Safety Coupling
- **Nonlinear agent dynamics.** We model each robot as a unicycle:  
  ```math
    \dot x = v \cos\theta,\quad
    \dot y = v \sin\theta,\quad
    \dot\theta = \omega
  ```
- **Hard collision constraints.** For any pair \((i,j)\) and time \(t\),
  ```math
    \|p_i(t)-p_j(t)\| \;\ge\; d_{\min}
  ```
  couples all trajectories in a nonconvex way.

## 3. Why Not Off-The-Shelf Planners?
- **Sampling methods** (RRT*, PRM) can handle obstacles but struggle with tight dynamic limits and nonconvex safety margins.  
- **Centralized nonlinear programming** (e.g. direct transcription + IPOPT) handles dynamics but scales poorly with agent count and often stalls on large problems.

## 4. Convexification to the Rescue
- **Successive Convexification (SCvx)** reformulates each nonconvex optimal-control problem as a sequence of convex QPs by:
  1. **Linearizing** dynamics and constraints around a reference trajectory.  
  2. **Trust-region** to keep iterates valid.  
  3. **Slack variables** to guarantee feasibility.
- Empirically shown to converge to a local optimum in a handful of iterations.

## 5. Distribution vs. Game-Theory
Two ways to scale SCvx to many agents:

1. **SCvx + ADMM**  
   - Write a single QP whose decision variables include every agent’s trajectory.  
   - Use ADMM to split the problem into per-agent subproblems + a global consensus step.  
   - Pros: Can exploit dual-decomposition theory; often linear convergence on convexified subproblems.  
2. **SCvx + Nash IBR**  
   - Treat each agent as a “player” in a noncooperative game.  
   - In each outer iteration, each agent “best-responds” by solving its own SCvx with neighbors’ trajectories held fixed.  
   - Stops when no one can improve beyond a tolerance—i.e. a Nash equilibrium.  
   - Pros: Fully decentralized; no global consensus variable.
