# 🚀 Dynamic-Programming Multi-Agent Trajectory Optimization

Welcome to the **SCvx & Multi-Agent Trajectory Optimization** project!  
This repository provides a suite of algorithms for planning collision-free paths for multiple unicycles (or other robots) by marrying:

- **Successive Convexification (SCvx):** turns a non-convex trajectory problem into a sequence of convex subproblems.  
- **ADMM Wrapping:** distributes the SCvx subproblems across agents with fast primal–dual consensus.  
- **Nash-Game IBR:** models each agent as playing a best-response game, iterating to a non-cooperative equilibrium.

---

## 📑 Quick Links

1. **[Background & Motivation](Background-&-Motivation)**  
2. **[Theory & Math](Theory-&-Math)**  
3. **[Algorithms](Algorithms)**  
4. **[Code Architecture](Code-Architecture)**  
5. **[Getting Started](Getting-Started)**  
6. **[Experiments & Results](Experiments-&-Results)**  
7. **[Comparison & Analysis](Comparison-&-Analysis)**  
8. **[Parameter Tuning](Parameter-Tuning)**  
9. **[FAQ & Troubleshooting](FAQ-&-Troubleshooting)**  
10. **[Future Directions](Future-Directions)**  

---

> **Elevator pitch:**  
> We solve the hard, non-convex problem of multi-robot trajectory planning by (1) **convexifying** with SCvx, then (2) **distributing** either via ADMM or via a **game-theoretic** iterative best-response. This yields real-time-capable, convergent methods that respect dynamics, control limits, and safety margins.

Feel free to click any of the chapters above to dive into the details!