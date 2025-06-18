Welcome to **Dynamic Programming for Multi-Agent Trajectory Optimization**!  
This project implements three complementary frameworks for generating safe, smooth, and efficient motion plans for teams of unicycle-type robots:

> **Elevator Pitch:**  
> We leverage Successive Convexification (SCvx) to solve single-agent nonlinear trajectory problems, then scale to multi-agent settings via  
> 1. **SCvx + ADMM**: distributes the coupling through an ADMM loop,  
> 2. **SCvx + Game (Nash IBR)**: uses iterative best-response games to find a Nash equilibrium.  
> Both approaches achieve collision avoidance, fast convergence, and tunable trade-offs between control effort, path length, and safety margins.

---

## 🔗 Quick Links

1. **[Background & Motivation](Background-&-Motivation)**  
2. **[Theory & Math](Theory-&-Math)**  
3. **[Algorithms](Algorithms)**  
   - [SCvx](Algorithms#SCvx)  
   - [SCvx + ADMM](Algorithms#SCvx-+-ADMM)  
   - [SCvx + Game (Nash IBR)](Algorithms#SCvx-+-Game-(Nash-IBR))  
4. **[Code Architecture](Code-Architecture)**  
5. **[Getting Started](Getting-Started)**  
6. **[Experiments & Results](Experiments-&-Results)**  
7. **[Comparison & Analysis](Comparison-&-Analysis)**  
8. **[Parameter Tuning](Parameter-Tuning)**  
9. **[FAQ & Troubleshooting](FAQ-&-Troubleshooting)**  
10. **[Future Directions](Future-Directions)**  

---

> _“Whether you’re exploring nonlinear single-agent MPC or tackling multi-robot coordination, this repository offers a modular, extensible toolbox — perfect for research, teaching, or real-world testing.”_

**Next**: head over to the [Background & Motivation](Background-&-Motivation) page to learn why we chose Successive Convexification and game-theoretic methods.  