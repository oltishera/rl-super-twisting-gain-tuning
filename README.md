# RL-Based Gain Tuning for Super-Twisting Sliding Mode Control

This project investigates the use of Deep Reinforcement Learning (DDPG) for state-dependent gain tuning of Super-Twisting Sliding Mode Controllers (ST-SMC).

---

## Problem

The Super-Twisting algorithm is a robust higher-order sliding mode controller capable of finite-time convergence while maintaining a continuous control signal.

However, its performance depends critically on the choice of gains.

- Gains tuned for large deviations may cause excessive control effort near equilibrium  
- Gains tuned for small deviations may lead to slow convergence  

In practice, gain selection becomes a compromise across operating conditions.

---

## Approach

The gain tuning problem is formulated as a **Markov Decision Process (MDP)**.

- **State**: system states and sliding variable  
- **Action**: controller gains (k1, k2)  
- **Policy**: learned via Deep Deterministic Policy Gradient (DDPG)

Importantly:

> The structure of the Super-Twisting controller remains unchanged.  
> Reinforcement learning is used only as a mechanism for **online gain selection**.

---

## Controller

The control input is composed of:

- Equivalent control term  
- Super-Twisting correction:

u<sub>st</sub> = −k₁ |s|<sup>1/2</sup> sign(s) + v  
v̇ = −k₂ sign(s)

A smoothed sign function is used for numerical stability.

---

## Training Scenarios

Two training setups are considered:

### 1. Single Initial Condition
- Policy trained for a fixed initial state  
- Allows trajectory-specific optimization  

### 2. Range-Based Training
- Initial conditions sampled from a predefined domain
- Improves performance across operating conditions  

---

## Evaluation Metrics

Performance is evaluated using:

- State regulation time t_reg_x
- Sliding variable convergence time t_reg_s
- Peak control input u_max
- Cumulative control effort ∫u² dt  
- Sliding error ∫s² dt  

All results are compared against a **fixed-gain baseline ST controller**.

---

## Results and Key Findings

The learned policy is evaluated against a fixed-gain Super-Twisting controller.

**Evaluation point:**  
Range-based training, tested at  
x₀ = [0, 2]ᵀ

---

### Performance Comparison

| Metric                            | Baseline ST | ST + DDPG | Improvement |
|----------------------------------|------------|-----------|-------------|
| State regulation time t_reg_x [s] | 8.97 | 5.67 | 36.8% |
| Sliding convergence t_reg_s [s]   | 8.59 | 4.07 | 52.6% |
| Peak control u_max [N]            | 14.05 | 13.39 | 4.7% |
| Control energy ∫ u² dt [N²·s]     | 156.9 | 15.2 | 90.3% |
| Sliding error ∫ s² dt             | 1.776 | 0.638 | 64.1% |

---

### Key Findings

- The learned policy consistently achieves and maintains the sliding regime  
- Faster convergence to the sliding manifold (~50% improvement)  
- Significant reduction in control energy (~90%)  
- Comparable (slightly reduced) peak control effort  
- Improved sliding accuracy (reduced ∫s² dt)  
- Range-based training leads to more consistent behavior across the state space  

---

### Interpretation

The policy adapts gains based on the system state:

- more aggressive action when far from equilibrium  
- smoother behavior near the sliding surface  

This results in more efficient control without modifying the underlying Super-Twisting structure.

Overall, the approach acts as a **state-dependent gain selection mechanism**, complementing classical design rather than replacing it.

---

## Implementation

- Python (PyTorch, Numpy): RL training and rollout generation  
- MATLAB: baseline simulation, metrics, and comparison  

Rollouts are exchanged via text files.

---

## Repository Structure

notebooks/
- single_point_training.ipynb
- range_training.ipynb

matlab/
- baseline_vs_ddpg_comparison.m

requirements.txt

---

## Notes

- The methodology is evaluated on a nonlinear mass–spring–damper system  
- The approach remains general and can be extended to other systems (reward weights must be appropriately tuned)  
- Results should be interpreted within the limitations of simulation-based evaluation  

---

## Author

Olti Shera

MSc Mechatronic Engineering – Politecnico di Torino