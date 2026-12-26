# Double Inverted Pendulum Modeling and Control

Homework and small projects for **MECH6910T — Data Driven Modeling and Control of Dynamic Systems**, offered at **The Hong Kong University of Science and Technology (HKUST)** in **Fall 2024**.

The goal was to balance two coupled links upright on a wheeled base. The planar model tracks the wheel angle, the two link angles, and their corresponding angular velocities. The control input is the commanded wheel angular acceleration. The project covers first-principles modeling, feedback control, system identification from data, and reinforcement learning.

![Hardware demo of the wheeled double inverted pendulum balancing upright](assets/demo.gif)

## Modeling and control

### Homework 1 · Dynamics and feedback design

I derived the coupled nonlinear equations using the Euler–Lagrange method and linearized them around the upright equilibrium. I checked controllability and observability and used pole locations to verify open-loop instability. In MATLAB and Simulink, I compared full-state linear quadratic regulator (LQR) feedback with proportional–derivative (PD) feedback during recovery from an initial tilt and after a brief force at the tip of the upper link. Both controllers brought the links back upright in simulation. The comparison tracked link overshoot, wheel travel, and commanded acceleration.

[Modeling and simulation code](codes/HW1) · [Equation derivations](assets/HW1_list_of_eqs.pdf) · [Homework 1 report](assets/HW1_report.pdf)

### Homework 2 · System identification and hardware testing

- **Sparse system identification.** I applied Sparse Identification of Nonlinear Dynamics (SINDy) with control to fit a local model using a first-order library of states and input. I compared derivatives from raw finite differences, spline-smoothed measurements, and the nonlinear physics model. Spline smoothing improved the simulated prediction over raw differences. The fit using model-derived accelerations reproduced stable closed-loop behavior over the 10-second comparison. [SINDy code and datasets](codes/HW2/Q1)
- **Embedded LQR and validation.** I tuned the LQR state and input weights, simulated actuator saturation, and implemented the feedback law in C for the two-wheel platform. The measured link angles followed the simulated response most closely in the first three seconds of the hardware trial. The recorded angles then began to oscillate, and the rig eventually fell. [LQR design and firmware](codes/HW2/Q2) · [Experiment logs and analysis](codes/HW2/Q3)
- **Reinforcement learning.** I built a custom Gymnasium environment and trained two Deep Deterministic Policy Gradient (DDPG) policies with Stable-Baselines3 to test the effect of penalizing control effort in the reward. Both policies balanced the pendulum in simulation. I exported the actors’ weights and biases for C inference. The firmware build failed, and the report identifies limited board memory as the likely cause. [DDPG training and C inference](codes/HW2/Q4)

[Homework 2 report](assets/HW2_report.pdf)

## Skills I learned

- Derive nonlinear models of coupled mechanical systems and use Jacobians to build local state-space models.
- Assess stability, controllability, and observability, and tune feedback gains to trade off settling time, overshoot, and actuator effort.
- Prepare noisy sensor data for system identification using spline smoothing and numerical differentiation, then evaluate the fitted dynamics in closed-loop simulation.
- Design a continuous-control reinforcement learning environment, shape rewards, and evaluate learned policies against a model-based controller.
- Translate a control law into embedded C, compare experimental time series with simulated trajectories, and account for actuator and memory limits when planning deployment.

## Run the MATLAB examples

Use MATLAB with Simulink and Control System Toolbox for the feedback comparisons. The symbolic derivations use Symbolic Math Toolbox. From the project root in MATLAB, run the following to reproduce the LQR and PD comparisons and the SINDy baseline comparison with the included data.

```matlab
projectRoot = pwd;
cd(fullfile(projectRoot, 'codes', 'HW1'))
Q5b_case1
Q5b_case2

cd(fullfile(projectRoot, 'codes', 'HW2', 'Q1'))
addpath('lib')
Q1
cd(projectRoot)
```
