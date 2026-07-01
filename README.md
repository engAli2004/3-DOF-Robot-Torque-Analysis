# 3-DOF Manipulator Inverse Dynamics Solver
<img width="1000" height="600" alt="TorqueVisualization" src="https://github.com/user-attachments/assets/c4b7f99a-8582-469c-a08a-133f79de0a2d" />

The graph visualizes the Euler-Lagrange dynamics of the 3-DOF arm. The sinusoidal frequency represents the commanded trajectory, while the vertical amplitude hierarchy proves that the base actuators must be sized significantly larger than the distal actuators to counteract the compounded gravitational moments of the kinematic chain
## Project Overview
This repository contains a Python-based inverse dynamics solver for a 3-Degree-of-Freedom (3-DOF) spatial robotic manipulator. The project demonstrates the application of rigid body dynamics to calculate the required joint torques based on link inertia, mass distribution, and gravitational loading across a specified trajectory.

This tool is designed to assist in the mechanical analysis and motor sizing phases of mechatronic system design.

## Features
* **Physics-Based Simulation**: Implements Euler-Lagrange equations to model complex mechanical behavior.
* **Matrix Computation**: Dynamically calculates the Mass/Inertia matrix and Gravity vector at each time step.
* **Trajectory Analysis**: Evaluates torque requirements continuously across a parameterized sinusoidal trajectory.
* **Data Visualization**: Automatically generates time-series plots of joint torque requirements.

## Engineering and Mathematical Background
The required joint torques are computed using the standard rigid body dynamics equation:

$$ \tau = M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) $$

Where:
* **$\tau$**: Required torque vector $(3 \times 1)$
* **$M(q)$**: Mass/Inertia matrix $(3 \times 3)$
* **$C(q, \dot{q})$**: Coriolis and Centrifugal force matrix $(3 \times 3)$ *(Note: Simplified in this baseline model)*
* **$G(q)$**: Gravity loading vector $(3 \times 1)$
* **$q, \dot{q}, \ddot{q}$**: Joint position, velocity, and acceleration vectors

### Engineering Assumptions
To establish a baseline analytical model, the following mechanical assumptions are applied:
1. All robotic links are modeled as perfectly rigid bodies with point masses concentrated at their distal ends.
2. Internal joint friction, backlash, and actuator rotor inertia are neglected.
3. The manipulator operates in a standard gravitational field ($g = 9.81 \text{ m/s}^2$).
