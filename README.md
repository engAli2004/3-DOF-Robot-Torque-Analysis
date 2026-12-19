# 3-DOF Arm Inverse Dynamics and Torque Sizing
Inverse dynamics of a planar 3-link (3R) arm in Python/NumPy: given a joint trajectory, compute the torque each joint motor must deliver, and see how much of it comes from gravity versus motion.

![Joint torques](torques.png)

## Model
Planar arm moving in a vertical plane, with a point mass at the end of each link:

| Link | Mass | Length |
|---|---|---|
| 1 (base) | 2.0 kg | 0.5 m |
| 2 | 1.5 kg | 0.4 m |
| 3 | 1.0 kg | 0.3 m |

```math
\tau = M(q)\,\ddot q + C(q,\dot q)\,\dot q + G(q)
```

For point masses this is computed exactly from the Jacobian $J_i$ of each mass position:

```math
\tau = \sum_i m_i J_i^T \left(J_i \ddot q + \dot J_i \dot q + g\,\hat y\right)
```

which gives the full coupled mass matrix $M = \sum_i m_i J_i^T J_i$, the Coriolis/centrifugal term and the gravity vector. Each joint's gravity term includes the weight of every link beyond it.

**Checks** (printed by the script):
- Energy balance: the work done by the joint torques over the trajectory (−34.843 J) equals the change in kinetic + potential energy (−34.843 J).
- The Coriolis and gravity terms match an independent derivation from the Lagrangian (Christoffel symbols and ∂V/∂q) to within 10⁻⁸.

## Results
Trajectory: $q_1 = \sin t$, $q_2 = \cos t$, $q_3 = \sin(t/2)$ for 10 s.

| Joint | Peak \|torque\| | Peak gravity torque |
|---|---|---|
| 1 (base) | 32.1 N·m | 31.7 N·m |
| 2 | 13.2 N·m | 12.6 N·m |
| 3 | 3.3 N·m | 2.9 N·m |

For this slow trajectory the torques are dominated by gravity, and the base joint needs about 2.4× the torque of joint 2 and about 10× that of joint 3. This is for one trajectory; a motor choice also needs a margin, the RMS (continuous) torque, gear ratio and rotor inertia.

## Run it
```bash
pip3 install numpy matplotlib
python3 dynamics_solver.py      # prints the checks and peak torques, saves torques.png
```

## Assumptions and limits
- Point masses at the link ends (no distributed link inertia).
- No friction, backlash, motor rotor inertia or gear losses.
- Planar motion in a vertical plane, g = 9.81 m/s².

## License
MIT. See [LICENSE](LICENSE).
