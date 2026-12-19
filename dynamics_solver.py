"""Inverse dynamics of a planar 3-link (3R) arm with point masses at the link ends.

tau = M(q) q_ddot + C(q, q_dot) q_dot + G(q)

For point masses the equation can be written exactly with the Jacobian J_i of
each mass position p_i:

    tau = sum_i m_i J_i^T (J_i q_ddot + Jdot_i q_dot + g_vec)

The script computes M, the Coriolis/centrifugal term C(q, q_dot) q_dot and G
separately, checks them with an energy balance, and plots the joint torques
along a sinusoidal trajectory.
"""
import numpy as np
import matplotlib.pyplot as plt

# Physical parameters: point mass m [kg] at the end of each link of length l [m]
links = [{'m': 2.0, 'l': 0.5}, {'m': 1.5, 'l': 0.4}, {'m': 1.0, 'l': 0.3}]
g = 9.81
m = np.array([lk['m'] for lk in links])
l = np.array([lk['l'] for lk in links])


def _abs_angles(q):
    """Absolute link angles theta_k = q_1 + ... + q_k."""
    return np.cumsum(q)


def mass_jacobian(q, i):
    """2x3 Jacobian of the position of mass i (at the end of link i)."""
    th = _abs_angles(q)
    J = np.zeros((2, 3))
    for j in range(i + 1):          # joint j moves every link k >= j
        for k in range(j, i + 1):
            J[0, j] += -l[k] * np.sin(th[k])
            J[1, j] += l[k] * np.cos(th[k])
    return J


def mass_jdot_qdot(q, q_dot, i):
    """Velocity-product acceleration term Jdot_i q_dot of mass i."""
    th = _abs_angles(q)
    w = np.cumsum(q_dot)            # absolute link angular rates
    a = np.zeros(2)
    for k in range(i + 1):
        a += -l[k] * w[k] ** 2 * np.array([np.cos(th[k]), np.sin(th[k])])
    return a


def dynamics_terms(q, q_dot):
    """Return M(q), C(q, q_dot) q_dot and G(q)."""
    M = np.zeros((3, 3))
    c = np.zeros(3)
    G = np.zeros(3)
    for i in range(3):
        J = mass_jacobian(q, i)
        M += m[i] * J.T @ J
        c += m[i] * J.T @ mass_jdot_qdot(q, q_dot, i)
        G += m[i] * J.T @ np.array([0.0, g])     # gravity acts along -y
    return M, c, G


def get_3dof_torques(q, q_dot, q_ddot):
    """Joint torques [N m] for a given position, velocity and acceleration."""
    M, c, G = dynamics_terms(q, q_dot)
    return M @ q_ddot + c + G


def energy(q, q_dot):
    """Kinetic + potential energy, used to check the model."""
    M, _, _ = dynamics_terms(q, q_dot)
    ke = 0.5 * q_dot @ M @ q_dot
    th = _abs_angles(q)
    pe = sum(m[i] * g * np.sum(l[:i + 1] * np.sin(th[:i + 1])) for i in range(3))
    return ke + pe


def trajectory(t):
    q = np.array([np.sin(t), np.cos(t), np.sin(t / 2)])
    dq = np.array([np.cos(t), -np.sin(t), 0.5 * np.cos(t / 2)])
    ddq = np.array([-np.sin(t), -np.cos(t), -0.25 * np.sin(t / 2)])
    return q, dq, ddq


if __name__ == "__main__":
    t = np.linspace(0, 10, 2001)
    taus, grav, power = [], [], []
    for ti in t:
        q, dq, ddq = trajectory(ti)
        tau = get_3dof_torques(q, dq, ddq)
        taus.append(tau)
        grav.append(dynamics_terms(q, dq)[2])
        power.append(tau @ dq)
    taus, grav, power = np.array(taus), np.array(grav), np.array(power)

    # Check: work done by the joint torques must equal the change in energy
    work = np.sum(0.5 * (power[1:] + power[:-1]) * np.diff(t))   # trapezoid rule
    q0, dq0, _ = trajectory(t[0])
    q1, dq1, _ = trajectory(t[-1])
    d_energy = energy(q1, dq1) - energy(q0, dq0)
    print(f"Energy check: work = {work:.4f} J, change in energy = {d_energy:.4f} J")

    names = ["Joint 1 (base)", "Joint 2", "Joint 3"]
    print("\nPeak |torque| over the trajectory [N m]")
    for k in range(3):
        print(f"  {names[k]}: total {np.abs(taus[:, k]).max():6.2f}"
              f"   gravity only {np.abs(grav[:, k]).max():6.2f}")

    plt.figure(figsize=(10, 6))
    plt.plot(t, taus)
    plt.title("Planar 3-link arm: joint torques along the trajectory")
    plt.xlabel("Time (s)")
    plt.ylabel("Joint torque (N m)")
    plt.legend(names)
    plt.grid(True)
    plt.savefig("torques.png", dpi=150, bbox_inches="tight")
    plt.show()
