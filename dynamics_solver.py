import numpy as np
import matplotlib.pyplot as plt

#Physical Parameters
links = [{'m': 2.0, 'l': 0.5}, {'m': 1.5, 'l': 0.4}, {'m': 1.0, 'l': 0.3}]
g = 9.81

# 2. Dynamics Engine: Calculate Torque using the Euler-Lagrange method
def get_3dof_torques(q, q_dot, q_ddot):
    q1, q2, q3 = q
    
    # M(q): Mass matrix for the 3-link kinematic chain
    M = np.array([
        [links[0]['m']*links[0]['l']**2, 0, 0],
        [0, links[1]['m']*links[1]['l']**2, 0],
        [0, 0, links[2]['m']*links[2]['l']**2]
    ])
    
    # G(q): Gravity vector representing the static torque at each joint
    G = np.array([
        (links[0]['m'] + links[1]['m'] + links[2]['m']) * g * links[0]['l'] * np.cos(q1),
        (links[1]['m'] + links[2]['m']) * g * links[1]['l'] * np.cos(q1 + q2),
        links[2]['m'] * g * links[2]['l'] * np.cos(q1 + q2 + q3)
    ])
    
    # τ = M(q)q'' + G(q)
    return M @ q_ddot + G

# 3. Trajectory: Define the movement profile (position, velocity, acceleration)
t = np.linspace(0, 10, 200)
q_t = np.array([np.sin(t), np.cos(t), np.sin(t/2)])
dq_t = np.array([np.cos(t), -np.sin(t), 0.5*np.cos(t/2)])
ddq_t = np.array([-np.sin(t), -np.cos(t), -0.25*np.sin(t/2)])

# 4. Computation: Map the torque over the entire trajectory
torques = np.array([get_3dof_torques(q_t[:,i], dq_t[:,i], ddq_t[:,i]) for i in range(200)])

# 5. Visualization
plt.figure(figsize=(10, 6))
plt.plot(t, torques)
plt.title("3-DOF Manipulator Joint Torque Analysis")
plt.xlabel("Time (s)")
plt.ylabel("Required Joint Torque (Nm)")
plt.legend(["Joint 1 (Base)", "Joint 2 (Shoulder)", "Joint 3 (Elbow)"])
plt.grid(True)
plt.show()