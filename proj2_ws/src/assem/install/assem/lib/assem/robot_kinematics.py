import numpy as np

# UR3e DH table (a, d, alpha, theta offset), matching ur_description
# FK is expressed in the UR "base" frame (same as "Base" on the teach pendant)
dh_table = [
    (0,        0.15185,  np.pi/2, 0),
    (-0.24355, 0,        0,       0),
    (-0.2132,  0,        0,       0),
    (0,        0.13105,  np.pi/2, 0),
    (0,        0.08535, -np.pi/2, 0),
    (0,        0.0921,   0,       0)
]

# frame 6 to tool tip. Identity = bare flange; put your measured tool offset here
T6tool = np.eye(4)

# funtion for transformation matrix for each joint
def tMatrix(a, d, alpha, angle):
    return np.array([
        [np.cos(angle), -np.sin(angle) * np.cos(alpha),  np.sin(angle) * np.sin(alpha), a * np.cos(angle)],
        [np.sin(angle),  np.cos(angle) * np.cos(alpha), -np.cos(angle) * np.sin(alpha), a * np.sin(angle)],
        [0, np.sin(alpha), np.cos(alpha), d],
        [0, 0, 0, 1]])


def fk(thetas):
    # transfer matrix between each joint
    T01 = tMatrix(dh_table[0][0], dh_table[0][1], dh_table[0][2], dh_table[0][3] + thetas[0])
    T12 = tMatrix(dh_table[1][0], dh_table[1][1], dh_table[1][2], dh_table[1][3] + thetas[1])
    T23 = tMatrix(dh_table[2][0], dh_table[2][1], dh_table[2][2], dh_table[2][3] + thetas[2])
    T34 = tMatrix(dh_table[3][0], dh_table[3][1], dh_table[3][2], dh_table[3][3] + thetas[3])
    T45 = tMatrix(dh_table[4][0], dh_table[4][1], dh_table[4][2], dh_table[4][3] + thetas[4])
    T56 = tMatrix(dh_table[5][0], dh_table[5][1], dh_table[5][2], dh_table[5][3] + thetas[5])

    # transformation matrix from base to end effector
    T02 = T01 @ T12
    T03 = T02 @ T23
    T04 = T03 @ T34
    T05 = T04 @ T45
    T06 = T05 @ T56

    T0tool = T06 @ T6tool
    
    T00 = np.eye(4)

    T_base = [T00, T01, T02, T03, T04, T05]
    T_prev = [T01, T12, T23, T34, T45, T56]

    return T_base, T_prev, T0tool


def ik(thetas, target, max_iter=500, step=0.1, tolerance = 1e-5, lam=0.05):    

    # boundary conditions for joints:
    q2_min = -np.pi      # keeps the shoulder above the table
    q2_max = 0.0

    # use current joint angles as initial configuration
    thetas = np.asarray(thetas, dtype=float).copy()

    # target xyz position
    p_goal = np.asarray(target, dtype=float)

    #orientation constraint
    z_goal = np.array([0.0, 0.0, -1.0])

    J = np.zeros((5, 6))

    # loop to solve for joint angles using xdot = J * qdot
    for i in range(max_iter):

        T_base, _, T_current = fk(thetas)
        p_tool = T_current[0:3, 3]

        J_full = np.zeros((6, 6))
        for j in range(6):
            z = T_base[j][0:3, 2]
            O = T_base[j][0:3, 3]
            J_full[0:3, j] = np.cross(z, p_tool - O)
            J_full[3:6, j] = z

        J = np.vstack((J_full[0:3, :], J_full[3:5, :]))

        # position error
        p_e = p_goal - p_tool
    
        #orientation error
        z_current = T_current[0:3, 2]

        R_e = np.cross(z_current, z_goal)

        # Only constrain the x and y components of orientation
        orientation_error = R_e[0:2]
    
        e = np.concatenate((p_e, orientation_error))
    
        # check size of error, if small enough, break
        e_len = np.linalg.norm(e)

        if e_len < tolerance:
            break
    
        # solve for xdot = J * qdot
        # x_dot = e
        dq = J.T @ np.linalg.solve(J @ J.T + lam**2 * np.eye(5), e)
        thetas += step * dq

        thetas[1] = np.clip(thetas[1], q2_min, q2_max)
    
    # No angle wrapping: UR joints span +/-360 deg, so wrapping can cause a full turn.
    # Check that the answer really reaches the target.
    _, _, T_final = fk(thetas)
    reached = (np.linalg.norm(p_goal - T_final[0:3, 3]) < 1e-3
               and np.dot(T_final[0:3, 2], z_goal) > 0.999)

    return thetas, reached