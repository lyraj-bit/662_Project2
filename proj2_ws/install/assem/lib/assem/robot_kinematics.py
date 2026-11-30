import numpy as np

# establish DH table (a, d, alpha, theta)
dh_table = [
    (0, 0.09982, np.pi/2, 0),
    (0.4316, 0, 0, -np.pi/2),
    (0.3918, 0, 0, 0),
    (0, 0.11432, np.pi/2, -np.pi/2),
    (0, 0.09577, -np.pi/2, 0),
    (0, 0.04852, 0, 0)
]

# set matrix from frame 6 to endpoint of tool
T6tool = np.array([[1, 0, 0, 0], 
                    [0, 1, 0, -0.06],
                    [0, 0, 1, 0.133],
                    [0, 0, 0, 1]])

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


def ik(thetas, target, max_iter=200, step=0.1):    

    # boundary conditions for joints:
    q1_min = -np.pi / 2
    q1_max = np.pi / 2

    # use current joint angles as initial configuration
    thetas = np.asarray(thetas, dtype=float).copy()

    # target xyz position
    p_goal = np.asarray(target, dtype=float)

    #orientation constraint
    z_goal = np.array([0.0, 0.0, -1.0])

    # T_goal = np.array([[1, 0, 0, x_targ], 
    #                     [0, -1, 0, y_targ],
    #                     [0, 0, -1, z_targ],
    #                     [0, 0, 0, 1]])    
    
    # guess angles to start, and minimize error off of
    # guess_thetas = [0, 0, 0, 0, 0, 0]  # in degrees
    # thetas = np.radians(guess_thetas)
    
    J = np.zeros((5, 6))

    # loop to solve for joint angles using xdot = J * qdot
    for i in range(max_iter):

        T_base, T_prev, T_current = fk(thetas)

        tool_position = T_current[0:3, 3]

        J_full = np.zeros((6, 6))

        for j in range(6):

            z = T_prev[j][0:3, 2]
            O = T_prev[j][0:3, 3]

            v = np.cross(z, tool_position - O)

            J_full[0:3, j] = v
            J_full[3:6, j] = z

        # position error
        p_current = T_current[0:3, 3]
        p_e = p_goal - p_current
    
        # x_current = T_current[0:3, 0]
        # x_goal = T_goal[0:3, 0]
    
        # y_current = T_current[0:3, 1]
        # y_goal = T_goal[0:3, 1]
    
        # z_current = T_current[0:3, 2]
        # z_goal = T_goal[0:3, 2]
    
        # R_e = 0.5 * (np.cross(x_current, x_goal) + np.cross(y_current, y_goal) + np.cross(z_current, z_goal))

        #orientation error
        z_current = T_current[0:3, 2]

        R_e = np.cross(z_current, z_goal)

        # Only constrain the x and y components of orientation
        orientation_error = R_e[0:2]

        # --------------------------------------------------
        # Reduced Jacobian (5 x 6)
        # --------------------------------------------------

        J[0:3, :] = J_full[0:3, :]
        J[3:5, :] = J_full[3:5, :]
    
        e = np.concatenate((p_e, orientation_error))
    
        # check size of error, if small enough, break
        e_len = np.linalg.norm(e)

        if e_len < 1e-3:
            break
    
        # now solve for xdot = J * qdot
        # x_dot = e
        theta_dot = np.linalg.pinv(J) @ e
    
        # update thetas
        thetas += step * theta_dot
        thetas[0] = np.clip(thetas[0], q1_min, q1_max)
    
    # normalize q2-q6
    thetas[1:] = (thetas[1:] + np.pi) % (2 * np.pi) - np.pi

    # clip q1
    thetas[0] = np.clip(thetas[0], -np.pi/2, np.pi/2)

    return thetas, J

# print("Jacobian:")
# np.pprint(J)
