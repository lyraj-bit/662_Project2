import sympy as sp
import numpy as np

# varables for joint angles
q1, q2, q3, q4, q5, q6 = sp.symbols('q1 q2 q3 q4 q5 q6')
q = [q1, q2, q3, q4, q5, q6]

# establish DH table
dh_table = [
    (0, 0.089159, sp.pi/2),
    (-0.425, 0, 0),
    (-0.39225, 0, 0),
    (0, 0.10915, sp.pi/2),
    (0, 0.09465, -sp.pi/2),
    (0, 0.0823, 0)
]

# set matrix from frame 6 to endpoint of tool
T6tool = np.Matrix([[1, 0, 0, 0], 
                    [0, 1, 0, -0.06],
                    [0, 0, 1, 0.133],
                    [0, 0, 0, 1]])

# funtion for transformation matrix for each joint
def tMatrix(a, d, alpha, angle):
    return sp.Matrix([
        [sp.cos(angle), -sp.sin(angle) * sp.cos(alpha),  sp.sin(angle) * sp.sin(alpha), a * sp.cos(angle)],
        [sp.sin(angle),  sp.cos(angle) * sp.cos(alpha), -sp.cos(angle) * sp.sin(alpha), a * sp.sin(angle)],
        [0, sp.sin(alpha), sp.cos(alpha), d],
        [0, 0, 0, 1]])

def fk(q):

    T = np.eye(4)

    for i in range(6):

        a, d, alpha = dh_table[i]

        T = T @ tMatrix(a, d, alpha, q[i])

        T = T @ T6tool

    return T

def ik(q, target, max_iter=200, step=0.1):

    # transfer matrix between each joint
    T01 = tMatrix(dh_table[0][0], dh_table[0][1], dh_table[0][2], q[1])
    T12 = tMatrix(dh_table[1][0], dh_table[1][1], dh_table[1][2], q[2])
    T23 = tMatrix(dh_table[2][0], dh_table[2][1], dh_table[2][2], q[3])
    T34 = tMatrix(dh_table[3][0], dh_table[3][1], dh_table[3][2], q[4])
    T45 = tMatrix(dh_table[4][0], dh_table[4][1], dh_table[4][2], q[5])
    T56 = tMatrix(dh_table[5][0], dh_table[5][1], dh_table[5][2], q[6])

# transformation matrix from base to end effector
    T02 = sp.simplify(T01 * T12)
    T03 = sp.simplify(T02 * T23)
    T04 = sp.simplify(T03 * T34)
    T05 = sp.simplify(T04 * T45)
    T06 = sp.simplify(T05 * T56)

    T0tool = sp.simplify(T06 * T6tool)

    print("final transformation matrix T0tool:")
    sp.pprint(T0tool.evalf(5))
    
    tool_position = T0tool[0:2, 3] 
    tool_R_matrix = T0tool[0:2, 0:2]
    
    T00 = sp.diag(1, 1, 1, 1) 
    previous = [T00, T01, T02, T03, T04, T05]
    
    # find the jacobian
    J = sp.zeros(6, 6)
    for i in range(6):
        z = previous[i][0:3, 2]
        O = previous[i][0:3, 3]
        v = z.cross(tool_position - O)
        J[0:3, i] = v
        J[3:6, i] = z 
    J = sp.simplify(J)
    
    # inverse kin to solve for joint angles
    f_np = sp.lambdify([q], T0tool, 'numpy')
    J_np = sp.lambdify([q], J, 'numpy')
    
    # target pose in joint angles
    x_targ, y_targ, z_targ = target
    T_goal = np.array([[1, 0, 0, x_targ], 
                        [0, -1, 0, y_targ],
                        [0, 0, -1, z_targ],
                        [0, 0, 0, 1]])    
    # guess angles to start, and minimize error off of
    guess_thetas = [0, 0, 0, 0, 0, 0]  # in degrees
    thetas = np.radians(guess_thetas)
    
    # loop to solve for joint angles using xdot = J * qdot
    for i in range(max_iter):
        T_current = np.array(f_np(thetas), dtype=float)
    
        p_goal = T_goal[0:3, 3]
        p_current = T_current[0:3, 3]
        p_e = p_goal - p_current
    
        x_current = T_current[0:3, 0]
        x_goal = T_goal[0:3, 0]
    
        y_current = T_current[0:3, 1]
        y_goal = T_goal[0:3, 1]
    
        z_current = T_current[0:3, 2]
        z_goal = T_goal[0:3, 2]
    
        R_e = 0.5 * (np.cross(x_current, x_goal) + np.cross(y_current, y_goal) + np.cross(z_current, z_goal))
    
        e = np.array([p_e[0], p_e[1], p_e[2], R_e[0], R_e[1], R_e[2]])
    
        # check size of error, if small enough, break
        e_len = np.sqrt(np.sum(e**2))
        if e_len < 1e-3:
            break
    
        # now solve for xdot = J * qdot
        x_dot = e
        J_current = np.array(J_np(thetas), dtype=float)
        q_dot = np.linalg.pinv(J_current) @ x_dot
    
        # update thetas
        thetas = thetas + step* q_dot

    return thetas

# print("Jacobian:")
# sp.pprint(J.evalf(5))
