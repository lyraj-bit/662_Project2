import sympy as sp
import numpy as np

# varables for joint angles
q1, q2, q3, q4, q5, q6 = sp.symbols('q1 q2 q3 q4 q5 q6')
q = [q1, q2, q3, q4, q5, q6]

# establish DH table (a, d, alpha, theta)
dh_table = [
    (0, 0.09982, sp.pi/2, 0),
    (-0.4316, 0, 0, -sp.pi/2),
    (-0.3918, 0, 0, 0),
    (0, 0.11432, sp.pi/2, -sp.pi/2),
    (0, 0.09577, -sp.pi/2, 0),
    (0, 0.04852, 0, 0)
]

T6tool = sp.Matrix([[1, 0, 0, 0], 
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

# transfer matrix between each joint
def fk_np(thetas):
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

# symbolic matrices for each joint
T01 = tMatrix(dh_table[0][0], dh_table[0][1], dh_table[0][2], dh_table[0][3] + q1)
T12 = tMatrix(dh_table[1][0], dh_table[1][1], dh_table[1][2], dh_table[1][3] + q2)
T23 = tMatrix(dh_table[2][0], dh_table[2][1], dh_table[2][2], dh_table[2][3] + q3)
T34 = tMatrix(dh_table[3][0], dh_table[3][1], dh_table[3][2], dh_table[3][3] + q4)
T45 = tMatrix(dh_table[4][0], dh_table[4][1], dh_table[4][2], dh_table[4][3] + q5)
T56 = tMatrix(dh_table[5][0], dh_table[5][1], dh_table[5][2], dh_table[5][3] + q6)

# transformation matrix from base to end effector
T02 = sp.simplify(T01 * T12)
T03 = sp.simplify(T02 * T23)
T04 = sp.simplify(T03 * T34)
T05 = sp.simplify(T04 * T45)
T06 = sp.simplify(T05 * T56)

T0tool = sp.simplify(T06 * T6tool)

# print symbolic transformation matrix
print("final transformation matrix T0tool:")
sp.pprint(T0tool.evalf(5))


# geometric symbolic Jacobian
tool_position = T0tool[0:3, 3]

prev_T = [sp.eye(4), T01, T02, T03, T04, T05]

J = sp.zeros(6, 6)

for i in range(6):
    z = prev_T[i][0:3, 2]
    O = prev_T[i][0:3, 3]

    J[0:3, i] = z.cross(tool_position - O)  # linear velocity part
    J[3:6, i] = z                           # angular velocity part

J = sp.simplify(J)

# print symbolic Jacobian
print("Symbolic Jacobian:")
sp.pprint(J.evalf(5))


# CHANGED: target is now a full 4x4 goal pose, and guess_deg is the starting guess
def ik(T0tool, q, target, max_iter=200, step=0.1, guess_deg=[0, 0, 0, 0, 0, 0]):
    tool_position = T0tool[0:3, 3] # WANT ORIENTATION AS WELL
    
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
    
    # CHANGED: goal is the pose passed in (a reachable pose, orientation included)
    T_goal = np.array(target, dtype=float)

    # CHANGED: start guess comes from the argument
    guess_thetas = guess_deg  # in degrees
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
        if e_len < 1e-6:   # CHANGED: 1e-3 -> 1e-6
            break
    
        # now solve for xdot = J * qdot
        x_dot = e
        J_current = np.array(J_np(thetas), dtype=float)
        q_dot = np.linalg.pinv(J_current) @ x_dot
    
        # update thetas
        thetas = thetas + step* q_dot
        thetas = (thetas + np.pi) % (2*np.pi) - np.pi

    return thetas, J


# fk validation
angles_deg = [0, -45, 75, -30, -60, 0]
expected   = [-0.04791, -0.2051, 0.9001]
tol        = 2e-3          # 2 mm

result = fk_np(np.radians(angles_deg))
T = np.array(result[2], dtype=float)
p = T[0:3, 3]
err = p - np.array(expected)

print("angles (deg) :", angles_deg)
print("FK position  :", np.round(p, 5), "m")
print("expected     :", expected, "m")
print("\nFinal transformation matrix T0tool:")
print(T, "\n")


# ik validation
q_true_deg = [0, -45, 75, -30, -60, 0]
T_goal = np.array(fk_np(np.radians(q_true_deg))[2], dtype=float)

ik_sol = ik(T0tool, q, T_goal, max_iter=200, step=0.1, guess_deg=[5, -50, 80, -25, -55, 5])
print("IK Solution (degrees):", np.degrees(ik_sol[0]))
print("true angles (degrees):", q_true_deg)

T_check = np.array(fk_np(ik_sol[0])[2], dtype=float)
print("IK position error    :", np.linalg.norm(T_check[0:3, 3] - T_goal[0:3, 3]), "m")




