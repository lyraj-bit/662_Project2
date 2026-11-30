import sympy as sp
import numpy as np

class UR5Kinematics:

    def __init__(self):

        # DH parameters: (a, d, alpha)
        self.dh_table = [
            (0, 0.089159, sp.pi / 2),
            (-0.425, 0, 0),
            (-0.39225, 0, 0),
            (0, 0.10915, sp.pi / 2),
            (0, 0.09465, -sp.pi / 2),
            (0, 0.0823, 0)
        ]

        self.q_symbols = sp.symbols('q1 q2 q3 q4 q5 q6')

        # Generate symbolic forward kinematics
        T = sp.eye(4)
        transforms = [T]

        for i, (a, d, alpha) in enumerate(self.dh_table):

            T_i = self.t_matrix(a, d, alpha, self.q_symbols[i])

            T = T * T_i
            transforms.append(T)

        self.T06_symbolic = sp.simplify(T)

        # Generate symbolic Jacobian
        J = sp.zeros(6, 6)

        tool_position = self.T06_symbolic[0:3, 3]

        for i in range(6):

            T_previous = transforms[i]

            z_axis = T_previous[0:3, 2]
            origin = T_previous[0:3, 3]

            linear = z_axis.cross(tool_position - origin)

            J[0:3, i] = linear
            J[3:6, i] = z_axis

        self.J_symbolic = sp.simplify(J)

        # Convert symbolic functions into numerical functions
        self.fk_function = sp.lambdify(
            [self.q_symbols],
            self.T06_symbolic,
            modules='numpy'
        )

        self.jacobian_function = sp.lambdify(
            [self.q_symbols],
            self.J_symbolic,
            modules='numpy'
        )

        # Joint limits (UR3e nominal limits)
        # Modify these if your simulation uses different limits.
        self.lower_limits = np.array([
            -2 * np.pi,
            -2 * np.pi,
            -2 * np.pi,
            -2 * np.pi,
            -2 * np.pi,
            -2 * np.pi
        ])

        self.upper_limits = np.array([
            2 * np.pi,
            2 * np.pi,
            2 * np.pi,
            2 * np.pi,
            2 * np.pi,
            2 * np.pi
        ])

    @staticmethod
    def t_matrix(a, d, alpha, angle):

        return sp.Matrix([
            [
                sp.cos(angle),
                -sp.sin(angle) * sp.cos(alpha),
                sp.sin(angle) * sp.sin(alpha),
                a * sp.cos(angle)
            ],
            [
                sp.sin(angle),
                sp.cos(angle) * sp.cos(alpha),
                -sp.cos(angle) * sp.sin(alpha),
                a * sp.sin(angle)
            ],
            [
                0,
                sp.sin(alpha),
                sp.cos(alpha),
                d
            ],
            [
                0, 0, 0, 1
            ]
        ])

    def forward_kinematics(self, q):

        q = np.asarray(q, dtype=float)

        T = np.array(
            self.fk_function(q),
            dtype=float
        )

        return T

    def jacobian(self, q):

        q = np.asarray(q, dtype=float)

        J = np.array(
            self.jacobian_function(q),
            dtype=float
        )

        return J

    @staticmethod
    def rotation_error(R_current, R_goal):

        x_current = R_current[:, 0]
        y_current = R_current[:, 1]
        z_current = R_current[:, 2]

        x_goal = R_goal[:, 0]
        y_goal = R_goal[:, 1]
        z_goal = R_goal[:, 2]

        return 0.5 * (
            np.cross(x_current, x_goal)
            + np.cross(y_current, y_goal)
            + np.cross(z_current, z_goal)
        )

    def inverse_kinematics(
        self,
        target_pose,
        initial_guess,
        max_iterations=150,
        position_tolerance=1e-4,
        orientation_tolerance=1e-3,
        damping=0.05,
        max_joint_step=0.10
    ):

        """
        Numerical inverse kinematics using damped least squares.

        Returns:
            q_solution
            success
            position_error
            orientation_error
        """

        target_pose = np.asarray(target_pose, dtype=float)
        q = np.asarray(initial_guess, dtype=float).copy()

        if target_pose.shape != (4, 4):
            raise ValueError("target_pose must be a 4x4 transformation matrix")

        if q.shape != (6,):
            raise ValueError("initial_guess must contain 6 joint angles")

        for _ in range(max_iterations):

            T_current = self.forward_kinematics(q)

            p_current = T_current[:3, 3]
            p_goal = target_pose[:3, 3]

            R_current = T_current[:3, :3]
            R_goal = target_pose[:3, :3]

            position_error = p_goal - p_current

            orientation_error = self.rotation_error(
                R_current,
                R_goal
            )

            e = np.concatenate([
                position_error,
                orientation_error
            ])

            position_error_norm = np.linalg.norm(position_error)
            orientation_error_norm = np.linalg.norm(orientation_error)

            if (
                position_error_norm < position_tolerance
                and orientation_error_norm < orientation_tolerance
            ):

                return q, True, position_error_norm, orientation_error_norm

            J = self.jacobian(q)

            # Damped least squares
            JJT = J @ J.T

            dq = J.T @ np.linalg.solve(
                JJT + (damping ** 2) * np.eye(6),
                e
            )

            # Limit individual joint increments
            dq = np.clip(
                dq,
                -max_joint_step,
                max_joint_step
            )

            q = q + dq

            # Enforce joint limits
            q = np.clip(
                q,
                self.lower_limits,
                self.upper_limits
            )

        # Final error evaluation
        T_final = self.forward_kinematics(q)

        final_position_error = np.linalg.norm(
            target_pose[:3, 3] - T_final[:3, 3]
        )

        final_orientation_error = np.linalg.norm(
            self.rotation_error(
                T_final[:3, :3],
                target_pose[:3, :3]
            )
        )

        success = (
            final_position_error < position_tolerance
            and final_orientation_error < orientation_tolerance
        )

        return (
            q,
            success,
            final_position_error,
            final_orientation_error
        )


if __name__ == '__main__':

    robot = UR5Kinematics()

    q_test = np.radians([
        35, -90, 90, 0, 45, 0
    ])

    T = robot.forward_kinematics(q_test)

    print("\nForward kinematics:")
    print(T)

    print("\nJacobian:")
    print(robot.jacobian(q_test))

    q_guess = np.zeros(6)

    q_solution, success, p_error, r_error = (
        robot.inverse_kinematics(
            T,
            q_guess
        )
    )

    print("\nIK solution:")
    print(np.degrees(q_solution))

    print("Success:", success)
    print("Position error:", p_error)
    print("Orientation error:", r_error)