"""UR5 kinematics and a pen-down resolved-rate controller. Pure numpy, no ROS.

Everything is expressed in the DH `base` frame (z up if the robot is mounted upright).
Note that ROS's `base_link` is this frame rotated 180 deg about z.
"""

import numpy as np

# UR5 standard DH parameters (joint 1 first). Verify these against your URDF!
D = [0.089159, 0.0, 0.0, 0.10915, 0.09465, 0.0823]
A = [0.0, -0.425, -0.39225, 0.0, 0.0, 0.0]
ALPHA = [np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0]

# Start pose: forearm level, tool pointing straight down (same idea as the course example).
HOME = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])

DOWN = np.array([0.0, 0.0, -1.0])   # desired direction of the tool z axis


def _dh(q, d, a, al):
    ct, st, ca, sa = np.cos(q), np.sin(q), np.cos(al), np.sin(al)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d],
                     [0, 0, 0, 1]])


def fk_chain(q, tool_length=0.0):
    """Frames [base, after joint 1, ..., after joint 6 (+ tool offset along tool z)]."""
    frames = [np.eye(4)]
    T = np.eye(4)
    for qi, d, a, al in zip(q, D, A, ALPHA):
        T = T @ _dh(qi, d, a, al)
        frames.append(T)
    if tool_length:
        Tt = np.eye(4)
        Tt[2, 3] = tool_length
        frames[-1] = frames[-1] @ Tt
    return frames


def fk(q, tool_length=0.0):
    """4x4 pose of the tool (tool0, or the pen tip if tool_length > 0) in base."""
    return fk_chain(q, tool_length)[-1]


def jacobian(q, tool_length=0.0):
    """Geometric Jacobian (6x6): [v; w] (in base frame) = J @ qdot."""
    fr = fk_chain(q, tool_length)
    p = fr[-1][:3, 3]
    J = np.zeros((6, 6))
    for i in range(6):
        z, o = fr[i][:3, 2], fr[i][:3, 3]
        J[:3, i] = np.cross(z, p - o)
        J[3:, i] = z
    return J


class PenDownController:
    """Closed-loop resolved-rate control: key velocity -> joint positions.

    Holds the tool z axis pointing down (roll = pitch = 0). Yaw rate is commanded to 0.
    Call step(v_cmd, dt) every tick; it returns the new joint command q.
    """

    def __init__(self, q0, tool_length=0.0, kp=5.0, ko=5.0, lam_max=0.05, eps=0.03,
                 qdot_max=1.0, max_pos_err=0.02, accel=0.5, q_limit=2 * np.pi):
        self.q = np.array(q0, dtype=float)
        self.L = tool_length
        self.kp, self.ko = kp, ko
        self.lam_max, self.eps = lam_max, eps
        self.qdot_max = qdot_max
        self.max_pos_err = max_pos_err
        self.accel = accel
        self.q_limit = q_limit
        self.p_target = fk(self.q, self.L)[:3, 3].copy()
        self.v = np.zeros(3)                      # filtered (accel-limited) velocity
        self.lo = np.full(3, -np.inf)
        self.hi = np.full(3, np.inf)

    def set_bounds(self, lo, hi):
        self.lo, self.hi = np.asarray(lo, float), np.asarray(hi, float)

    def step(self, v_cmd, dt):
        v_cmd = np.asarray(v_cmd, dtype=float)

        # 1. acceleration limit on the commanded velocity (no jerk on key press/release)
        dv = v_cmd - self.v
        n, max_dv = np.linalg.norm(dv), self.accel * dt
        self.v = v_cmd.copy() if n <= max_dv else self.v + dv * (max_dv / n)

        # 2. integrate into the Cartesian target and keep it inside the workspace box
        self.p_target = np.clip(self.p_target + self.v * dt, self.lo, self.hi)

        # 3. errors (measured from our own commanded q, not from /joint_states)
        T = fk(self.q, self.L)
        p, z_tool = T[:3, 3], T[:3, 2]
        e_p = self.p_target - p
        norm = np.linalg.norm(e_p)
        if norm > self.max_pos_err:               # anti-windup: target can't run away
            e_p *= self.max_pos_err / norm
            self.p_target = p + e_p
        e_o = np.cross(z_tool, DOWN)              # rotation that turns tool z toward -z

        twist = np.hstack([self.v + self.kp * e_p,    # feedforward + feedback
                           self.ko * e_o[0], self.ko * e_o[1],
                           0.0])                      # yaw rate = 0

        # 4. damped least squares with adaptive damping
        J = jacobian(self.q, self.L)
        s_min = np.linalg.svd(J, compute_uv=False)[-1]
        lam2 = 0.0 if s_min >= self.eps else (1 - (s_min / self.eps) ** 2) * self.lam_max ** 2
        qdot = J.T @ np.linalg.solve(J @ J.T + (lam2 + 1e-9) * np.eye(6), twist)

        # 5. speed limit (scale the whole vector so the direction is preserved)
        peak = np.max(np.abs(qdot))
        if peak > self.qdot_max:
            qdot *= self.qdot_max / peak

        # 6. integrate, clamp to joint limits
        q_new = np.clip(self.q + qdot * dt, -self.q_limit, self.q_limit)
        at_limit = bool(np.any(q_new != self.q + qdot * dt))
        self.q = q_new

        tilt = np.arccos(np.clip(-fk(self.q, self.L)[2, 2], -1, 1))
        return self.q, dict(s_min=s_min, tilt=tilt, pos_err=norm, at_limit=at_limit)