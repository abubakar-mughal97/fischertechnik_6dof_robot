import numpy as np


# ---------------------- FK and Jacobian ----------------------
def dh_transform(theta, alpha, a, d):
    c = np.cos(theta)
    s = np.sin(theta)
    ca = np.cos(alpha)
    sa = np.sin(alpha)
    return np.array(
        [
            [c, -s * ca, s * sa, a * c],
            [s, c * ca, -c * sa, a * s],
            [0, sa, ca, d],
            [0, 0, 0, 1],
        ]
    )


ALPHAS = np.array([np.pi / 2, 0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, 0.0])
A = np.array([0.0, 150.0, 0.0, 0.0, 0.0, 0.0])
D = np.array([67.5, 0.0, 0.0, 140.0, 0.0, 100.5])
THETA_OFFSETS = np.array([np.pi, np.pi / 2, 0.0, 0.0, 0.0, 0.0])


def fk_transforms(q):
    """Return cumulative transforms T0_0 .. T0_6 for joint vector q"""
    Ts = [np.eye(4)]
    for i in range(6):
        theta = q[i] + THETA_OFFSETS[i]
        T = dh_transform(theta, ALPHAS[i], A[i], D[i])
        Ts.append(Ts[-1] @ T)
    return Ts


def jacobian(q):
    """Analytic geometric Jacobian 6x6 for revolute joints"""
    Ts = fk_transforms(q)
    o_n = Ts[-1][:3, 3]
    J = np.zeros((6, 6))
    for i in range(6):
        T_i = Ts[i]
        o_i = T_i[:3, 3]
        z_i = T_i[:3, 2]
        Jv = np.cross(z_i, o_n - o_i)
        Jw = z_i
        J[0:3, i] = Jv
        J[3:6, i] = Jw
    return J


# ---------------------- Pose error ----------------------
def pose_error(T_current, T_desired):
    """Compute 6x1 pose error [linear; angular]"""
    # Linear error
    e_pos = T_desired[:3, 3] - T_current[:3, 3]

    # Angular error using small-angle approximation
    R_err = T_desired[:3, :3] @ T_current[:3, :3].T
    e_rot = 0.5 * np.array(
        [
            R_err[2, 1] - R_err[1, 2],
            R_err[0, 2] - R_err[2, 0],
            R_err[1, 0] - R_err[0, 1],
        ]
    )
    return np.hstack([e_pos, e_rot])


# ---------------------- Pseudoinverse IK solver ----------------------
def ik_pseudoinverse(
    fk_fn,
    jacobian_fn,
    q_init,
    T_desired,
    pos_tol=1.0,
    rot_tol=1e-1,
    max_iters=1000,
    alpha=0.01,
    damping=1e-2,
):
    """
    Simple 6-DOF Jacobian pseudoinverse IK solver
    """
    q = q_init.copy()
    for i in range(max_iters):
        T_current = fk_fn(q)[-1]
        e = pose_error(T_current, T_desired)
        pos_err = np.linalg.norm(e[:3])
        rot_err = np.linalg.norm(e[3:])
        if pos_err < pos_tol and rot_err < rot_tol:
            print(f"Converged in {i} iterations")
            return q, True
        # Jacobian
        J = jacobian_fn(q)
        # Damped pseudoinverse
        lambda2 = damping**2
        J_pinv = J.T @ np.linalg.inv(J @ J.T + lambda2 * np.eye(6))
        dq = alpha * (J_pinv @ e)
        q += dq
    print("Did not converge within max iterations")
    return q, False


# ---------------------- Example usage ----------------------
if __name__ == "__main__":
    # 1️⃣ Initial guess for joint angles (radians)
    q_init = np.radians([45.26, 97.91, -118.70, 0, 63.66, 18.33])  # home position, or any guess

    # 2️⃣ Desired end-effector pose (manual input)
    T_desired = np.eye(4)  # start with 4x4 identity

    # Set desired position (x, y, z in mm)
    T_desired[:3, 3] = [210, 165, -15]  # <-- manually enter your target position

    # Set desired orientation (3x3 rotation matrix)
    # Example: rotate 90 deg about X-axis
    T_desired[:3, :3] = np.array(
        [[1, 0, 0], [0, -1, 0], [0, 0, -1]]
    )  # <-- manually enter your rotation matrix

    # 3️⃣ Solve IK
    q_sol, success = ik_pseudoinverse(fk_transforms, jacobian, q_init, T_desired)

    # 4️⃣ Print results
    print("\nSuccess:", success)
    # print("IK solution (radians):", q_sol)
    print("IK solution (degrees):", np.degrees(q_sol))

    T_final = fk_transforms(q_sol)[-1]
    print("Final position:", T_final[:3, 3])
    print("Final orientation:\n", T_final[:3, :3])
