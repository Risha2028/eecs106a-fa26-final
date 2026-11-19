"""Functions to help with Jacobian calculations."""

import numpy as np
from scipy.linalg import logm
from visual_servoing import kin_func_skeleton

def adjoint(g):
    """Calculate the adjoint matrix of a rigid transformation.

    Args:
        g: NumPy array with shape ``(4, 4)`` representing a
            transformation in SE(3).

    Returns:
        NumPy array with shape ``(6, 6)`` representing ``Ad_g``.
    """

    # TODO
    R = g[:3, :3]
    p = g[:3, 3]
    p_hat = kin_func_skeleton.R3_to_so3(p)

    Ad_g = np.zeros((6, 6))
    Ad_g[:3, :3] = R
    Ad_g[3:, 3:] = R
    Ad_g[:3, 3:] = p_hat @ R
    return Ad_g


def adjoint_inv(g):
    """Calculate the inverse adjoint matrix of a rigid transformation.

    Args:
        g: NumPy array with shape ``(4, 4)`` representing a
            transformation in SE(3).

    Returns:
        NumPy array with shape ``(6, 6)`` representing ``Ad_g^{-1}``.
    """

    # TODO
    R_T = g[:3, :3].T
    p = g[:3, 3]
    p_hat = kin_func_skeleton.R3_to_so3(p)

    Ad_g_inv = np.zeros((6, 6))
    Ad_g_inv[:3, :3] = R_T
    Ad_g_inv[3:, 3:] = R_T
    Ad_g_inv[:3, 3:] = -R_T @ p_hat
    return Ad_g_inv


def spatial_jacobian(twists, theta):
    """Calculate the spatial manipulator Jacobian.

    Args:
        twists: NumPy array with shape ``(6, N)`` whose columns are the
            spatial twists of the joints at the home configuration.
        theta: NumPy array with shape ``(N,)`` containing the joint values.

    Returns:
        NumPy array with shape ``(6, N)`` containing the spatial Jacobian at
        ``theta``.
    """

    # TODO
    J_spatial = np.zeros((6, len(theta)))
    g_prod = np.eye(4)
    for i in range(len(theta)):
        g_prod = g_prod @ kin_func_skeleton.twist_to_SE3(twists[:, i], theta[i])
        J_spatial[:, i] = adjoint(g_prod) @ twists[:, i]
    return J_spatial


def body_jacobian(twists, theta, g_st0):
    """Calculate the body manipulator Jacobian.

    Args:
        twists: NumPy array with shape ``(6, N)`` whose columns are the
            spatial twists of the joints at the home configuration.
        theta: NumPy array with shape ``(N,)`` containing the joint values.
        g_st0: NumPy array with shape ``(4, 4)`` containing the end-effector
            pose at the home configuration.

    Returns:
        NumPy array with shape ``(6, N)`` containing the body Jacobian at
        ``theta``.
    """

    # TODO
    J_spatial = spatial_jacobian(twists, theta)
    g_st = kin_func_skeleton.forward_kinematics(twists, theta) @ g_st0

    return adjoint_inv(g_st) @ J_spatial


def spatial_velocity(twists, theta, theta_dot):
    """Calculate the spatial end-effector velocity.

    Args:
        twists: NumPy array with shape ``(6, N)`` whose columns are the
            spatial twists of the joints at the home configuration.
        theta: NumPy array with shape ``(N,)`` containing the joint values.
        theta_dot: NumPy array with shape ``(N,)`` containing the joint
            velocities.

    Returns:
        NumPy array with shape ``(6,)`` containing the spatial velocity.
    """

    # TODO
    return spatial_jacobian(twists, theta) @ theta_dot


def body_velocity(twists, theta, theta_dot, g_st0):
    """Calculate the body end-effector velocity.

    Args:
        twists: NumPy array with shape ``(6, N)`` whose columns are the
            spatial twists of the joints at the home configuration.
        theta: NumPy array with shape ``(N,)`` containing the joint values.
        theta_dot: NumPy array with shape ``(N,)`` containing the joint
            velocities.
        g_st0: NumPy array with shape ``(4, 4)`` containing the end-effector
            pose at the home configuration.

    Returns:
        NumPy array with shape ``(6,)`` containing the body velocity.
    """

    # TODO
    return body_jacobian(twists, theta, g_st0) @ theta_dot


def spatial_configuration_error(pose, desired_pose):
    """Calculate the spatial-frame transformation error.

    Args:
        pose: NumPy array with shape ``(4, 4)`` for the current SE(3) pose.
        desired_pose: NumPy array with shape ``(4, 4)`` for the desired
            SE(3) pose, expressed in the same reference frame.

    Returns:
        NumPy array with shape ``(4, 4)`` containing our error.
    """

    # TODO
    return desired_pose @ np.linalg.inv(pose)


def spatial_error_twist(error):
    """Convert a transformation error into an exponential-coordinate vector.

    Args:
        error: NumPy array with shape ``(4, 4)`` in SE(3), returned by
            ``spatial_configuration_error``. Assume its rotation angle is less than pi.

    Returns:
        NumPy array with shape ``(6,)`` containing ``log(error)^vee``.

    Use ``scipy.linalg.logm`` for the matrix logarithm.
    """

    # TODO
    return kin_func_skeleton.se3_to_twist(logm(error))


def jacobian_inverse_kinematics(
    twists, theta, g_st0, desired_pose, step_size=0.2,
    max_iterations=200, tolerance=1e-6,
):
    """Solve inverse kinematics using spatial errors and forward-Euler updates.

    Args:
        twists: NumPy array with shape ``(6, N)`` containing the joint twists
            at the home configuration.
        theta: NumPy array with shape ``(N,)`` containing the initial joint values.
        g_st0: NumPy array with shape ``(4, 4)`` containing the home tool pose.
        desired_pose: NumPy array with shape ``(4, 4)`` containing the target
            tool pose in the same reference frame.
        step_size: Nonnegative scalar multiplier for each joint update.
        max_iterations: Nonnegative integer limiting the number of updates.
        tolerance: Positive scalar threshold for the norm of the spatial
            error twist. Assume relative rotation angles are less than pi.

    Returns:
        ``(theta, history)``, where theta is a NumPy array with shape ``(N,)``
        and history has shape ``(M, N)``. Include the initial joint values
        and every update, so ``1 <= M <= max_iterations + 1`` and
        ``theta == history[-1]``. Return the latest values even if the target
        is not reached.
    """

    # TODO
    theta = np.array(theta, dtype=float, copy=True)
    theta_history = [theta.copy()]

    for _ in range(max_iterations):
        g = kin_func_skeleton.forward_kinematics(twists, theta) @ g_st0
        g_E = spatial_configuration_error(g, desired_pose)
        xi_e = spatial_error_twist(g_E)

        if np.linalg.norm(xi_e) <= tolerance:
            break

        J_s = spatial_jacobian(twists, theta)
        theta = theta + step_size * (np.linalg.pinv(J_s) @ xi_e)
        theta_history.append(theta.copy())

    return theta, np.array(theta_history)