# Oscar Ågren (LIMB HT25), Antonia Sofia Juric, Majd
"""Position corrections from HT25 and Antonia's offline replay, using recorded dt only."""

import numpy as np


def _normalize_quaternion(q: np.ndarray) -> np.ndarray:
    """Normalize quaternion to unit length."""
    norm = np.linalg.norm(q)
    if norm > 1e-8:
        return q / norm
    return np.array([1.0, 0.0, 0.0, 0.0])


def _integrate_quaternion(q: np.ndarray, omega: np.ndarray, dt: float) -> np.ndarray:
    """Integrate quaternion using angular velocity."""
    omega_quat = np.array([0.0, omega[0], omega[1], omega[2]])
    q_dot = 0.5 * _quaternion_multiply(q, omega_quat)
    q_new = q + q_dot * dt
    return _normalize_quaternion(q_new)


def _quaternion_multiply(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    """Multiply two quaternions: q1 ⊗ q2"""
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ]
    )


def _rotate_vector_by_quaternion(v: np.ndarray, q: np.ndarray) -> np.ndarray:
    """Rotate a vector by a quaternion: v' = q ⊗ [0, v] ⊗ q*"""
    v_quat = np.array([0.0, v[0], v[1], v[2]])
    q_conj = np.array([q[0], -q[1], -q[2], -q[3]])
    temp = _quaternion_multiply(q, v_quat)
    result = _quaternion_multiply(temp, q_conj)
    return result[1:]


class InertialState:
    """Common prediction for position (mm), velocity (mm/s), quaternion (wxyz) and gyro."""

    state_dim = 13

    def __init__(self, position, orientation):
        self.x = np.zeros(self.state_dim)
        self.x[:3] = position
        self.x[6:10] = (
            _normalize_quaternion(orientation) if orientation is not None else [1, 0, 0, 0]
        )

    def predict(self, gyro, acceleration, dt):
        # Keep the original normalization steps for the finite-difference Jacobian.
        q = _normalize_quaternion(_integrate_quaternion(self.x[6:10], gyro, dt))
        world = (_rotate_vector_by_quaternion(acceleration, q) - [0, 0, 9.81]) * 1000
        self.x[3:6] += world * dt
        self.x[:3] += self.x[3:6] * dt
        self.x[6:10] = q
        self.x[10:13] = gyro
        return world


class ComplementaryFilter(InertialState):
    def correct(self, position):
        weight = 0.95
        self.x[:3] = weight * self.x[:3] + (1 - weight) * position
        self.x[3:6] = weight * self.x[3:6] + (1 - weight) * (position - self.x[:3]) * 0.1


class ExtendedKalmanFilter(InertialState):
    def __init__(self, position, orientation):
        super().__init__(position, orientation)
        self.P = np.diag(np.repeat([100.0, 500.0, 10.0], [3, 3, 7]))
        self.Q = np.diag(np.repeat([1.0, 10.0, 0.01, 0.1], [3, 3, 4, 3]))
        self.R = np.eye(3) * 25
        self.H = np.eye(3, self.state_dim)

    def predict(self, gyro, acceleration, dt):
        world = super().predict(gyro, acceleration, dt)
        transition = self._compute_state_jacobian(dt, self.x[6:10], gyro, world)
        self.P = transition @ self.P @ transition.T + self.Q * dt
        self.P = (self.P + self.P.T) / 2
        return world

    def correct(self, position):
        innovation_covariance = self.H @ self.P @ self.H.T + self.R
        gain = self.P @ self.H.T @ np.linalg.inv(innovation_covariance)
        self.x += gain @ (position - self.x[:3])
        self.x[6:10] = _normalize_quaternion(self.x[6:10])
        residual = np.eye(self.state_dim) - gain @ self.H
        self.P = residual @ self.P @ residual.T + gain @ self.R @ gain.T
        self.P = (self.P + self.P.T) / 2

    def _compute_state_jacobian(
        self, dt: float, q: np.ndarray, w: np.ndarray, accel: np.ndarray
    ) -> np.ndarray:
        """
        Compute Jacobian of state transition function.

        Linearizes: x_{k+1} = f(x_k, u_k)
        Returns: F = ∂f/∂x
        """
        F = np.eye(self.state_dim)

        # Position depends on velocity
        F[0:3, 3:6] = np.eye(3) * dt

        # Velocity depends on orientation (through rotated acceleration)
        # ∂(R(q)*a)/∂q is complex, use small angle approximation
        F[3:6, 6:10] = self._accel_rotation_jacobian(q, accel) * dt

        # Orientation depends on angular velocity
        # ∂(q + 0.5*q⊗[0,w]*dt)/∂q
        F[6:10, 6:10] = np.eye(4) + 0.5 * self._quaternion_omega_matrix(w) * dt
        F[6:10, 10:13] = 0.5 * self._quaternion_derivative_matrix(q) * dt

        return F

    def _accel_rotation_jacobian(self, q: np.ndarray, accel: np.ndarray) -> np.ndarray:
        """
        Jacobian of rotated acceleration w.r.t. quaternion.
        Simplified approximation for numerical stability.
        """
        # Use finite differences for numerical Jacobian
        epsilon = 1e-6
        J = np.zeros((3, 4))

        for i in range(4):
            q_plus = q.copy()
            q_plus[i] += epsilon
            q_plus = _normalize_quaternion(q_plus)

            q_minus = q.copy()
            q_minus[i] -= epsilon
            q_minus = _normalize_quaternion(q_minus)

            accel_plus = _rotate_vector_by_quaternion(accel / 1000.0, q_plus) * 1000.0
            accel_minus = _rotate_vector_by_quaternion(accel / 1000.0, q_minus) * 1000.0

            J[:, i] = (accel_plus - accel_minus) / (2 * epsilon)

        return J

    def _quaternion_omega_matrix(self, w: np.ndarray) -> np.ndarray:
        """
        Omega matrix for quaternion derivative: q_dot = 0.5 * Omega(w) * q
        """
        wx, wy, wz = w
        return np.array([[0, -wx, -wy, -wz], [wx, 0, wz, -wy], [wy, -wz, 0, wx], [wz, wy, -wx, 0]])

    def _quaternion_derivative_matrix(self, q: np.ndarray) -> np.ndarray:
        """
        Matrix for quaternion derivative w.r.t. angular velocity.
        """
        qw, qx, qy, qz = q
        return np.array([[-qx, -qy, -qz], [qw, -qz, qy], [qz, qw, -qx], [-qy, qx, qw]])
