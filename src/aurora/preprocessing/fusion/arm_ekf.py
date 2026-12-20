# Jonas Gerne, Majd
"""Kinematic EKF for shoulder position and two unit segment directions."""

import numpy as np


class ArmEKF:
    def __init__(
        self,
        lengths,
        points,
        *,
        camera_noise_m,
        shoulder_walk,
        direction_walk,
        anchor_shoulder=True,
    ):
        self.lengths = np.asarray(lengths)
        self.anchor_shoulder = anchor_shoulder
        segments = np.diff(points, axis=0)
        segments /= np.linalg.norm(segments, axis=1, keepdims=True)
        self.state = np.concatenate((points[0], segments.ravel()))
        self.covariance = np.diag(np.repeat([camera_noise_m**2, 0.1**2, 0.1**2], 3))
        self.noise = np.eye(9) * camera_noise_m**2
        self.process_variance = np.repeat(
            [shoulder_walk**2, direction_walk**2, direction_walk**2], 3
        )
        if anchor_shoulder:
            self.covariance[:3, :3] = 0.0
            self.process_variance[:3] = 0.0
        self.identity = np.eye(9)
        self.normalize()

    @staticmethod
    def direction_jacobian(vector):
        length = np.linalg.norm(vector)
        direction = vector / length
        return direction, (np.eye(3) - np.outer(direction, direction)) / length

    def normalize(self):
        jacobian = self.identity.copy()
        for segment in (slice(3, 6), slice(6, 9)):
            self.state[segment], jacobian[segment, segment] = self.direction_jacobian(
                self.state[segment]
            )
        self.covariance = jacobian @ self.covariance @ jacobian.T

    def advance_time(self, dt):
        self.covariance += np.diag(self.process_variance * dt)

    def predict_rotation(self, index, rotation):
        segment = slice(3 + 3 * index, 6 + 3 * index)
        transition = self.identity.copy()
        transition[segment, segment] = rotation.as_matrix()
        self.state[segment] = rotation.apply(self.state[segment])
        self.covariance = transition @ self.covariance @ transition.T

    def measurement(self):
        """Return predicted camera joint positions and their local Jacobian."""
        shoulder = self.state[:3]
        upper, d_upper = self.direction_jacobian(self.state[3:6])
        forearm, d_forearm = self.direction_jacobian(self.state[6:9])
        elbow = shoulder + self.lengths[0] * upper
        wrist = elbow + self.lengths[1] * forearm
        jacobian = np.zeros((9, 9))
        jacobian[:, :3] = np.tile(np.eye(3), (3, 1))
        jacobian[3:6, 3:6] = jacobian[6:9, 3:6] = self.lengths[0] * d_upper
        jacobian[6:9, 6:9] = self.lengths[1] * d_forearm
        return np.vstack((shoulder, elbow, wrist)), jacobian

    def correct(self, points):
        if self.anchor_shoulder:
            self.state[:3] = points[0]
        prediction, jacobian = self.measurement()
        cross = self.covariance @ jacobian.T
        innovation = jacobian @ cross + self.noise
        gain = np.linalg.solve(innovation, cross.T).T
        self.state += gain @ (points - prediction).ravel()
        residual = self.identity - gain @ jacobian
        self.covariance = residual @ self.covariance @ residual.T + gain @ self.noise @ gain.T
        self.normalize()
