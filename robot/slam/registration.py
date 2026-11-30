"""Register LiDAR to retained scans in the learned frame, using NumPy only.

Only observed scan points and encoder motion enter this module. Reference
keyframes stay fixed, so repeated observations align to the same surfaces
instead of repeatedly drifting relative to the preceding scan.
"""
from dataclasses import dataclass
import math
import numpy as np
from robot import config as cfg
from robot.interfaces import Pose, wrap_angle


@dataclass
class Alignment:
    pose: Pose
    accepted: bool
    rmse: float
    inlier_ratio: float
    covariance: np.ndarray


def rotation(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def scan_surface(scan):
    angles = np.asarray(scan.angles)[::cfg.REG_BEAM_STEP] + cfg.LIDAR_YAW_RAD
    ranges = np.asarray(scan.ranges)[::cfg.REG_BEAM_STEP]
    valid = np.isfinite(ranges) & np.isfinite(angles)
    valid &= (ranges >= scan.min_range) & (ranges < scan.max_range)
    ranges = np.where(valid, ranges, 0.)
    points = np.column_stack((ranges * np.cos(angles) + cfg.LIDAR_OFFSET_X_M,
                              ranges * np.sin(angles) + cfg.LIDAR_OFFSET_Y_M))
    # Normals only span adjacent finite returns, never a doorway or occlusion.
    neighbours = valid & np.roll(valid, 1) & np.roll(valid, -1)
    previous, following = np.roll(points, 1, axis=0), np.roll(points, -1, axis=0)
    with np.errstate(invalid="ignore"):
        neighbours &= np.linalg.norm(points - previous, axis=1) < cfg.REG_NEIGHBOUR_GAP_M
        neighbours &= np.linalg.norm(points - following, axis=1) < cfg.REG_NEIGHBOUR_GAP_M
        tangent = following - previous
    normals = np.column_stack((-tangent[:, 1], tangent[:, 0]))
    length = np.linalg.norm(normals, axis=1)
    neighbours &= length > np.finfo(float).eps
    normals[neighbours] /= length[neighbours, None]
    return points[valid], points[neighbours], normals[neighbours]


class ScanRegistration:
    def __init__(self):
        self.pose = Pose(cfg.CHARGER_X, cfg.CHARGER_Y, 0.)
        self.keyframes = []  # pose, world points, world normals from accepted scans
        self.initialised = False

    def predict(self, odom):
        heading = self.pose.theta + odom.rotation / 2
        self.pose = Pose(self.pose.x + odom.forward * math.cos(heading),
                         self.pose.y + odom.forward * math.sin(heading),
                         wrap_angle(self.pose.theta + odom.rotation))

    def _remember(self, pose, points, normals):
        if len(points) < cfg.REG_MIN_POINTS:
            return
        if self.keyframes:
            last = self.keyframes[-1][0]
            if (pose.distance_to(last.x, last.y) < cfg.REG_KEYFRAME_DISTANCE_M
                    and abs(wrap_angle(pose.theta - last.theta)) < cfg.REG_KEYFRAME_ANGLE_RAD):
                return
        rot = rotation(pose.theta)
        self.keyframes.append((pose, points @ rot.T + [pose.x, pose.y], normals @ rot.T))

    def align(self, scan):
        points, surface, normals = scan_surface(scan)
        floor = np.diag([cfg.REG_POSITION_STD_FLOOR_M ** 2] * 2
                        + [cfg.REG_HEADING_STD_FLOOR_RAD ** 2])
        predicted = self.pose
        if not self.initialised or (not self.keyframes and len(surface) >= cfg.REG_MIN_POINTS):
            self.initialised = True
            self._remember(predicted, surface, normals)
            return Alignment(predicted, True, 0., 1., floor)
        if len(points) < cfg.REG_MIN_POINTS or not self.keyframes:
            return Alignment(predicted, False, math.inf, 0., floor)
        nearest_frames = sorted(self.keyframes, key=lambda frame:
                                predicted.distance_to(frame[0].x, frame[0].y))
        frames = [frame for frame in nearest_frames[:cfg.REG_REFERENCE_FRAMES]
                  if predicted.distance_to(frame[0].x, frame[0].y) < cfg.REG_REFERENCE_RADIUS_M]
        if not frames:
            return Alignment(predicted, False, math.inf, 0., floor)
        reference = np.concatenate([frame[1] for frame in frames])
        reference_normals = np.concatenate([frame[2] for frame in frames])
        prior = np.array([predicted.x, predicted.y, predicted.theta])
        state = prior.copy()
        prior_weight = cfg.REG_POINT_STD_M / np.array([
            cfg.REG_PRIOR_POSITION_STD_M, cfg.REG_PRIOR_POSITION_STD_M,
            cfg.REG_PRIOR_HEADING_STD_RAD])
        information = np.diag(prior_weight ** 2)
        for _ in range(cfg.REG_ITERATIONS):
            rotated = points @ rotation(state[2]).T
            transformed = rotated + state[:2]
            squared = np.sum((transformed[:, None] - reference[None, :]) ** 2, axis=2)
            nearest = np.argmin(squared, axis=1)
            distance = squared[np.arange(len(points)), nearest]
            within = distance < cfg.REG_MAX_PAIR_M ** 2
            if np.count_nonzero(within) < cfg.REG_MIN_POINTS:
                return Alignment(predicted, False, math.inf, float(within.mean()), floor)
            # Trim clutter but retain enough surface orientations for heading.
            cutoff = np.quantile(distance[within], cfg.REG_TRIM_QUANTILE)
            keep = within & (distance <= cutoff)
            normal = reference_normals[nearest[keep]]
            residual = np.sum((transformed[keep] - reference[nearest[keep]]) * normal, axis=1)
            jacobian = np.column_stack((normal, rotated[keep, 0] * normal[:, 1]
                                        - rotated[keep, 1] * normal[:, 0]))
            robust = np.minimum(1., cfg.REG_HUBER_M / np.maximum(np.abs(residual), np.finfo(float).eps))
            information = (jacobian.T * robust) @ jacobian + np.diag(prior_weight ** 2)
            displacement = state - prior
            displacement[2] = wrap_angle(displacement[2])
            gradient = jacobian.T @ (robust * residual) + prior_weight ** 2 * displacement
            delta = np.linalg.solve(information, -gradient)
            state += delta
            state[2] = wrap_angle(state[2])
        # Validate final alignment using untrimmed distances, not only fit points.
        transformed = points @ rotation(state[2]).T + state[:2]
        squared = np.sum((transformed[:, None] - reference[None, :]) ** 2, axis=2)
        nearest = np.argmin(squared, axis=1)
        distance = squared[np.arange(len(points)), nearest]
        within = distance < cfg.REG_MAX_PAIR_M ** 2
        residual = np.sum((transformed - reference[nearest]) * reference_normals[nearest], axis=1)
        inliers = within & (np.abs(residual) < cfg.REG_MAX_RMSE_M * 2)
        ratio = float(inliers.mean())
        rmse = float(np.sqrt(np.mean(residual[inliers] ** 2))) if inliers.any() else math.inf
        pose = Pose(float(state[0]), float(state[1]), float(state[2]))
        accepted = (ratio >= cfg.REG_MIN_INLIER_RATIO and rmse <= cfg.REG_MAX_RMSE_M
                    and pose.distance_to(predicted.x, predicted.y) <= cfg.REG_MAX_SHIFT_M
                    and abs(wrap_angle(pose.theta - predicted.theta)) <= cfg.REG_MAX_TURN_RAD)
        covariance = np.linalg.inv(information) * max(rmse ** 2, cfg.REG_POINT_STD_M ** 2) + floor
        if accepted:
            self.pose = pose
            self._remember(pose, surface, normals)
        return Alignment(self.pose, accepted, rmse, ratio, covariance)
