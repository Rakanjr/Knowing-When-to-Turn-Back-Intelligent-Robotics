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
    reason: str = "accepted"
    candidate_pose: Pose | None = None
    shift_m: float = 0.
    turn_rad: float = 0.
    points: int = 0
    references: int = 0
    condition: float = 0.
    mode: str = "tracking"
    geometry_ratio: float = 0.
    point_rmse: float = math.inf
    confirmations: int = 0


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
    # Do not fit an invented diagonal normal across a furniture/wall corner.
    before, after = points - previous, following - points
    denom = np.linalg.norm(before, axis=1) * np.linalg.norm(after, axis=1)
    cosine = np.sum(before * after, axis=1) / np.maximum(denom, np.finfo(float).eps)
    neighbours &= cosine >= math.cos(cfg.REG_MAX_NORMAL_BEND_RAD)
    normals[neighbours] /= length[neighbours, None]
    return points[valid], points[neighbours], normals[neighbours]


def advance(pose, odom):
    heading = pose.theta + odom.rotation / 2
    return Pose(pose.x + odom.forward * math.cos(heading),
                pose.y + odom.forward * math.sin(heading),
                wrap_angle(pose.theta + odom.rotation))


def neighbours(points, reference):
    dx = points[:, 0, None] - reference[None, :, 0]
    dy = points[:, 1, None] - reference[None, :, 1]
    squared = dx * dx + dy * dy
    index = np.argmin(squared, axis=1)
    return index, squared[np.arange(len(points)), index]


class ScanRegistration:
    def __init__(self):
        self.pose = Pose(cfg.CHARGER_X, cfg.CHARGER_Y, 0.)
        self.trusted_pose = self.pose
        self.keyframes = []
        self.initialised = False
        self.failures = 0
        self.calls = 0
        self.pending_pose = None
        self.confirmations = 0
        self.pending_last_valid_call = 0
        self.validation_surface = None
        self.holdout_surface = None
        self.inertial_heading = None
        self.last_observable_pose = None

    def predict(self, odom):
        self.pose = advance(self.pose, odom)
        if self.pending_pose is not None:
            self.pending_pose = advance(self.pending_pose, odom)

    def _remember(self, pose, points, normals, full_circle=True):
        if len(points) < cfg.REG_MIN_POINTS:
            return
        if self.keyframes:
            # A 360-degree scan already sees every heading. Angular-only
            # keyframes at one location overweight spinning/rolling scans.
            if full_circle and any(pose.distance_to(frame[0].x, frame[0].y)
                                   < cfg.REG_KEYFRAME_DISTANCE_M for frame in self.keyframes):
                return
            last = self.keyframes[-1][0]
            if (pose.distance_to(last.x, last.y) < cfg.REG_KEYFRAME_DISTANCE_M
                    and abs(wrap_angle(pose.theta - last.theta)) < cfg.REG_KEYFRAME_ANGLE_RAD):
                return
        rot = rotation(pose.theta)
        self.keyframes.append((pose, points @ rot.T + [pose.x, pose.y], normals @ rot.T))

    def _commit(self, result, surface, normals, full_circle):
        self.pose = result.pose
        self.trusted_pose = self.pose
        if len(surface) >= cfg.REG_MIN_POINTS:
            normal_values = np.linalg.eigvalsh(normals.T @ normals)
            normal_ratio = normal_values[0] / max(normal_values[-1], np.finfo(float).eps)
            if (result.points >= cfg.REG_OBSERVABLE_MIN_POINTS and result.inlier_ratio >= cfg.REG_OBSERVABLE_MIN_OVERLAP
                    and (result.geometry_ratio >= cfg.REG_RECOVERY_MIN_GEOMETRY or (result.reason == "bootstrap" and normal_ratio >= cfg.REG_WEAK_NORMAL_RATIO))):
                self.last_observable_pose = self.pose
        self.failures = 0
        self.pending_pose = None
        self.confirmations = 0
        rot = rotation(self.pose.theta)
        if len(surface) >= cfg.REG_MIN_POINTS:
            self.holdout_surface = self.validation_surface
            self.validation_surface = (surface @ rot.T + [self.pose.x, self.pose.y], normals @ rot.T)
        self._remember(self.pose, surface, normals, full_circle)
        return result

    def _fit(self, points, reference, reference_normals, prior_pose, seed, floor, frame_count):
        prior = np.array([prior_pose.x, prior_pose.y, prior_pose.theta])
        state = np.array([seed.x, seed.y, seed.theta])
        if self.inertial_heading is not None:
            prior[2] = state[2] = self.inertial_heading
        prior_weight = cfg.REG_POINT_STD_M / np.array([
            cfg.REG_PRIOR_POSITION_STD_M, cfg.REG_PRIOR_POSITION_STD_M,
            cfg.REG_PRIOR_HEADING_STD_RAD])
        information = np.diag(prior_weight ** 2)
        geometry_ratio = 0.
        weak_translation = np.empty((2, 0))
        scale = np.array([1., 1., max(float(np.median(np.linalg.norm(points, axis=1))), cfg.REG_POINT_STD_M)])
        for _ in range(cfg.REG_ITERATIONS):
            rotated = points @ rotation(state[2]).T
            transformed = rotated + state[:2]
            nearest, distance = neighbours(transformed, reference)
            within = distance < cfg.REG_MAX_PAIR_M ** 2
            if np.count_nonzero(within) < cfg.REG_MIN_POINTS:
                return Alignment(prior_pose, False, math.inf, float(within.mean()), floor,
                                 "insufficient_correspondences", points=len(points), references=frame_count)
            cutoff = np.quantile(distance[within], cfg.REG_TRIM_QUANTILE)
            keep = within & (distance <= cutoff)
            normal = reference_normals[nearest[keep]]
            residual = np.sum((transformed[keep] - reference[nearest[keep]]) * normal, axis=1)
            jacobian = np.column_stack((normal, rotated[keep, 0] * normal[:, 1]
                                        - rotated[keep, 1] * normal[:, 0]))
            robust = np.minimum(1., cfg.REG_HUBER_M / np.maximum(np.abs(residual), np.finfo(float).eps))
            data_information = (jacobian.T * robust) @ jacobian
            information = data_information + np.diag(prior_weight ** 2)
            displacement = state - prior
            displacement[2] = wrap_angle(displacement[2])
            gradient = jacobian.T @ (robust * residual) + prior_weight ** 2 * displacement
            try:
                if self.inertial_heading is None:
                    delta = np.linalg.solve(information, -gradient)
                else:
                    delta = np.r_[np.linalg.solve(information[:2, :2], -gradient[:2]), 0.]
                eigenvalues, eigenvectors = np.linalg.eigh(data_information / scale[:, None] / scale[None, :])
            except np.linalg.LinAlgError:
                return Alignment(prior_pose, False, math.inf, 0., floor, "numeric_failure", points=len(points))
            normal_values, normal_vectors = np.linalg.eigh(data_information[:2, :2])
            normal_ratio = max(float(normal_values[0]), 0.) / max(float(normal_values[-1]), np.finfo(float).eps)
            geometry_ratio = min(normal_ratio, float(max(eigenvalues[0], 0.) / max(eigenvalues[-1], np.finfo(float).eps)))
            weak_translation = normal_vectors[:, normal_values < normal_values[-1] * cfg.REG_WEAK_NORMAL_RATIO]
            proposal = state + delta - prior
            proposal[2] = wrap_angle(proposal[2])
            # A flat wall cannot measure travel along itself. Keep the encoder
            # prediction in unobservable directions instead of inventing a shift.
            observable = eigenvalues >= eigenvalues[-1] * cfg.REG_WEAK_GEOMETRY_RATIO
            basis = eigenvectors[:, observable]
            proposal = (basis @ (basis.T @ (proposal * scale))) / scale
            # Sparse door/corner points must not drag the solution along an
            # otherwise featureless corridor. Preserve encoder translation in
            # directions unsupported by sufficiently diverse surface normals.
            if weak_translation.shape[1]:
                proposal[:2] -= weak_translation @ (weak_translation.T @ proposal[:2])
            state = prior + proposal
            state[2] = wrap_angle(state[2])
            if self.inertial_heading is not None:
                state[2] = self.inertial_heading
        transformed = points @ rotation(state[2]).T + state[:2]
        nearest, distance = neighbours(transformed, reference)
        residual = np.sum((transformed - reference[nearest]) * reference_normals[nearest], axis=1)
        inliers = (distance < cfg.REG_MAX_PAIR_M ** 2) & (np.abs(residual) < cfg.REG_MAX_RMSE_M * 2)
        ratio = float(inliers.mean())
        rmse = float(np.sqrt(np.mean(residual[inliers] ** 2))) if inliers.any() else math.inf
        point_rmse = float(np.sqrt(np.mean(distance[inliers]))) if inliers.any() else math.inf
        pose = Pose(float(state[0]), float(state[1]), float(state[2]))
        shift = pose.distance_to(prior_pose.x, prior_pose.y)
        turn = abs(wrap_angle(pose.theta - prior_pose.theta))
        reasons = []
        if ratio < cfg.REG_MIN_INLIER_RATIO: reasons.append("low_overlap")
        if rmse > cfg.REG_MAX_RMSE_M: reasons.append("high_rmse")
        if shift > cfg.REG_MAX_SHIFT_M: reasons.append("position_limit")
        if turn > cfg.REG_MAX_TURN_RAD: reasons.append("angle_limit")
        if not np.all(np.isfinite(state)): reasons.append("nonfinite_pose")
        covariance = np.linalg.inv(information) * max(rmse ** 2, cfg.REG_POINT_STD_M ** 2) + floor
        covariance[:2, :2] += (weak_translation @ weak_translation.T) * cfg.REG_UNOBSERVED_POSITION_STD_M ** 2
        if self.inertial_heading is not None:
            covariance[:2, 2] = covariance[2, :2] = 0.
            covariance[2, 2] = cfg.GYRO_HEADING_STD_RAD ** 2
        return Alignment(pose if not reasons else prior_pose, not reasons, rmse, ratio, covariance,
                         "+".join(reasons) if reasons else "accepted", pose, shift, turn,
                         len(points), frame_count, float(np.linalg.cond(information)),
                         geometry_ratio=geometry_ratio, point_rmse=point_rmse)

    def _recover(self, points, frames, normal_result, floor):
        reference = np.concatenate([frame[1] for frame in frames]
                                   + ([self.validation_surface[0]] if self.validation_surface is not None else []))
        normals = np.concatenate([frame[2] for frame in frames]
                                 + ([self.validation_surface[1]] if self.validation_surface is not None else []))
        seeds = [normal_result.candidate_pose or self.pose]
        if self.calls % cfg.REG_RECOVERY_SEARCH_EVERY == 0:
            seeds.append(self.trusted_pose)
            if self.pending_pose is not None: seeds.append(self.pending_pose)
            for angle in cfg.REG_RECOVERY_YAW_SEEDS_RAD:
                seeds.append(Pose(self.trusted_pose.x, self.trusted_pose.y, wrap_angle(self.pose.theta + angle)))
            seeds.extend(Pose(frame[0].x, frame[0].y, self.pose.theta)
                         for frame in frames[:cfg.REG_RECOVERY_SEED_FRAMES])
        candidates = []
        if self.validation_surface is None:
            normal_result.accepted = False
            normal_result.reason = "recovery_no_validation"
            return normal_result
        validation, validation_normals = self.holdout_surface or self.validation_surface
        for seed in seeds:
            result = self._fit(points, reference, normals, self.pose, seed, floor, len(frames))
            pose = result.candidate_pose
            if pose is None or pose.distance_to(self.trusted_pose.x, self.trusted_pose.y) > cfg.REG_RECOVERY_RADIUS_M:
                continue
            if (result.inlier_ratio < cfg.REG_RECOVERY_MIN_OVERLAP or result.rmse > cfg.REG_RECOVERY_MAX_RMSE_M
                    or result.geometry_ratio < cfg.REG_RECOVERY_MIN_GEOMETRY
                    or result.point_rmse > cfg.REG_RECOVERY_MAX_POINT_RMSE_M):
                continue
            transformed = points @ rotation(pose.theta).T + [pose.x, pose.y]
            index, distance = neighbours(transformed, validation)
            residual = np.sum((transformed - validation[index]) * validation_normals[index], axis=1)
            agree = (distance < cfg.REG_MAX_PAIR_M ** 2) & (np.abs(residual) < cfg.REG_RECOVERY_MAX_RMSE_M * 2)
            if agree.mean() < cfg.REG_RECOVERY_MIN_OVERLAP:
                continue
            result.mode = "recovery"
            candidates.append(result)
        if not candidates:
            # A brief uninformative view is not contradictory pose evidence.
            # Retain a consistent candidate only for a bounded scan window.
            if self.calls - self.pending_last_valid_call > cfg.REG_RECOVERY_PENDING_MAX_SCANS:
                self.confirmations = 0
                self.pending_pose = None
            normal_result.accepted = False
            normal_result.reason = "recovery_unverified:" + normal_result.reason
            normal_result.mode = "recovery"
            return normal_result
        candidates.sort(key=lambda r: r.rmse + r.point_rmse)
        best = candidates[0]
        for alternative in candidates[1:]:
            a, b = best.candidate_pose, alternative.candidate_pose
            distinct = (a.distance_to(b.x, b.y) > cfg.REG_RECOVERY_AMBIGUITY_M
                        or abs(wrap_angle(a.theta - b.theta)) > cfg.REG_RECOVERY_AMBIGUITY_RAD)
            if distinct and alternative.rmse + alternative.point_rmse < best.rmse + best.point_rmse + cfg.REG_RECOVERY_SCORE_MARGIN_M:
                best.accepted = False
                best.reason = "ambiguous_recovery"
                best.pose = self.pose
                self.confirmations = 0
                self.pending_pose = None
                return best
        candidate = best.candidate_pose
        consistent = (self.pending_pose is not None
                      and candidate.distance_to(self.pending_pose.x, self.pending_pose.y) <= cfg.REG_RECOVERY_CONSISTENCY_M
                      and abs(wrap_angle(candidate.theta - self.pending_pose.theta)) <= cfg.REG_RECOVERY_CONSISTENCY_RAD)
        self.confirmations = self.confirmations + 1 if consistent else 1
        self.pending_pose = candidate
        self.pending_last_valid_call = self.calls
        best.confirmations = self.confirmations
        best.accepted = self.confirmations >= cfg.REG_RECOVERY_CONFIRMATIONS
        best.reason = "relocalized" if best.accepted else "recovery_pending"
        best.pose = candidate if best.accepted else self.pose
        if best.accepted:
            best.covariance += np.diag([cfg.REG_RECOVERY_POSITION_STD_M ** 2] * 2
                                      + [cfg.REG_RECOVERY_HEADING_STD_RAD ** 2])
        return best

    def align(self, scan):
        self.calls += 1
        points, surface, normals = scan_surface(scan)
        full_circle = len(scan.angles) > 1 and abs(float(scan.angles[-1] - scan.angles[0])) > math.pi
        floor = np.diag([cfg.REG_POSITION_STD_FLOOR_M ** 2] * 2 + [cfg.REG_HEADING_STD_FLOOR_RAD ** 2])
        if not self.initialised or (not self.keyframes and len(surface) >= cfg.REG_MIN_POINTS):
            self.initialised = True
            return self._commit(Alignment(self.pose, True, 0., 1., floor, "bootstrap", points=len(points)), surface, normals, full_circle)
        if len(points) < cfg.REG_MIN_POINTS or not self.keyframes:
            reason = "insufficient_points" if len(points) < cfg.REG_MIN_POINTS else "no_keyframes"
            self.failures += 1
            return Alignment(self.pose, False, math.inf, 0., floor, reason, points=len(points))
        frames = sorted(self.keyframes, key=lambda frame: self.pose.distance_to(frame[0].x, frame[0].y))
        frames = [frame for frame in frames[:cfg.REG_REFERENCE_FRAMES]
                  if self.pose.distance_to(frame[0].x, frame[0].y) < cfg.REG_REFERENCE_RADIUS_M]
        if not frames:
            self.failures += 1
            return Alignment(self.pose, False, math.inf, 0., floor, "no_local_reference", points=len(points))
        reference = np.concatenate([frame[1] for frame in frames]
                                   + ([self.validation_surface[0]] if self.validation_surface is not None else []))
        reference_normals = np.concatenate([frame[2] for frame in frames]
                                          + ([self.validation_surface[1]] if self.validation_surface is not None else []))
        result = self._fit(points, reference, reference_normals, self.pose, self.pose, floor, len(frames))
        if self.failures >= cfg.REG_RECOVERY_AFTER_FAILURES:
            result = self._recover(points, frames, result, floor)
        if result.accepted:
            return self._commit(result, surface, normals, full_circle)
        self.failures += 1
        return result
