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
    # False when there was too little to match (open space beyond lidar range, or
    # nothing mapped nearby yet): not a failure, just no correction this time.
    informative: bool = True
    # True when the scan started a new keyframe in an unmapped area (see align).
    extends: bool = False


def rotation(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def scan_surface(scan, step=None):
    step = step or cfg.REG_BEAM_STEP
    angles = np.asarray(scan.angles)[::step] + cfg.LIDAR_YAW_RAD
    ranges = np.asarray(scan.ranges)[::step]
    valid = np.isfinite(ranges) & np.isfinite(angles)
    valid &= (ranges >= scan.min_range) & (ranges < scan.max_range)
    ranges = np.where(valid, ranges, 0.)
    points = np.column_stack((ranges * np.cos(angles) + cfg.LIDAR_OFFSET_X_M,
                              ranges * np.sin(angles) + cfg.LIDAR_OFFSET_Y_M))
    # Fit a line through each run of consecutive returns. A normal from only
    # two neighbours tilts by several degrees with range noise, and that tilt
    # lets a featureless corridor wall drag the pose along the corridor.
    # Runs crossing a doorway, an occlusion or a corner get no normal.
    offsets = range(-cfg.REG_NORMAL_HALF_WINDOW, cfg.REG_NORMAL_HALF_WINDOW + 1)
    window = np.stack([np.roll(points, -o, axis=0) for o in offsets], axis=1)
    neighbours = np.stack([np.roll(valid, -o) for o in offsets], axis=1).all(axis=1)
    gaps = np.linalg.norm(np.diff(window, axis=1), axis=2)
    neighbours &= (gaps < cfg.REG_NEIGHBOUR_GAP_M).all(axis=1)
    centred = window - window.mean(axis=1, keepdims=True)
    spread, axes = np.linalg.eigh(np.einsum('nwi,nwj->nij', centred, centred) / len(offsets))
    normals = axes[:, :, 0]                       # direction of least spread
    neighbours &= np.sqrt(np.maximum(spread[:, 0], 0.)) < cfg.REG_NORMAL_MAX_SPREAD_M
    neighbours &= spread[:, 1] > np.finfo(float).eps
    return points[valid], points[neighbours], normals[neighbours]


def intersect(first, second):
    """Covariance intersection of two estimates of the same pose.

    The two are correlated (keyframes were placed using the same odometry),
    so the usual fusion would claim more certainty than there is.
    Covariance intersection never does, and picks the weighting that leaves
    the smallest position uncertainty.
    """
    best = first
    a, b = np.linalg.inv(first), np.linalg.inv(second)
    for w in np.linspace(0., 1., 21):
        fused = np.linalg.inv(w * a + (1. - w) * b)
        if np.trace(fused[:2, :2]) < np.trace(best[:2, :2]):
            best = fused
    return best


class ScanRegistration:
    def __init__(self):
        self.pose = Pose(cfg.CHARGER_X, cfg.CHARGER_Y, 0.)
        self.keyframes = []  # pose, world points, world normals from accepted scans
        self.initialised = False
        self.travel = 0.     # wheel distance (m) since the last accepted alignment
        self.turned = 0.     # wheel rotation (rad) since the last accepted alignment
        self.failures = 0    # alignments rejected in a row
        self.closure = None  # (correction, times seen in a row) for a loop closure awaiting confirmation
        self.home_seen = None  # the same, for a match against the first (charger) keyframe
        # Uncertainty of the pose in the map's frame (x, y, heading). It grows with
        # every wheel movement, and an alignment can only bring it down to the
        # uncertainty of the keyframes it matched (plus the match's own).
        self.covariance = np.diag([cfg.UNC_START_POSITION_STD_M ** 2] * 2
                                  + [cfg.UNC_START_HEADING_STD_RAD ** 2])

    def predict(self, odom):
        d, turn = odom.forward, odom.rotation
        heading = self.pose.theta + turn / 2
        c, s = math.cos(heading), math.sin(heading)
        self.pose = Pose(self.pose.x + d * c, self.pose.y + d * s,
                         wrap_angle(self.pose.theta + turn))
        self.travel += abs(d)
        self.turned += abs(turn)
        # Standard odometry propagation: a heading error swings the position.
        motion = np.array([[1., 0., -d * s], [0., 1., d * c], [0., 0., 1.]])
        noise_map = np.array([[c, -d * s / 2], [s, d * c / 2], [0., 1.]])
        noise = np.diag([cfg.UNC_POSITION_VAR_PER_M * abs(d),
                         cfg.UNC_HEADING_VAR_PER_M * abs(d) + cfg.UNC_HEADING_VAR_PER_RAD * abs(turn)])
        self.covariance = motion @ self.covariance @ motion.T + noise_map @ noise @ noise_map.T

    def prior_std(self):
        """Expected wheel-odometry error since the last accepted alignment.

        Encoder odometry here is accurate to about 1% of distance, so a scan
        that disagrees with it by more is far more likely a poor match (a
        featureless corridor, a repeated door) than real slip. The allowance
        grows while alignments keep failing, so a lost robot can recover.
        """
        position = cfg.REG_PRIOR_POSITION_STD_M + cfg.REG_PRIOR_POSITION_PER_M * self.travel
        heading = (cfg.REG_PRIOR_HEADING_STD_RAD + cfg.REG_PRIOR_HEADING_PER_M * self.travel
                   + cfg.REG_PRIOR_HEADING_PER_RAD * self.turned)
        return position, heading

    def _remember(self, pose, points, normals):
        if len(points) < cfg.REG_MIN_POINTS:
            return
        # Reuse what is already mapped: no new keyframe where one already covers
        # this spot and heading. Coming back along a route, new keyframes placed
        # with the drifted pose would agree with the drift and outvote the older,
        # more certain ones, so the drift would never be corrected.
        for old, *_ in self.keyframes:
            if (pose.distance_to(old.x, old.y) < cfg.REG_KEYFRAME_DISTANCE_M
                    and abs(wrap_angle(pose.theta - old.theta)) < cfg.REG_KEYFRAME_ANGLE_RAD):
                return
        rot = rotation(pose.theta)
        # Each new keyframe is placed by matching to older ones, and every match
        # carries a small error (from range noise, a wall seen up close...). These
        # chain up like odometry, so placing one adds a little uncertainty.
        self.covariance = self.covariance + np.diag(
            [cfg.UNC_KEYFRAME_POSITION_STD_M ** 2] * 2 + [cfg.UNC_KEYFRAME_HEADING_STD_RAD ** 2])
        self.keyframes.append((pose, points @ rot.T + [pose.x, pose.y], normals @ rot.T,
                               self.covariance.copy()))

    def align(self, scan):
        points, surface, normals = scan_surface(scan)
        if len(points) < 2 * cfg.REG_MIN_POINTS:
            # Open space: most beams return nothing within range, so use them all.
            points, surface, normals = scan_surface(scan, step=1)
        floor = np.diag([cfg.REG_POSITION_STD_FLOOR_M ** 2] * 2
                        + [cfg.REG_HEADING_STD_FLOOR_RAD ** 2])
        predicted = self.pose
        if not self.initialised or (not self.keyframes and len(surface) >= cfg.REG_MIN_POINTS):
            self.initialised = True
            self._remember(predicted, surface, normals)
            return Alignment(predicted, True, 0., 1., floor)
        if len(points) < cfg.REG_MIN_POINTS or not self.keyframes:
            return Alignment(predicted, False, math.inf, 0., floor, informative=False)
        home = self._home_check(points)
        if home is not None:
            # Use it as this step's match: matching the other keyframes here could
            # pull the pose straight back to their drift.
            self.pose, self.failures, self.closure = home, 0, None
            return Alignment(home, True, 0., 1., self.covariance + floor)
        nearest_frames = sorted(self.keyframes, key=lambda frame:
                                predicted.distance_to(frame[0].x, frame[0].y))
        frames = [frame for frame in nearest_frames[:cfg.REG_REFERENCE_FRAMES]
                  if predicted.distance_to(frame[0].x, frame[0].y) < cfg.REG_REFERENCE_RADIUS_M]
        if not frames:
            return Alignment(predicted, False, math.inf, 0., floor, informative=False)
        reference = np.concatenate([frame[1] for frame in frames])
        reference_normals = np.concatenate([frame[2] for frame in frames])
        owner = np.concatenate([np.full(len(frame[1]), i) for i, frame in enumerate(frames)])
        prior = np.array([predicted.x, predicted.y, predicted.theta])
        position_std, heading_std = self.prior_std()
        prior_weight = cfg.REG_POINT_STD_M / np.array([position_std, position_std, heading_std])
        fit = _fit(points, reference, reference_normals, prior, prior, prior_weight)
        if fit is not None:
            _keep_measured(fit, prior)
        good = fit is not None and fit.ratio >= cfg.REG_MIN_INLIER_RATIO and fit.rmse <= cfg.REG_MAX_RMSE_M
        if not good:
            if fit is not None:
                self.failures += 1   # a real mismatch, not just a scan that doesn't overlap
            recovered = self._recover(points, reference, reference_normals, prior, prior_weight,
                                      heading_std)
            if recovered is not None:
                fit, good = recovered, True
        if fit is None:
            # Too few returns overlap what has been mapped (a new room seen for the first time).
            # With plenty of structure in view, start a keyframe here from the current
            # estimate: keyframes are otherwise only added after a match, so a robot in
            # an area none of them covers could never match anything again.
            extends = len(surface) >= cfg.REG_MIN_OVERLAP_POINTS
            if extends:
                count = len(self.keyframes)
                self._remember(predicted, surface, normals)
                extends = len(self.keyframes) > count
            return Alignment(predicted, False, math.inf, 0., floor, informative=False, extends=extends)
        state, information, rmse, ratio, nearest, inliers = (
            fit.state, fit.information, fit.rmse, fit.ratio, fit.nearest, fit.inliers)
        pose = Pose(float(state[0]), float(state[1]), float(state[2]))
        # The jump limits widen with the odometry allowance and with every failed
        # alignment, so a lost robot can take a good match far from the wheels.
        within_gates = (pose.distance_to(predicted.x, predicted.y)
                        <= max(cfg.REG_MAX_SHIFT_M, cfg.REG_GATE_SIGMAS * position_std)
                        and abs(wrap_angle(pose.theta - predicted.theta)) <= self._turn_limit(heading_std))
        if good and within_gates:
            accepted, self.closure = True, None
        elif good:
            accepted = self._confirmed_closure(fit, predicted)
        else:
            accepted, self.closure = False, None
        noise = max(rmse ** 2, cfg.REG_POINT_STD_M ** 2)
        covariance = np.linalg.inv(information) * noise + floor
        if accepted:
            self.failures = 0
            self.pose = pose
            self.travel = self.turned = 0.
            # Scan-only uncertainty: large along a featureless corridor.
            scan_only = np.linalg.inv(fit.scan_information + 1e-9 * np.eye(3)) * noise
            share = np.bincount(owner[nearest[inliers]], minlength=len(frames)).astype(float)
            reference_cov = sum(w * frame[3] for w, frame in zip(share / share.sum(), frames))
            self.covariance = intersect(self.covariance, reference_cov + scan_only)
            self._remember(pose, surface, normals)
        return Alignment(self.pose, accepted, rmse, ratio, covariance)

    def _home_check(self, points):
        """Near the charger, match the scan straight against the very first one.

        The first keyframe was taken on the charger before any drift, so it is
        the best landmark there is. Other keyframes near the charger can carry
        the drift of a later pass and all agree with each other, which leaves
        the pose a few tens of centimetres off: enough to "dock" in the wrong
        place. A wide search finds the match; it is used only if it is good and
        clearly better than any other placement (a symmetric room could fit two).
        """
        start, reference, normals, start_cov = self.keyframes[0]
        if self.pose.distance_to(start.x, start.y) > cfg.REG_HOME_CHECK_RADIUS_M:
            return None
        prior = np.array([self.pose.x, self.pose.y, self.pose.theta])
        sample = points[::3]
        reach, step = cfg.REG_HOME_SEARCH_M, 0.1
        candidates = []
        for dx in np.arange(-reach, reach + 1e-9, step):
            for dy in np.arange(-reach, reach + 1e-9, step):
                for dt in (-0.3, -0.15, 0., 0.15, 0.3):
                    start_state = prior + [dx, dy, dt]
                    moved = sample @ rotation(start_state[2]).T + start_state[:2]
                    _, nearest = _nearest(moved, reference)
                    candidates.append((np.mean(nearest < (cfg.REG_MAX_PAIR_M / 2) ** 2), tuple(start_state)))
        candidates.sort(reverse=True)
        fits = []
        for _, start_state in candidates[:cfg.REG_RECOVERY_CANDIDATES * 2]:
            fit = _fit(points, reference, normals, np.array(start_state), prior, np.zeros(3))
            if fit is not None and fit.ratio >= cfg.REG_HOME_MIN_INLIER_RATIO and fit.rmse <= cfg.REG_HOME_MAX_RMSE_M:
                fits.append(fit)
        if not fits:
            self.home_seen = None
            return None
        best = max(fits, key=lambda fit: fit.ratio)
        if any(np.hypot(*(fit.state[:2] - best.state[:2])) > 0.15 and fit.ratio >= best.ratio - 0.03
               for fit in fits):
            return None   # two different placements fit about as well: don't guess
        # The match must also explain most of the start scan: a wrong placement
        # usually lines up with only part of it.
        moved = points @ rotation(best.state[2]).T + best.state[:2]
        _, back = _nearest(reference, moved)
        if np.mean(back < cfg.REG_MAX_PAIR_M ** 2) < cfg.REG_HOME_MIN_COVERAGE:
            self.home_seen = None
            return None
        # And the same correction must come out several times in a row.
        correction = best.state - prior
        if self.home_seen is not None and np.hypot(*(correction[:2] - self.home_seen[0][:2])) <= cfg.REG_CLOSURE_AGREE_M:
            self.home_seen = (correction, self.home_seen[1] + 1)
        else:
            self.home_seen = (correction, 1)
        if self.home_seen[1] < cfg.REG_CLOSURE_CONFIRMATIONS:
            return None
        noise = max(best.rmse ** 2, cfg.REG_POINT_STD_M ** 2)
        self.covariance = start_cov + np.linalg.inv(best.scan_information + 1e-9 * np.eye(3)) * noise
        self.travel = self.turned = 0.
        return Pose(float(best.state[0]), float(best.state[1]), float(best.state[2]))

    def _turn_limit(self, heading_std):
        # Capped well below 180 degrees: a corridor or a rectangular room fits
        # almost as well turned round, and that is never a real correction.
        return min(cfg.REG_RECOVERY_MAX_TURN_RAD,
                   max(cfg.REG_MAX_TURN_RAD, cfg.REG_GATE_SIGMAS * heading_std,
                       cfg.REG_RECOVERY_TURN_PER_FAILURE * self.failures))

    def _confirmed_closure(self, fit, predicted):
        """A very good match that is too far from the wheel estimate to accept at once.

        This is what returning to an area mapped earlier looks like, after the
        estimate has drifted (a loop closure). Accept it once the same correction
        has come out of several alignments in a row: one excellent match can be
        a coincidence, a repeated one is very unlikely to be.
        """
        if fit.ratio < cfg.REG_CLOSURE_MIN_INLIER_RATIO or fit.rmse > cfg.REG_CLOSURE_MAX_RMSE_M:
            self.closure = None
            return False
        correction = np.array([fit.state[0] - predicted.x, fit.state[1] - predicted.y,
                               wrap_angle(fit.state[2] - predicted.theta)])
        # Only a correction the accumulated uncertainty allows for: a corridor or a
        # repeated room can match consistently in a completely wrong place too.
        allowed = cfg.REG_CLOSURE_SIGMAS * np.sqrt(np.diag(self.covariance))
        # Capped too: with a large uncertainty (after a spell without tracking), a
        # similar-looking room further away can match consistently, and a jump to it
        # puts the robot metres out. Real drift corrections here were under a metre.
        if (np.hypot(*correction[:2]) > min(cfg.REG_CLOSURE_MAX_M,
                                            max(cfg.REG_MAX_SHIFT_M, np.hypot(*allowed[:2])))
                or abs(correction[2]) > min(cfg.REG_RECOVERY_MAX_TURN_RAD,
                                            max(cfg.REG_MAX_TURN_RAD, allowed[2]))):
            self.closure = None
            return False
        if (self.closure is not None
                and np.hypot(*(correction[:2] - self.closure[0][:2])) <= cfg.REG_CLOSURE_AGREE_M
                and abs(wrap_angle(correction[2] - self.closure[0][2])) <= cfg.REG_CLOSURE_AGREE_RAD):
            self.closure = (correction, self.closure[1] + 1)
        else:
            self.closure = (correction, 1)
        return self.closure[1] >= cfg.REG_CLOSURE_CONFIRMATIONS

    def _recover(self, points, reference, normals, prior, prior_weight, heading_std):
        """After a bad match, try other headings within the turn limit.

        A robot pushed round by a collision, or spinning with slipping wheels,
        can be many degrees from its wheel heading, outside the range a single
        fit converges from. Every candidate heading is scored cheaply; the best
        few are fitted. Of the good fits, the one closest to the wheel heading
        wins, because a rectangular room also fits 90 or 180 degrees out.
        """
        limit = self._turn_limit(heading_std)
        step = cfg.REG_RECOVERY_HEADING_STEP_RAD
        offsets = [o for o in np.arange(-limit, limit + 1e-9, step) if abs(o) > step / 2]
        if not offsets:
            return None
        sample = points[::3]                    # a cheap first score for every heading
        scores = []
        for offset in offsets:
            start = prior + [0., 0., offset]
            moved = sample @ rotation(start[2]).T + start[:2]
            _, nearest = _nearest(moved, reference)
            scores.append((np.mean(nearest < cfg.REG_MAX_PAIR_M ** 2 / 4), offset))
        loose = prior_weight.copy()
        loose[2] = 0.                           # no pull back towards the wrong wheel heading
        fits = []
        for _, offset in sorted(scores, reverse=True)[:cfg.REG_RECOVERY_CANDIDATES]:
            start = prior + [0., 0., offset]
            fit = _fit(points, reference, normals, start, prior, loose)
            if (fit is not None and fit.ratio >= cfg.REG_RECOVERY_MIN_INLIER_RATIO
                    and fit.rmse <= cfg.REG_RECOVERY_MAX_RMSE_M):
                fits.append(fit)
        if not fits:
            return None
        best = max(fit.ratio for fit in fits)
        close = [fit for fit in fits if fit.ratio >= best - 0.05]
        return min(close, key=lambda fit: abs(wrap_angle(fit.state[2] - prior[2])))


@dataclass
class _Fit:
    state: np.ndarray
    information: np.ndarray         # scan + prior, in point units
    scan_information: np.ndarray    # scan only: small along a featureless corridor
    rmse: float
    ratio: float
    nearest: np.ndarray
    inliers: np.ndarray


def _keep_measured(fit, prior):
    """Keep the position correction only along directions the scan measures.

    Along a featureless corridor the scan says almost nothing about how far
    along the robot is, so a fit's movement that way is noise (and drags the
    pose back towards the keyframe). There the wheel estimate is kept; across
    the corridor, and anywhere the scan sees enough structure, the fit wins.
    """
    strength, axes = np.linalg.eigh(fit.scan_information[:2, :2])
    measured = axes[:, strength >= cfg.REG_MIN_DIRECTION_INFO]
    move = fit.state[:2] - prior[:2]
    fit.state[:2] = prior[:2] + measured @ (measured.T @ move)


def _nearest(query, reference):
    """Index of, and squared distance to, the nearest reference point for each query.

    |q - r|^2 = |q|^2 + |r|^2 - 2 q.r turns the search into one matrix product,
    several times faster than building every difference vector.
    """
    cross = query @ reference.T
    index = np.argmin(np.sum(reference ** 2, axis=1)[None, :] - 2. * cross, axis=1)
    return index, np.sum((query - reference[index]) ** 2, axis=1)


def _fit(points, reference, reference_normals, start, prior, prior_weight):
    """Point-to-line Gauss-Newton fit from `start`, pulled towards `prior`."""
    state = np.array(start, dtype=float)
    information = np.diag(prior_weight ** 2)
    scan_information = np.zeros((3, 3))
    for _ in range(cfg.REG_ITERATIONS):
        rotated = points @ rotation(state[2]).T
        transformed = rotated + state[:2]
        nearest, distance = _nearest(transformed, reference)
        within = distance < cfg.REG_MAX_PAIR_M ** 2
        if np.count_nonzero(within) < cfg.REG_MIN_POINTS:
            return None
        # Trim clutter but retain enough surface orientations for heading.
        cutoff = np.quantile(distance[within], cfg.REG_TRIM_QUANTILE)
        keep = within & (distance <= cutoff)
        normal = reference_normals[nearest[keep]]
        residual = np.sum((transformed[keep] - reference[nearest[keep]]) * normal, axis=1)
        jacobian = np.column_stack((normal, rotated[keep, 0] * normal[:, 1]
                                    - rotated[keep, 1] * normal[:, 0]))
        robust = np.minimum(1., cfg.REG_HUBER_M / np.maximum(np.abs(residual), np.finfo(float).eps))
        scan_information = (jacobian.T * robust) @ jacobian
        information = scan_information + np.diag(prior_weight ** 2)
        displacement = state - prior
        displacement[2] = wrap_angle(displacement[2])
        gradient = jacobian.T @ (robust * residual) + prior_weight ** 2 * displacement
        delta = np.linalg.solve(information + 1e-9 * np.eye(3), -gradient)
        state += delta
        state[2] = wrap_angle(state[2])
    # Validate the final alignment using untrimmed distances, not only fit points.
    transformed = points @ rotation(state[2]).T + state[:2]
    nearest, distance = _nearest(transformed, reference)
    within = distance < cfg.REG_MAX_PAIR_M ** 2
    residual = np.sum((transformed - reference[nearest]) * reference_normals[nearest], axis=1)
    inliers = within & (np.abs(residual) < cfg.REG_MAX_RMSE_M * 2)
    rmse = float(np.sqrt(np.mean(residual[inliers] ** 2))) if inliers.any() else math.inf
    # Judge the match on the part of the scan that overlaps what is mapped: a
    # robot looking into a room it hasn't mapped yet sees mostly new walls, and
    # that is not a bad match. Too little overlap gives no verdict at all.
    if np.count_nonzero(within) < cfg.REG_MIN_OVERLAP_POINTS:
        return None
    ratio = float(np.count_nonzero(inliers) / np.count_nonzero(within))
    return _Fit(state, information, scan_information, rmse, ratio, nearest, inliers)
