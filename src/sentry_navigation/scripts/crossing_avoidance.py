"""Short-horizon LiDAR tracking and a committed passing side for crossing traffic."""

from collections import deque
from dataclasses import dataclass, field

import numpy as np


@dataclass(eq=False)
class Track:
    position: np.ndarray
    stamp: float
    history: deque = field(default_factory=lambda: deque(maxlen=5))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(2))
    moving: bool = False

    def predict(self, now):
        return self.position + self.velocity * np.clip(now - self.stamp, 0., 0.38)

    def update(self, position, stamp):
        self.history.append((self.position, self.stamp))
        while self.history and stamp - self.history[0][1] > 0.55:
            self.history.popleft()
        self.position, self.stamp = position, stamp
        if not self.history:
            self.velocity = np.zeros(2)
            self.moving = False
            return
        previous, previous_stamp = self.history[0]
        elapsed = stamp - previous_stamp
        if elapsed < 0.065:
            return
        velocity = (position - previous) / elapsed
        latest, latest_stamp = self.history[-1]
        step = (position - latest) / (stamp - latest_stamp)
        speed = np.linalg.norm(velocity)
        stable_minimum = 0.40 if len(self.history) >= 2 else 0.85
        self.moving = stable_minimum <= speed <= 3.5 and float(step @ velocity) > 0.08
        self.velocity = 0.35 * self.velocity + 0.65 * velocity if self.moving else np.zeros(2)


@dataclass
class Pass:
    track: Track
    origin: np.ndarray
    forward: np.ndarray
    away: np.ndarray
    deadline: float
    crossing_velocity: np.ndarray
    started: float
    assumed: bool
    station: np.ndarray

    def obstacle(self, now):
        # 保持已选横穿方向。漏检后用有限时间外推，直到重观测或绕行结束。
        observed_speed = float(self.track.velocity @ -self.away)
        velocity = (self.track.velocity if now - self.track.stamp < 0.28
                    and self.track.moving and observed_speed >= 0.40
                    else self.crossing_velocity)
        reference = max(self.track.stamp, self.started) if self.assumed else self.track.stamp
        age = np.clip(now - reference, 0., 0.80)
        return self.track.position + velocity * age, velocity


def closest_approach(relative, closing_velocity, horizon):
    speed_squared = float(closing_velocity @ closing_velocity)
    when = np.clip(float(relative @ closing_velocity) / speed_squared, 0., horizon) if speed_squared else 0.
    return when, float(np.linalg.norm(relative - closing_velocity * when))


class CrossingAvoidance:
    def __init__(self, horizon, margin, offset, hold_time):
        self.horizon = horizon
        self.margin = margin
        self.offset = offset
        self.hold_time = hold_time
        self.tracks = []
        self.last_stamp = -np.inf
        self.maneuver = None
        self.last_pass_position = None

    def reset_pass(self):
        self.maneuver = None
        self.last_pass_position = None

    def observe(self, points, stamp):
        if stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        self.tracks = [track for track in self.tracks if stamp - track.stamp <= 2.2]
        if len(points) < 3:
            return
        # 保留扫描角度顺序。连续回波构成一段物体表面，剔除剩余长条回波。
        boundaries = np.flatnonzero(np.linalg.norm(np.diff(points, axis=0), axis=1) > 0.24) + 1
        available = self.tracks.copy()
        for cluster in np.split(points, boundaries):
            if len(cluster) < 3:
                continue
            low, high = cluster.min(axis=0), cluster.max(axis=0)
            size = np.linalg.norm(high - low)
            if not 0.07 <= size <= 0.80:
                continue
            position = (low + high) / 2
            track = min((track for track in available if stamp - track.stamp <= 0.60),
                        key=lambda t: np.linalg.norm(t.predict(stamp) - position),
                        default=None)
            if track is not None and np.linalg.norm(track.predict(stamp) - position) < 0.46:
                available.remove(track)
                track.update(position, stamp)
            else:
                self.tracks.append(Track(position, stamp))

    def intent(self, position, velocity, now, measured=None):
        """Keep the same side while passing the crossing; return world-frame intent."""
        if self.maneuver is not None:
            maneuver = self.maneuver
            # 一个掉帧或变化的目标估计不能把车提前拉回另一侧。以开始绕行时
            # 的交汇位置为准，车身完全经过后才释放横移方向。
            relative = maneuver.station - position
            if now >= maneuver.deadline or float(relative @ maneuver.forward) < -0.62:
                self.maneuver = None
                self.last_pass_position = position.copy()
        speed = float(np.linalg.norm(velocity))
        if self.maneuver is None and speed > 0.65:
            reference = measured if measured is not None and np.linalg.norm(measured) > 1.0 else velocity
            forward = reference / np.linalg.norm(reference)
            lateral = np.array([-forward[1], forward[0]])
            threats = []
            for track in self.tracks:
                age = now - track.stamp
                relative = track.position - position
                ahead = float(relative @ forward)
                if age > 2.2 or not 0.40 < ahead < 3.3:
                    continue
                crossing_velocity = track.velocity
                transverse = float(crossing_velocity @ lateral)
                side_distance = float(relative @ lateral)
                assumed = age > 0.30 or not track.moving or abs(transverse) < 0.40
                if assumed:
                    recent_pass = (self.last_pass_position is not None
                                   and np.linalg.norm(position - self.last_pass_position) < 2.5)
                    if (recent_pass or len(track.history) < 2 or age <= 0.10
                            or ahead < 0.90 or not 0.55 < abs(side_distance) < 1.40):
                        continue
                    # 侧方车形回波短暂被遮挡时，预留其切入路线的空间。
                    transverse = -1.5 * np.sign(side_distance)
                    crossing_velocity = transverse * lateral
                if not assumed:
                    relative += crossing_velocity * age
                when, gap = closest_approach(relative, reference - crossing_velocity, self.horizon)
                if 0.06 < when and gap < self.margin + 0.18:
                    threats.append((when, track, -np.sign(transverse) * lateral, crossing_velocity, assumed))
            if threats:
                _, track, away, crossing_velocity, assumed = min(threats, key=lambda item: item[0])
                self.maneuver = Pass(track, position.copy(), forward, away, now + self.hold_time,
                                     crossing_velocity.copy(), now, assumed, track.position.copy())
        return self.maneuver

    def choose_velocity(self, position, maneuver, speed, measured, now, limit_velocity):
        # 与 Nav2 前进方向一致，横移到来车尾迹一侧。常速预测用于候选排序；
        # 实际速度过渡也纳入检查，避免把瞬时改变方向当成已经让开。
        offset = float((position - maneuver.origin) @ maneuver.away)
        lateral_speed = np.clip(3.0 * (self.offset - offset), 0.0, 1.65)
        obstacle, track_velocity = maneuver.obstacle(now)
        relative = obstacle - position
        times = np.linspace(0.08, self.horizon, 12)[:, None]
        ramp = 0.20
        during_ramp = np.minimum(times, ramp)
        initial = during_ramp - during_ramp**2 / (2 * ramp)
        for forward_fraction in (1.0, 0.70, 0.45, 0.20, 0.0):
            for lateral_fraction in (1.0, 0.60, 0.0):
                target = (forward_fraction * speed * maneuver.forward
                          + lateral_fraction * lateral_speed * maneuver.away)
                target = limit_velocity(target)
                positions = measured * initial + target * (times - initial)
                separations = np.linalg.norm(relative + times * track_velocity - positions, axis=1)
                if float(separations.min()) >= self.margin:
                    return target
        return np.zeros(2)
