from dataclasses import dataclass
from typing import Optional

import numpy as np

from rl.utitites.lane_observation import LineObservation, LinePrior


@dataclass
class KalmanConfig:
    q_x: float = 4000.0         # x の予測の不確かさの増え方 [px²/s]（大きいほど速い動きに追従）
    q_slope: float = 0.5        # 傾きの予測の不確かさの増え方 [1/s]
    gate_chi2: float = 30.0     # 観測を捨てるずれの基準（マハラノビス距離²）
    max_lost_frames: int = 10   # この回数続けて観測がなければ見失い
    max_sigma_x: float = 60.0   # x の標準偏差がこれを超えたら見失い [px]
    max_dt: float = 0.5         # フレーム間隔がこれを超えたらリセット [s]
    motion_window: float = 0.3  # 動きの向きを見るときに比べる過去の状態の古さ [s]


@dataclass
class LostEvent:
    reason: str
    state: np.ndarray
    track_time: float
    lost_time: float = 0.0                       # 最後に検出してから見失い判定までの時間 [s]
    prev_state: Optional[np.ndarray] = None      # motion_window 以上前の [x_ref, slope]（なければ None）


class LineKalmanFilter:
    def __init__(self, config: KalmanConfig = KalmanConfig()):
        self.cfg = config
        self.event: Optional[LostEvent] = None
        self.s = None
        self.reset()

    def reset(self, reason: Optional[str] = None):
        if reason is not None and self.initialized:
            self.event = LostEvent(reason, self.s.copy(), self.age_at_update, self.age - self.age_at_update,
                                   self._past_state())
        self.s: Optional[np.ndarray] = None
        self.P: Optional[np.ndarray] = None
        self.s_init: Optional[np.ndarray] = None  # 捕まえ始めたときの [x_ref, slope]
        self.lost_frames = 0
        self.age = 0.0
        self.age_at_update = 0.0
        self.history = []  # 更新した時刻（age）と状態 [x_ref, slope] の履歴（古いものは捨てる）

    def _record(self):
        self.history.append((self.age_at_update, self.s.copy()))
        keep = self.age_at_update - 2.0 * self.cfg.motion_window
        while len(self.history) > 2 and self.history[1][0] <= keep:
            self.history.pop(0)

    # motion_window 以上前の状態（なければ一番古い状態、それもなければ None）
    def _past_state(self) -> Optional[np.ndarray]:
        older = [s for age, s in self.history if age <= self.age_at_update - self.cfg.motion_window]
        if older:
            return older[-1].copy()
        if len(self.history) >= 2 and self.history[0][0] < self.age_at_update:
            return self.history[0][1].copy()
        return None

    # other の線を引き継ぐ（other は空になる）
    def take_over(self, other: 'LineKalmanFilter'):
        self.s, self.P, self.s_init = other.s, other.P, other.s_init
        self.lost_frames, self.age, self.age_at_update = other.lost_frames, other.age, other.age_at_update
        self.history = other.history
        other.reset()

    def pop_event(self) -> Optional[LostEvent]:
        event, self.event = self.event, None
        return event

    @property
    def initialized(self) -> bool:
        return self.s is not None

    def predict(self, dt: float):
        if not self.initialized:
            return
        if dt < 0.0 or dt > self.cfg.max_dt:
            self.reset('dt')
            return
        self.age += dt
        self.P = self.P + np.diag([self.cfg.q_x, self.cfg.q_slope]) * dt
        if np.sqrt(self.P[0, 0]) > self.cfg.max_sigma_x:
            self.reset('diverged')

    def update(self, obs: LineObservation) -> bool:
        if not obs.valid:
            self._miss()
            return False
        z = np.array([obs.x_ref, obs.slope])
        R = np.diag([obs.var_x, obs.var_slope])
        if not self.initialized:
            self.s, self.P = z, R
            self.s_init = z.copy()
            self.lost_frames = 0
            self._record()
            return True

        innovation = z - self.s
        S = self.P + R
        if innovation @ np.linalg.solve(S, innovation) > self.cfg.gate_chi2:
            self._miss()
            return False
        K = self.P @ np.linalg.inv(S)
        self.s = self.s + K @ innovation
        I_K = np.eye(2) - K
        self.P = I_K @ self.P @ I_K.T + K @ R @ K.T
        self.lost_frames = 0
        self.age_at_update = self.age
        self._record()
        return True

    def _miss(self):
        if not self.initialized:
            return
        self.lost_frames += 1
        if self.lost_frames > self.cfg.max_lost_frames:
            self.reset('lost')

    def prior(self) -> Optional[LinePrior]:
        if not self.initialized:
            return None
        return LinePrior(float(self.s[0]), float(self.s[1]), float(np.sqrt(self.P[0, 0])))

    def to_list(self):
        if not self.initialized:
            return [0.0, float('nan'), float('nan'), float('inf'), float('inf')]
        return [1.0, float(self.s[0]), float(self.s[1]), float(self.P[0, 0]), float(self.P[1, 1])]
