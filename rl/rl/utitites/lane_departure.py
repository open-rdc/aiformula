from dataclasses import dataclass
from typing import Optional, Tuple

from rl.utitites.lane_kf import LineKalmanFilter, LostEvent
from rl.utitites.lane_observation import ObserverConfig

NONE = 0
LEFT_DEPARTURE = -1
RIGHT_DEPARTURE = 1
ANOMALY = 2
LANE_CHENGE_TO_LEFT = -3
LANE_CHENGE_TO_RIGHT = 3
# 中央線をまたいだ（新しいレーンの線が見えたらレーン変更を確定する）
CROSSED_TO_LEFT = -4
CROSSED_TO_RIGHT = 4
# 左右どちらのフィルタも白線を追えていない
NO_LINES = 5
# NO_LINES が no_lines_timeout 続いた（白線観測をリセットし、学習側はエピソードを終了する）
NO_LINES_RESET = 6


@dataclass
class DepartureConfig:
    min_track_time: float = 0.005
    edge_margin: float = 30.0
    # レーン変更（±3）と判定するのに必要な追跡時間 [s]。これより短い追跡の線を見失ってもレーン変更にしない
    # （レーン変更の直後は、またいだ線を新しいフィルタが一瞬捕まえてすぐ見失い、逆向きのレーン変更と誤判定するため）
    min_lane_change_track_time: float = 0.005
    # 中央線をまたいだあと、移った側のフィルタが新しく線を捕まえて、この時間 [s] 追えたらレーン変更を確定する
    lane_change_confirm_time: float = 0.005
    # 中央線をまたいでからこの時間 [s] 内に確定しなければ、レーン変更の候補を取り消す（レーンは変えない）
    lane_change_timeout: float = 10.0
    # 確定に使う新しい線の位置: 移った側のフィルタの線が、画面の端から lane_change_edge_zone [px] 以内にあること
    # （右へ移ったなら右のフィルタが右端付近、左へなら左のフィルタが左端付近 = 新しいレーンの外側の線）
    # 右へ移りかけて戻ったときに、右のフィルタが中央寄りで中央線を捕まえ直しても確定しないようにするため
    lane_change_edge_zone: float = 100.0
    # 端付近を判定する行 [px]。線（x = x_ref + slope * (y - y_ref)）をこの行まで延ばした x で判定する
    # 356 は画像（640x360）の下端付近。ROI の外でもよい
    lane_change_zone_y: float = 356.0
    # 左右どちらのフィルタも白線を追えていない状態がこの時間 [s] 続いたら NO_LINES_RESET を返してリセットする
    no_lines_timeout: float = 5.0


class DepartureDetector:
    def __init__(self, config: DepartureConfig, observer_config: ObserverConfig, current_state: int):
        self.cfg = config
        self.obs_cfg = observer_config
        self.current_state = current_state
        # 中央線をまたいで、確定を待っているレーン変更: (向き LANE_CHENGE_TO_LEFT/RIGHT, 中央線を最後に検出できた時刻 [s])。なければ None
        self.pending: Optional[Tuple[int, float]] = None
        # 左右どちらのフィルタも白線を追えなくなった時刻 [s]。追えているときは None
        self.no_lines_since: Optional[float] = None

    def reset(self, current_state: int):
        self.current_state = current_state
        self.pending = None
        self.no_lines_since = None

    def bottom_x(self, event: LostEvent, height: int) -> float:
        y_bottom = min(self.obs_cfg.y_end, height) - 1
        x_ref, slope = event.state
        return float(x_ref + slope * (y_bottom - self.obs_cfg.y_ref))

    def check(self, left: Optional[LostEvent], right: Optional[LostEvent], width: int, height: int,
              left_kf: LineKalmanFilter, right_kf: LineKalmanFilter, stamp: float) -> int:
        no_lines = not left_kf.initialized and not right_kf.initialized
        if not no_lines:
            self.no_lines_since = None
        elif self.no_lines_since is None:
            self.no_lines_since = stamp
        if any(e is not None and e.reason == 'dt' for e in (left, right)):
            return ANOMALY
        left = left if self._long_lost(left) else None
        right = right if self._long_lost(right) else None
        if left is not None and right is not None:
            return ANOMALY
        m = self.cfg.edge_margin
        left_inside = left is not None and self.bottom_x(left, height) > m
        right_inside = right is not None and self.bottom_x(right, height) < width - 1 - m
        if left_inside and self.current_state == 1:
            print("left departure")
            self.reset(1)
            return LEFT_DEPARTURE
        if right_inside and self.current_state == 0:
            print("right departure")
            self.reset(1)
            return RIGHT_DEPARTURE
        # 中央線を内側で見失った（またいだ）だけではまだレーン変更にしない。新しいレーンの線が見えるまで待つ
        # 保留の開始時刻は、見失いと判定した今ではなく、中央線を最後に検出できた時刻にする
        # （見失い判定まで max_lost_frames 分待つ間に、反対側のフィルタが中央線を捕まえ始めていることがあるため）
        if left_inside and self.current_state == 0 and left.track_time >= self.cfg.min_lane_change_track_time:
            print("crossed center line to left: 新しい線が見えたら左レーンに変更")
            self.pending = (LANE_CHENGE_TO_LEFT, stamp - left.lost_time)
            return CROSSED_TO_LEFT
        if right_inside and self.current_state == 1 and right.track_time >= self.cfg.min_lane_change_track_time:
            print("crossed center line to right: 新しい線が見えたら右レーンに変更")
            self.pending = (LANE_CHENGE_TO_RIGHT, stamp - right.lost_time)
            return CROSSED_TO_RIGHT
        result = self._confirm_pending(left_kf, right_kf, stamp, width)
        if result == NONE and no_lines:
            if stamp - self.no_lines_since >= self.cfg.no_lines_timeout:
                print(f"no lines for {self.cfg.no_lines_timeout:.1f}s: reset")
                self.reset(1)
                return NO_LINES_RESET
            return NO_LINES
        return result

    def _confirm_pending(self, left_kf: LineKalmanFilter, right_kf: LineKalmanFilter, stamp: float,
                         width: int) -> int:
        if self.pending is None:
            return NONE
        direction, since = self.pending
        elapsed = stamp - since
        if elapsed > self.cfg.lane_change_timeout:
            print(f"lane change cancelled: {self.cfg.lane_change_timeout:.1f}s 内に新しい線が見えなかった")
            self.pending = None
            return NONE
        # 移った側のフィルタで、新しいレーンの外側の線が見えたら確定する
        #   右へ移った: 右のフィルタが右端付近 / 左へ移った: 左のフィルタが左端付近
        edge = self.cfg.lane_change_edge_zone
        if direction == LANE_CHENGE_TO_RIGHT:
            side, kf, in_edge = 'R', right_kf, (lambda x: x >= width - 1 - edge)
        else:
            side, kf, in_edge = 'L', left_kf, (lambda x: x <= edge)
        if (self._new_track(kf, elapsed) and kf.age_at_update >= self.cfg.lane_change_confirm_time
                and in_edge(self._zone_x(kf))):
            print(("lane change to right" if direction == LANE_CHENGE_TO_RIGHT else "lane change to left")
                  + f" (new track: {side} x={self._zone_x(kf):.0f})")
            self.reset(0 if direction == LANE_CHENGE_TO_RIGHT else 1)
            return direction
        return NONE

    def _zone_x(self, kf: LineKalmanFilter) -> float:
        """線を lane_change_zone_y の行まで延ばしたときの x"""
        x_ref, slope = kf.s
        return float(x_ref + slope * (self.cfg.lane_change_zone_y - self.obs_cfg.y_ref))

    @staticmethod
    def _new_track(kf: LineKalmanFilter, elapsed: float) -> bool:
        """中央線をまたいだあとに捕まえ始めた線か（またぐ前から追っていた線は除く）"""
        return kf.initialized and kf.age <= elapsed + 1e-6

    def _long_lost(self, event: Optional[LostEvent]) -> bool:
        return event is not None and event.reason == 'lost' and event.track_time >= self.cfg.min_track_time
