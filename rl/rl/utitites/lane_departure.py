import math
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
# 中央線をまたいだ（候補）
CROSSED_TO_LEFT = -4
CROSSED_TO_RIGHT = 4
# 左右どちらのフィルタも白線を追えていない
NO_LINES = 5
# NO_LINES が no_lines_timeout 続いた
NO_LINES_RESET = 6


@dataclass
class DepartureConfig:
    # ---- 脱線 ----
    min_track_time: float = 0.0001                  # 見失いを判定に使う線の最短追跡時間 [s]
    edge_margin: float = 60.0                       # 画面の端からこれ以内で見失った線は、端から出ただけとみなす [px]
    departure_min_motion: float = 0.0               # 脱線: 見失う直前に脱線の向きへこれより大きく動いていたこと [px]
    no_lines_timeout: float = 1.5                   # 左右とも線がない状態がこれだけ続いたら NO_LINES_RESET [s]
    manual_outer_slope: float = 3.0                 # 手動切替後: 外側のフィルタがこの傾き以上の線を捕まえるまで脱線を出さない
    manual_grace_time: float = 3.0                  # 手動切替後: 脱線を出さない最長時間 [s]
    # ---- レーン変更の候補（±4）----
    min_lane_change_track_time: float = 0.0001      # 候補にする中央線の最短追跡時間 [s]
    lane_change_lost_zone: float = 200.0            # 見失った中央線の下端 x が画面中央からこれ以内なら候補 [px]
    lane_change_cross_max_slope: float = 1.5        # 見失った中央線の傾きの大きさがこれ以下なら候補（車の近く）
    lane_change_cross_row: float = 260.0            # 中央線と進む先の交点の行がこれより下なら候補（旋回しながらまたぐ。1e9 で無効）
    lane_change_min_motion: float = -10.0           # 見失う直前に中央線がまたぐ向きへこれより大きく動いていたこと [px]
    lane_change_same_line_slope: float = 1.0        # 左右のフィルタの傾きの差がこれ以下 = 同じ線を追っている（中央線側を捨てる）
    lane_change_timeout: float = 15.0               # 候補からこの時間内に確定しなければ取り消す [s]
    # ---- 確定（±3）: A 中央線が越えた / B 反対側が中央線を捕まえ直した / C 外側の線を捕まえた ----
    lane_change_confirm_time: float = 0.0           # 確定に使う新しい線の最短追跡時間 [s]
    lane_change_min_slope: float = 0.2              # A: 中央線の傾きが反対向きにこれ以上（0.2 ≒ 11 cm 越えた）
    lane_change_center_zone: float = 300.0          # B: 画面中央からこれ以内で捕まえた [px]
    lane_change_edge_confirm: bool = True           # C を使う
    lane_change_edge_zone: float = 310.0            # C: 新しい線が画面の端からこれ以内 [px]
    lane_change_zone_y: float = 260.0               # B/C の位置を判定する行 [px]
    lane_change_lost_max_slope: float = 10.0        # C: 候補にしたときの中央線の傾きの大きさがこれ以下
    lane_change_new_line_slope: float = 2.0         # C: 新しい線の傾きが中央線よりこれ以上外側（隣の線で約 3.6）
    lane_change_new_line_motion: float = 0.0        # B/C: 右へ移るとき、新しい線の傾きが移る向きにこれより大きく変化（-1e9 で見ない）
    lane_change_new_line_motion_left: float = 0.0   # B/C: 左へ移るときの同上
    lane_change_cancel_motion: float = 0.2          # B/C: 戻る向きにこれより大きく変化したら候補を中止


class DepartureDetector:
    def __init__(self, config: DepartureConfig, observer_config: ObserverConfig, current_state: int):
        self.cfg = config
        self.obs_cfg = observer_config
        self.current_state = current_state
        # 確定待ちの候補: (向き, 中央線を最後に検出した時刻, その傾き) / None
        self.pending: Optional[Tuple[int, float, float]] = None
        # 左右とも線を追えなくなった時刻（追えていれば None）
        self.no_lines_since: Optional[float] = None
        self.manual_since: Optional[float] = None  # 手動で切り替えた時刻（外側の線を確かめたら None）

    def reset(self, current_state: int):
        self.current_state = current_state
        self.pending = None
        self.no_lines_since = None
        self.manual_since = None

    # 手動でレーンを切り替える
    def set_lane(self, current_state: int, stamp: float):
        self.reset(current_state)
        self.manual_since = stamp

    # 手動切替のあと、外側の線を確かめるまで True（脱線にしない）
    def _manual_hold(self, left_kf: LineKalmanFilter, right_kf: LineKalmanFilter, stamp: float) -> bool:
        if self.manual_since is None:
            return False
        sign, outer_kf, center_kf = (1.0, right_kf, left_kf) if self.current_state == 0 else (-1.0, left_kf, right_kf)
        slope = sign * outer_kf.s[1] if outer_kf.initialized else 0.0
        if slope >= self.cfg.manual_outer_slope or stamp - self.manual_since > self.cfg.manual_grace_time:
            self.manual_since = None
            return False
        if slope <= -self.cfg.lane_change_min_slope:  # 中央線をまたいだ。中央線側のフィルタに渡す
            center_kf.take_over(outer_kf)
        return True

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
        manual_hold = self._manual_hold(left_kf, right_kf, stamp)
        m = self.cfg.edge_margin
        left_inside = left is not None and self.bottom_x(left, height) > m
        right_inside = right is not None and self.bottom_x(right, height) < width - 1 - m
        # 両方見失っても、片方が端から出ただけならもう片方で判定
        if left is not None and right is not None and left_inside == right_inside:
            # 中央線が中央付近で見失われたときだけ候補にする
            if left_inside and self.current_state == 1 and self._crossing_lost(right, -1.0, width, height) \
                    and not self._waiting(LANE_CHENGE_TO_RIGHT):
                self.pending = self._lost_pending(LANE_CHENGE_TO_RIGHT, right, stamp)
            elif left_inside and self.current_state == 0 and self._crossing_lost(left, 1.0, width, height) \
                    and not self._waiting(LANE_CHENGE_TO_LEFT):
                self.pending = self._lost_pending(LANE_CHENGE_TO_LEFT, left, stamp)
            else:
                return ANOMALY
            if abs(self.pending[2]) <= self.cfg.lane_change_lost_max_slope:  # 中央線の近くで見失った
                return CROSSED_TO_RIGHT if self.current_state == 1 else CROSSED_TO_LEFT
            return ANOMALY
        # 脱線は線が脱線の向きに動いていたときだけ（左脱線なら左の線が右へ）
        if left_inside and self.current_state == 1 and not manual_hold \
                and self._moving(left, 1.0, height, self.cfg.departure_min_motion):
            print("left departure")
            self.reset(1)
            return LEFT_DEPARTURE
        if right_inside and self.current_state == 0 and not manual_hold \
                and self._moving(right, -1.0, height, self.cfg.departure_min_motion):
            print("right departure")
            self.reset(1)
            return RIGHT_DEPARTURE
        result = self._confirm_center(left_kf, right_kf, stamp, width)
        if result != NONE:
            return result
        # 中央線を見失ったら候補（±4）にして確定を待つ
        # 候補の開始時刻は中央線を最後に検出した時刻
        if left_inside and self.current_state == 0 and left.track_time >= self.cfg.min_lane_change_track_time \
                and self._crossing_lost(left, 1.0, width, height) and not self._waiting(LANE_CHENGE_TO_LEFT):
            print("crossed center line to left: 右のフィルタが中央付近で中央線を捕まえたら左レーンに変更")
            self.pending = self._lost_pending(LANE_CHENGE_TO_LEFT, left, stamp)
            return CROSSED_TO_LEFT
        if right_inside and self.current_state == 1 and right.track_time >= self.cfg.min_lane_change_track_time \
                and self._crossing_lost(right, -1.0, width, height) and not self._waiting(LANE_CHENGE_TO_RIGHT):
            print("crossed center line to right: 左のフィルタが中央付近で中央線を捕まえたら右レーンに変更")
            self.pending = self._lost_pending(LANE_CHENGE_TO_RIGHT, right, stamp)
            return CROSSED_TO_RIGHT
        result = self._confirm_pending(left_kf, right_kf, stamp, width)
        if result == NONE and no_lines:
            if stamp - self.no_lines_since >= self.cfg.no_lines_timeout:
                print(f"no lines for {self.cfg.no_lines_timeout:.1f}s: reset")
                self.reset(1)
                return NO_LINES_RESET
            return NO_LINES
        return result

    # 中央線が中央を越えたら ±4、さらに越えたら（A/B）±3
    def _confirm_center(self, left_kf: LineKalmanFilter, right_kf: LineKalmanFilter, stamp: float,
                        width: int) -> int:
        # 左レーンでは右のフィルタが中央線（右へ移ると傾きが負へ）
        if self.current_state == 1:
            direction, center_kf, other_kf, sign = LANE_CHENGE_TO_RIGHT, right_kf, left_kf, -1.0
        else:
            direction, center_kf, other_kf, sign = LANE_CHENGE_TO_LEFT, left_kf, right_kf, 1.0
        tracked = center_kf.initialized and center_kf.lost_frames == 0
        if tracked and other_kf.initialized and other_kf.lost_frames == 0 and center_kf.age < other_kf.age \
                and abs(float(center_kf.s[1] - other_kf.s[1])) <= self.cfg.lane_change_same_line_slope:
            # 中央線のフィルタが反対側の線に乗り移った
            print("both filters on the same line: 中央線のフィルタを捨てて探し直す")
            center_kf.reset()
            return NONE
        side = sign * center_kf.s[1] if tracked else 0.0   # 正: 中央線を越えた側 / 負: まだ今のレーン側
        waiting = self._waiting(direction)
        # またいだあとに捕まえ直した線か（戻った証拠にはしない）
        recaptured = waiting and self._new_track(center_kf, stamp - self.pending[1])
        if tracked and waiting and not recaptured and side <= -self.cfg.lane_change_min_slope:
            self.pending = None  # 越えかけて戻った
            waiting = False
        if tracked and side > 0.0 and (not waiting or recaptured):
            # 越えた瞬間は ±4 だけ、確定は次のフレーム以降
            print("crossed center line to " + ("right" if direction == LANE_CHENGE_TO_RIGHT else "left"))
            self.pending = (direction, stamp, float(center_kf.s[1]))
            return CROSSED_TO_RIGHT if direction == LANE_CHENGE_TO_RIGHT else CROSSED_TO_LEFT
        if self._crossed_center(center_kf, sign):
            x = self._zone_x(center_kf)
            # 中央線は反対側のフィルタへ。元のフィルタは外側の線を探す
            # （追い続けると、見失ったときに脱線と誤判定する）
            other_kf.take_over(center_kf)
        elif self._recaptured_center(other_kf, sign, direction, stamp, width):
            x = self._zone_x(other_kf)
        else:
            return NONE
        print(("lane change to right" if direction == LANE_CHENGE_TO_RIGHT else "lane change to left")
              + f" (center line x={x:.0f})")
        self.reset(0 if direction == LANE_CHENGE_TO_RIGHT else 1)
        return direction

    # 中央線の見失い方が、またいだと言えるか
    def _crossing_lost(self, event: LostEvent, sign: float, width: int, height: int) -> bool:
        near = self._near_center(event, width, height) and \
            abs(float(event.state[1])) <= self.cfg.lane_change_cross_max_slope
        return (near or self._heading_cross(event, width)) and \
            self._moving(event, sign, height, self.cfg.lane_change_min_motion)

    # 線が車の進む先（画面中央の列）と交わる行（大きいほど近い）
    def _path_row(self, state, width: int) -> float:
        x_ref, slope = float(state[0]), float(state[1])
        if abs(slope) < 1e-6:
            return -math.inf
        return self.obs_cfg.y_ref + ((width - 1) / 2.0 - x_ref) / slope

    # 見失った中央線が車のすぐ先で交わっていたか
    def _heading_cross(self, event: LostEvent, width: int) -> bool:
        return self._path_row(event.state, width) >= self.cfg.lane_change_cross_row

    # 見失う直前に線が sign の向きへ min_motion [px] より動いていたか
    def _moving(self, event: LostEvent, sign: float, height: int, min_motion: float) -> bool:
        if event.prev_state is None:
            return True
        y_bottom = min(self.obs_cfg.y_end, height) - 1
        d = event.state - event.prev_state
        dx = float(d[0] + d[1] * (y_bottom - self.obs_cfg.y_ref))
        return sign * dx > min_motion

    # 見失う直前の線が画面中央の近くにあったか
    def _near_center(self, event: LostEvent, width: int, height: int) -> bool:
        return abs(self.bottom_x(event, height) - (width - 1) / 2.0) <= self.cfg.lane_change_lost_zone

    # この向きの候補（±4）を出して確定待ちか
    def _waiting(self, direction: int) -> bool:
        return self.pending is not None and self.pending[0] == direction

    # 検出中の線が sign の側へ越えているか（A）
    def _crossed_center(self, kf: LineKalmanFilter, sign: float) -> bool:
        return (kf.initialized and kf.lost_frames == 0 and kf.age_at_update >= self.cfg.lane_change_confirm_time
                and sign * kf.s[1] >= self.cfg.lane_change_min_slope)

    # 中央線を見失った直後に、反対側のフィルタが中央付近で捕まえ直したか（B）
    def _recaptured_center(self, kf: LineKalmanFilter, sign: float, direction: int, stamp: float, width: int) -> bool:
        if self.pending is None or self.pending[0] != direction or not self._crossed_center(kf, sign):
            return False
        elapsed = stamp - self.pending[1]
        if elapsed > self.cfg.lane_change_timeout or not self._new_track(kf, elapsed):
            return False
        # 端から追ってきた線は中央線ではない
        if not all(abs(self._line_x(v) - width / 2.0) <= self.cfg.lane_change_center_zone for v in (kf.s_init, kf.s)):
            return False
        return self._check_new_line_motion(kf, direction, 'center')

    # 新しい線の傾きの変化: True = 移る向き / False = 戻る向き / None = 不明
    def _new_line_motion(self, kf: LineKalmanFilter, direction: int) -> Optional[bool]:
        min_motion = (self.cfg.lane_change_new_line_motion if direction == LANE_CHENGE_TO_RIGHT
                      else self.cfg.lane_change_new_line_motion_left)
        if min_motion <= -1e8:
            return True
        past = kf._past_state()
        if past is None:
            return None  # まだ動きが分からない。次の更新を待つ
        d_slope = float(kf.s[1] - past[1])
        sign = -1.0 if direction == LANE_CHENGE_TO_RIGHT else 1.0  # 右へ移ると傾きは減る
        if sign * d_slope > min_motion:
            return True
        if sign * d_slope < -max(min_motion, self.cfg.lane_change_cancel_motion):
            return False
        return None

    # 確定してよければ True。戻る向きなら候補を中止
    def _check_new_line_motion(self, kf: LineKalmanFilter, direction: int, where: str) -> bool:
        moving = self._new_line_motion(kf, direction)
        if moving is False:
            print(("lane change to right" if direction == LANE_CHENGE_TO_RIGHT else "lane change to left")
                  + f" cancelled: 新しい線（{where}）が戻る向きに動いていた")
            self.pending = None
        return moving is True

    def _confirm_pending(self, left_kf: LineKalmanFilter, right_kf: LineKalmanFilter, stamp: float,
                         width: int) -> int:
        if self.pending is None:
            return NONE
        direction, since, lost_slope = self.pending
        elapsed = stamp - since
        if elapsed > self.cfg.lane_change_timeout:
            print(f"lane change cancelled: {self.cfg.lane_change_timeout:.1f}s 内に新しい線が見えなかった")
            self.pending = None
            return NONE
        if not self.cfg.lane_change_edge_confirm:
            return NONE
        # C: 移った側のフィルタが端付近で外側の線を捕まえたら確定
        edge = self.cfg.lane_change_edge_zone
        if direction == LANE_CHENGE_TO_RIGHT:
            side, sign, kf, other_kf, in_edge = 'R', 1.0, right_kf, left_kf, (lambda x: x >= width - 1 - edge)
        else:
            side, sign, kf, other_kf, in_edge = 'L', -1.0, left_kf, right_kf, (lambda x: x <= edge)
        if (self._new_track(kf, elapsed) and kf.age_at_update >= self.cfg.lane_change_confirm_time
                and in_edge(self._zone_x(kf))
                and abs(lost_slope) <= self.cfg.lane_change_lost_max_slope
                and sign * (kf.s[1] - lost_slope) >= self.cfg.lane_change_new_line_slope
                and self._check_new_line_motion(kf, direction, 'edge')):
            print(("lane change to right" if direction == LANE_CHENGE_TO_RIGHT else "lane change to left")
                  + f" (new track: {side} x={self._zone_x(kf):.0f})")
            if not self._new_track(other_kf, elapsed):
                other_kf.reset()  # 前のレーンの外側の線を追っていたら捨てて、中央線を探させる
            self.reset(0 if direction == LANE_CHENGE_TO_RIGHT else 1)
            return direction
        return NONE

    def _lost_pending(self, direction: int, event: LostEvent, stamp: float) -> Tuple[int, float, float]:
        slope = float(event.state[1])
        if abs(slope) > self.cfg.lane_change_cross_max_slope:
            # 斜めに向かって見失った。またぐ位置の傾きとして 0 にする
            slope = 0.0
        return direction, stamp - event.lost_time, slope

    # 線を lane_change_zone_y の行まで延ばした x
    def _zone_x(self, kf: LineKalmanFilter) -> float:
        return self._line_x(kf.s)

    def _line_x(self, state) -> float:
        x_ref, slope = state
        return float(x_ref + slope * (self.cfg.lane_change_zone_y - self.obs_cfg.y_ref))

    # 中央線をまたいだあとに捕まえ始めた線か
    @staticmethod
    def _new_track(kf: LineKalmanFilter, elapsed: float) -> bool:
        return kf.initialized and kf.age <= elapsed + 1e-6

    def _long_lost(self, event: Optional[LostEvent]) -> bool:
        return event is not None and event.reason == 'lost' and event.track_time >= self.cfg.min_track_time
