import math
# import subprocess  # Gazebo の車リセット（ign service）で使う
import threading
import time

import gymnasium as gym
from gymnasium import spaces
import numpy as np
import cv2
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, TwistWithCovarianceStamped
from sensor_msgs.msg import Image, NavSatFix, NavSatStatus
from std_msgs.msg import Bool, Float32MultiArray, Float64, Int8
from std_msgs.msg import Empty as EmptyMsg  # std_srvs.srv.Empty と名前が衝突するので別名
from steered_drive_msg.msg import SteeredDrive
from cv_bridge import CvBridge
from dataclasses import dataclass
from typing import Optional, Tuple
from std_srvs.srv import Empty

from rl.utitites.lane_departure import (CROSSED_TO_LEFT, CROSSED_TO_RIGHT, LANE_CHENGE_TO_LEFT, LANE_CHENGE_TO_RIGHT,
                                        NO_LINES_RESET)
from rl.utitites.topomap import TopoMap, TopoProgress, load_map_frame

@dataclass
class EnvConfig:
    # ---- 環境 ----
    sim: bool = True
    topomap_path: Optional[str] = None
    max_velocity: float = 6.0                   # 速度の指令の上限 [m/s]
    max_steering_deg: float = 15.0              # 舵角の指令の上限 [deg]
    world_name: str = 'car_world'
    model_name: str = 'ai_car1'
    start_pose: Tuple[float, float, float, float] = (0.5, 0.3, 0.0, -1.5)  # Gazebo のリセット位置 (x, y, z, yaw)
    settle_sec: float = 1.0                     # リセット後に待つ時間 [s]
    auto_reset: bool = False
    max_episode_sec: float = 300.0              # エピソードの最長時間 [s]（超えたら打ち切り）
    obs_debug_image: bool = True                # 観測に /lane_observation/debug を足して 6 チャンネルにする
    control_period_sec: float = 0.05            # 1 ステップの時間 [s]
    caster_topic: str = '/caster_orientation'   # 従動輪の向きのトピック（観測に入れる。なければ 0）
    reward_log_period: float = 1.0              # 報酬をログに出す間隔 [s]（0 以下で出さない）
    # ---- 報酬: 毎ステップ ----
    image_center_x: float = 320.0               # 白線の近さを測るカメラ中央の列 [px]
    center_dist_d0: float = 320.0               # 中央からこれ以上離れていれば近さ 0 [px]
    velocity_reward_k: float = 0.008            # 速度 [m/s] あたり
    lane_penalty_k: float = 0.0                 # 白線の近さ (0〜1) あたり（引く）
    stop_velocity: float = 3.0                  # これ未満の速度 [m/s] なら停止の罰
    stop_penalty: float = -0.05                 # 停止の罰
    lane_stay_reward_k_left: float = 0.04       # 左レーンにいる報酬（滞在時間に比例、lane_stay_full_sec で最大）
    lane_stay_reward_k_right: float = -0.03     # 右レーンにいる報酬
    lane_stay_full_sec: float = 0.5             # 滞在の報酬が最大になる時間 [s]
    steer_change_penalty_k: float = 0.2         # 舵角の指令の変化² あたりの罰（くねくね走行を抑える）
    # ---- 報酬: イベントごと ----
    lane_change_penalty: float = -0.40          # 右へのレーン変更（+3）
    lane_change_reward_left: float = 0.01       # 左へのレーン変更（-3）
    crossing_penalty: float = -0.10             # 右への候補（+4）
    crossing_reward_left: float = 0.0001        # 左への候補（-4）
    departure_penalty: float = -0.20            # 脱線（終了）
    intervention_penalty: float = -0.20         # 手動に切り替え（終了）
    no_lines_penalty: float = -0.30             # 白線を一定時間追えない（/lane_departure が 6）
    # ---- トポロジカルマップ（topomap_path があるときだけ）----
    gnss_topic: Optional[str] = None            # None ならシムは /navsat、実機は /vectornav/gnss
    topomap_progress_k: float = 0.04            # 目標ノードに 1 m 近づくごと（遠ざかれば負）
    topomap_reach_bonus: float = 0.2            # 目標ノードに到達
    topomap_lap_bonus: float = 200.0            # 1 周（route の全ノードを回って最初のノードに戻った）
    topomap_reach_radius: float = 2.5           # 到達とみなす距離 [m]
    topomap_pass_lateral: float = 6.0           # 通り過ぎで到達とみなす横のずれ [m]
    topomap_route: Optional[Tuple[int, ...]] = None  # 回るノードの順（None なら 0→1→2→3→4）
    topomap_reverse: bool = False               # way の向きを逆にする
    topomap_max_jump: float = 5.0               # 1 回の GNSS でこれ以上動いたら飛びとみなす [m]
    topomap_offset_x: float = 0.0               # シムとマップのずれの補正 [m]
    topomap_offset_y: float = 0.0

class AiformulaEnv(gym.Env[np.ndarray, np.ndarray]):
    # 画像以外の観測の数
    VEC_DIM = 5
    metadata = {"render_modes": [], "render_fps": 50}

    def __init__(self, config: Optional[EnvConfig] = None):
        super().__init__()

        self.config = config if config is not None else EnvConfig()
        self.max_velocity = self.config.max_velocity
        self.max_steering_rad = np.deg2rad(self.config.max_steering_deg)

        if not rclpy.ok():
            rclpy.init()
        
        self.node = rclpy.create_node('gym_gazebo_bridge_node')
        self.cv_bridge = CvBridge()

        self.action_space = spaces.Box(
            low=np.array([-1.0, -1.0], dtype=np.float32),
            high=np.array([1.0, 1.0], dtype=np.float32),
            dtype=np.float32
        )

        self.observation_space = spaces.Box(
            low=0.0, 
            high=255.0, 
            shape=(6 if self.config.obs_debug_image else 3, 84, 84),
            dtype=np.float32
        )

        self.cmd_publisher = self.node.create_publisher(SteeredDrive, '/cmd_vel', 10)
        self.reset_client = self.node.create_client(Empty, '/lane_observation/reset')
        # Unity の車リセット用
        self.sim_reset_publisher = self.node.create_publisher(EmptyMsg, '/sim/reset', 10)

        # 報酬の内訳（デバッグ用）
        self.reward_publisher = self.node.create_publisher(Float32MultiArray, '/rl/reward', 10)
        self.episode_reward = 0.0
        self.last_reward_log = -math.inf

        self.latest_image = np.zeros((3, 84, 84), dtype=np.float32)
        self.image_subscriber = self.node.create_subscription(
            Image, 
            '/zed/zed_node/rgb/image_rect_color',
            self._image_callback,
            qos_profile_sensor_data
        )
        # /lane_observation/debug の画像（届くまでは黒）
        self.latest_debug_image = np.zeros((3, 84, 84), dtype=np.float32)
        if self.config.obs_debug_image:
            self.debug_image_subscriber = self.node.create_subscription(
                Image, '/lane_observation/debug', self._debug_image_callback, qos_profile_sensor_data)

        self.current_velocity = 0.0
        self.current_angular = 0.0
        self.last_action = np.zeros(2, dtype=np.float32)  # 前のステップの行動 [舵角, 速度]
        self.caster_angle = 0.0       # 従動輪の向き [rad]
        self.caster_received = False  # 従動輪の向きを一度でも受け取ったか

        self.lane_closeness = (0.0, 0.0)
        self.lane_state_subscriber = self.node.create_subscription(
            Float32MultiArray,
            '/lane_state',
            self._lane_state_callback,
            qos_profile_sensor_data
        )

        self.vectornav_velocity_subscriber = self.node.create_subscription(
            TwistWithCovarianceStamped, 
            '/vectornav/velocity_body', 
            self._vectornav_velocity_callback,
            qos_profile_sensor_data
        )
        self.caster_subscriber = self.node.create_subscription(
            Float64, self.config.caster_topic, self._caster_callback, 10)

        self.departure = 0
        self.lane_changes = 0          # エピソード中に確定したレーン変更の回数
        self.lane_changes_counted = 0  # そのうち報酬に入れた回数
        # 向きごとの回数（step で差を取る）
        self.lane_changes_left = self.lane_changes_left_counted = 0    # 左へのレーン変更（-3）
        self.lane_changes_right = self.lane_changes_right_counted = 0  # 右へのレーン変更（+3）
        self.crossings = self.crossings_counted = 0                    # 中央線をまたいだ回数（±4）
        self.crossings_left = self.crossings_left_counted = 0          # そのうち左への候補（-4）
        self.crossings_right = self.crossings_right_counted = 0        # そのうち右への候補（+4）
        self.lane_since = time.monotonic()  # 今のレーンに入った時刻
        self.current_lane = 1  # 今のレーン（1=左, 0=右）
        self.departure_subscriber = self.node.create_subscription(
            Int8,
            '/lane_departure',
            self._departure_callback,
            10
        )

        # トポロジカルマップ
        self.topo: Optional[TopoProgress] = None
        self.gnss_xy: Optional[Tuple[float, float]] = None
        self.gnss_count = 0       # 受け取った GNSS の数
        self.gnss_used = 0        # そのうち報酬に使った数
        if self.config.topomap_path:
            frame = load_map_frame(self.config.topomap_offset_x, self.config.topomap_offset_y)
            self.map_frame = frame
            topomap = TopoMap(self.config.topomap_path, frame, self.config.topomap_reverse)
            self.topo = TopoProgress(topomap, self.config.topomap_reach_radius, self.config.topomap_max_jump,
                                     list(self.config.topomap_route) if self.config.topomap_route else None,
                                     self.config.topomap_pass_lateral)
            route_idx = [topomap.index[i] for i in self.topo.route]
            for a, b in zip(self.topo.route, self.topo.route[1:] + self.topo.route[:1]):
                if b not in topomap.successors.get(a, set()):
                    self.node.get_logger().warn(
                        f'topomap_route の {topomap.index[a]}→{topomap.index[b]} は地図の辺にありません（直線で結びます）')
            gnss_topic = self.config.gnss_topic or ('/navsat' if self.config.sim else '/vectornav/gnss')
            self.gnss_subscriber = self.node.create_subscription(
                NavSatFix, gnss_topic, self._gnss_callback, qos_profile_sensor_data)
            self.topo_target_publisher = self.node.create_publisher(PointStamped, '/rl/topomap/target', 10)
            self.node.get_logger().info(
                f'トポロジカルマップ {self.config.topomap_path}: ノード {len(topomap.nodes)} 個、順番 {route_idx}、GNSS {gnss_topic} で報酬を出します')

        self.autonomous = False
        self.autonomous_starts = 0
        self.autonomous_subscriber = self.node.create_subscription(
            Bool, '/autonomous', self._autonomous_callback, 10)

        self.current_step = 0
        self.episode_start = time.monotonic()

        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.spin_thread.start()
        self.next_step_time = time.monotonic()

    # 観測 = (画像, [速度, ヨーレート, 前の舵角, 前の速度, 従動輪の向き])
    def _get_obs(self):
        vec = np.array([self.current_velocity / self.max_velocity,
                        self.current_angular / 1.0,                         # ヨーレートは ±1 rad/s で割る
                        self.last_action[0], self.last_action[1],           # 行動はもともと -1〜1
                        self.caster_angle / self.max_steering_rad],         # 従動輪の向きは最大舵角で割る
                       dtype=np.float32)
        if self.config.obs_debug_image:
            return np.concatenate([self.latest_image, self.latest_debug_image], axis=0), vec
        return self.latest_image, vec

    def _gnss_callback(self, msg: NavSatFix):
        if msg.status.status < NavSatStatus.STATUS_FIX:
            return
        self.gnss_xy = self.map_frame.to_map(msg.latitude, msg.longitude)
        self.gnss_count += 1

    # 新しい GNSS があれば (報酬, 到達ノード)、なければ (0, None)
    def _topomap_reward(self) -> Tuple[float, Optional[str]]:
        if self.topo is None or self.gnss_count == self.gnss_used or self.gnss_xy is None:
            return 0.0, None
        self.gnss_used = self.gnss_count
        x, y = self.gnss_xy
        progress, reached = self.topo.update(x, y)
        reward = self.config.topomap_progress_k * progress
        if reached is not None:
            reward += self.config.topomap_reach_bonus
            idx = self.topo.map.index
            self.node.get_logger().info(
                f'topomap: node {idx[reached]} に到達 (このエピソード {self.topo.reached_count} 個目) → 次の目標 node {idx[self.topo.target]}')
        if self.topo.lap_completed:
            reward += self.config.topomap_lap_bonus
            self.node.get_logger().info(
                f'topomap: 1 周しました（このエピソード {self.topo.laps} 周目）: +{self.config.topomap_lap_bonus}')
        target, _ = self.topo.target_info(x, y)
        if target is not None:
            n = self.topo.map.nodes[target]
            p = PointStamped()
            p.header.stamp, p.header.frame_id = self.node.get_clock().now().to_msg(), 'map'
            p.point.x, p.point.y = n.x, n.y
            self.topo_target_publisher.publish(p)
        return reward, reached

    def _caster_callback(self, msg: Float64):
        self.caster_angle = float(msg.data)
        self.caster_received = True

    def _reset_call(self):
        if not self.reset_client.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().warn('/lane_observation/reset が見つかりません（lane_observation が起動していない？）')
            return
        future = self.reset_client.call_async(Empty.Request())
        end = time.monotonic() + 1.0
        while not future.done() and time.monotonic() < end:
            time.sleep(0.01)

    def _departure_callback(self, msg: Int8):
        # ±1: 脱線、6: 白線なしが続いた → 終了
        if msg.data in (-1, 1, NO_LINES_RESET):
            self.departure = int(msg.data)
        elif msg.data in (LANE_CHENGE_TO_LEFT, LANE_CHENGE_TO_RIGHT):
            self.lane_changes += 1
            if msg.data == LANE_CHENGE_TO_LEFT:
                self.lane_changes_left += 1
            else:
                self.lane_changes_right += 1
            self.lane_since = time.monotonic()
            self.current_lane = 1 if msg.data == LANE_CHENGE_TO_LEFT else 0
        elif msg.data in (CROSSED_TO_LEFT, CROSSED_TO_RIGHT):
            self.crossings += 1
            if msg.data == CROSSED_TO_LEFT:
                self.crossings_left += 1
            else:
                self.crossings_right += 1

    def _autonomous_callback(self, msg: Bool):
        if msg.data and not self.autonomous:
            self.autonomous_starts += 1
        self.autonomous = bool(msg.data)

    def _wait_for_autonomous(self, require_new_start: bool):
        starts = self.autonomous_starts
        def ready():
            return self.autonomous and (not require_new_start or self.autonomous_starts > starts)
        if not ready():
            if require_new_start and self.autonomous:
                msg = 'Share で手動に切り替えて車をコースに戻し、もう一度 Share で自動にすると次のエピソードを始めます'
            else:
                msg = '車をコースに置いて Share で自動にすると次のエピソードを始めます'
            self.node.get_logger().warn(msg)
        while rclpy.ok() and not ready():
            time.sleep(0.05)

    def _publish_stop(self):
        if self.autonomous:
            self.cmd_publisher.publish(SteeredDrive())

    def _teleport_to_start(self):
        # Unity: /sim/reset で車を初期位置に戻す
        self.sim_reset_publisher.publish(EmptyMsg())

        # Gazebo 用（使うときは有効にする）
        # x, y, z, yaw = self.config.start_pose
        # req = (f'name: "{self.config.model_name}", position: {{x: {x}, y: {y}, z: {z}}}, '
        #        f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
        # cmd = ['ign', 'service', '-s', f'/world/{self.config.world_name}/set_pose',
        #        '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
        #        '--timeout', '2000', '--req', req]
        # try:
        #     result = subprocess.run(cmd, capture_output=True, text=True, timeout=5.0)
        #     ok = result.returncode == 0 and 'data: true' in result.stdout
        # except (OSError, subprocess.TimeoutExpired) as e:
        #     ok, result = False, e
        # if not ok:
        #     self.node.get_logger().error(f'車の初期位置への移動に失敗しました: {result}')

    def _spin_for(self, duration: float):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self._publish_stop()
            time.sleep(0.05)

    def _image_callback(self, msg: Image):
        cv_image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        resized = cv2.resize(cv_image, (84, 84))
        # self.latest_image = np.expand_dims(resized, axis=0).astype(np.float32)
        self.latest_image = np.ascontiguousarray(resized.transpose(2, 0, 1)).astype(np.float32)

    def _debug_image_callback(self, msg: Image):
        cv_image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        # 細い線が消えないように面積平均で縮める
        resized = cv2.resize(cv_image, (84, 84), interpolation=cv2.INTER_AREA)
        self.latest_debug_image = np.ascontiguousarray(resized.transpose(2, 0, 1)).astype(np.float32)

    def _lane_state_callback(self, msg: Float32MultiArray):
        d = msg.data
        if len(d) < 10:
            return
        # ////////// 変更: [valid, x_ref, slope, var_x, var_slope] × 左右 のうち valid と x_ref を使う
        self.lane_closeness = (self._closeness(d[0], d[1]), self._closeness(d[5], d[6]))

    # 白線の基準点がカメラ中央に近いほど 1（未検出は 0）
    def _closeness(self, valid: float, x_ref: float) -> float:
        if valid < 0.5 or not math.isfinite(x_ref):
            return 0.0
        dist = abs(x_ref - self.config.image_center_x)
        return float(np.clip(1.0 - dist / self.config.center_dist_d0, 0.0, 1.0))  # ////////// 変更

    def _vectornav_velocity_callback(self, msg: TwistWithCovarianceStamped):
        self.current_velocity = msg.twist.twist.linear.x
        self.current_angular = msg.twist.twist.angular.z

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.current_step = 0
        self.episode_reward = 0.0
        self.last_reward_log = -math.inf

        self._publish_stop()
        if self.config.sim and self.config.auto_reset:
            self._teleport_to_start()
            self._wait_for_autonomous(require_new_start=False)
        else:
            self._wait_for_autonomous(require_new_start=True)
        self._spin_for(self.config.settle_sec)
        # 車が落ち着いてから白線観測をリセット
        self._reset_call()
        self.departure = 0
        self.lane_changes = self.lane_changes_counted = 0
        self.lane_changes_left = self.lane_changes_left_counted = 0
        self.lane_changes_right = self.lane_changes_right_counted = 0
        self.crossings = self.crossings_counted = 0
        self.crossings_left = self.crossings_left_counted = 0
        self.crossings_right = self.crossings_right_counted = 0
        self.episode_start = time.monotonic()
        self.lane_since = self.episode_start
        self.current_lane = 1  # リセットで左レーンに戻る
        self.last_action = np.zeros(2, dtype=np.float32)
        if self.topo is not None:
            # 瞬間移動の前の GNSS は使わない
            self.topo.reset()
            self.gnss_used = self.gnss_count
            if self.gnss_xy is None:
                self.node.get_logger().warn('GNSS が届いていません（トポロジカルマップの報酬は 0 になります）',
                                            throttle_duration_sec=60.0)
        if not self.caster_received:
            self.node.get_logger().warn(f'従動輪の向き {self.config.caster_topic} が届いていません（観測では 0 として扱います）',
                                        throttle_duration_sec=60.0)
        self.next_step_time = self.episode_start

        info = {}
        return self._get_obs(), info

    def step(self, action: np.ndarray):
        intervened = not self.autonomous
        if not intervened:
            cmd = SteeredDrive()
            cmd.steering_angle = float(action[0]) * self.max_steering_rad
            cmd.velocity = (float(action[1]) + 1.0) / 2.0 * self.max_velocity
            self.cmd_publisher.publish(cmd)

        self.next_step_time = max(self.next_step_time + self.config.control_period_sec, time.monotonic())
        time.sleep(max(0.0, self.next_step_time - time.monotonic()))
        self.current_step += 1

        # 今の行動を次の観測の「前の行動」にする
        action = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
        steer_change = float(action[0] - self.last_action[0])  # 舵角の指令の変化
        self.last_action = action
        next_state = self._get_obs()
        terminated = bool(self.departure != 0 or intervened)
        elapsed = time.monotonic() - self.episode_start
        truncated = bool(not terminated and elapsed >= self.config.max_episode_sec)

        closeness = max(self.lane_closeness)
        velocity_term = lane_term = stop_term = penalty = lane_stay_term = steer_term = topomap_term = 0.0
        lane_stay_sec = time.monotonic() - self.lane_since
        if intervened:
            penalty, reason = self.config.intervention_penalty, '手動に切り替え'
        elif self.departure == NO_LINES_RESET:
            penalty, reason = self.config.no_lines_penalty, '白線を見失った (6)'
        elif terminated:
            penalty, reason = self.config.departure_penalty, f'脱線 ({self.departure:+d})'
        else:
            velocity_term = self.config.velocity_reward_k * self.current_velocity
            lane_term = -self.config.lane_penalty_k * closeness
            if abs(self.current_velocity) < self.config.stop_velocity:
                stop_term = self.config.stop_penalty
            if self.config.lane_stay_full_sec > 0.0:
                k = self.config.lane_stay_reward_k_left if self.current_lane == 1 else self.config.lane_stay_reward_k_right
                lane_stay_term = k * min(lane_stay_sec / self.config.lane_stay_full_sec, 1.0)
            steer_term = -self.config.steer_change_penalty_k * steer_change ** 2
            topomap_term, _ = self._topomap_reward()
            reason = '制限時間' if truncated else ''
        # 右へのレーン変更は負、左へは正の報酬
        lane_changes = self.lane_changes
        lane_changes_left, lane_changes_right = self.lane_changes_left, self.lane_changes_right
        new_left = lane_changes_left - self.lane_changes_left_counted
        new_right = lane_changes_right - self.lane_changes_right_counted
        crossings = self.crossings
        crossings_left, crossings_right = self.crossings_left, self.crossings_right
        new_crossings_left = crossings_left - self.crossings_left_counted
        new_crossings_right = crossings_right - self.crossings_right_counted
        self.crossings_counted = crossings
        self.crossings_left_counted, self.crossings_right_counted = crossings_left, crossings_right
        lane_change_term = (self.config.lane_change_penalty * new_right + self.config.lane_change_reward_left * new_left
                            + self.config.crossing_penalty * new_crossings_right
                            + self.config.crossing_reward_left * new_crossings_left)
        self.lane_changes_counted = lane_changes
        self.lane_changes_left_counted, self.lane_changes_right_counted = lane_changes_left, lane_changes_right
        reward = float(velocity_term + lane_term + stop_term + penalty + lane_change_term + lane_stay_term + steer_term
                       + topomap_term)
        self._report_reward(reward, velocity_term, lane_term, penalty, lane_change_term, stop_term, lane_stay_term,
                            steer_term, topomap_term, reason)

        info = {
            "velocity": self.current_velocity,
            "reward_velocity": velocity_term,
            "reward_lane": lane_term,
            "reward_penalty": penalty,
            "reward_stop": stop_term,
            "reward_lane_change": lane_change_term,
            "lane_changes": lane_changes,
            "lane_changes_left": lane_changes_left,
            "lane_changes_right": lane_changes_right,
            "crossings": crossings,
            "reward_lane_stay": lane_stay_term,
            "reward_steer_change": steer_term,
            "reward_topomap": topomap_term,
            "topomap_reached": self.topo.reached_count if self.topo is not None else 0,
            "topomap_laps": self.topo.laps if self.topo is not None else 0,
            "lane_stay_sec": lane_stay_sec,
            "current_lane": self.current_lane,
            "closeness_left": self.lane_closeness[0],
            "closeness_right": self.lane_closeness[1],
            "departure": self.departure,
            "intervened": intervened,
            "elapsed": elapsed,
        }

        return next_state, reward, terminated, truncated, info

    # 報酬を /rl/reward に毎ステップ、合計をログに一定間隔で出す
    def _report_reward(self, reward: float, velocity_term: float, lane_term: float, penalty: float,
                       lane_change_term: float, stop_term: float, lane_stay_term: float, steer_term: float,
                       topomap_term: float, reason: str):
        self.episode_reward += reward
        self.reward_publisher.publish(Float32MultiArray(
            data=[float(v) for v in (reward, velocity_term, lane_term, penalty, self.episode_reward, lane_change_term, stop_term,
                                     lane_stay_term, steer_term, topomap_term)]))

        period = self.config.reward_log_period
        now = time.monotonic()
        if period <= 0.0 or (not reason and now - self.last_reward_log < period):
            return
        self.last_reward_log = now
        self.node.get_logger().info(f'reward:{self.episode_reward:.2f}')

    def close(self):
        self._publish_stop()
        self.executor.shutdown()
        self.spin_thread.join(timeout=1.0)
        self.node.destroy_node()
        rclpy.shutdown()
        super().close()