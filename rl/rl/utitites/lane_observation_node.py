import array
import os
import time
from typing import Optional

# OpenBLAS のスレッドの空回りで CPU を食うので 1 本にする（numpy / cv2 の import より前）
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import cv2
import numpy as np
import rclpy
import message_filters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray, Int8

from rl.utitites.lane_departure import (CROSSED_TO_LEFT, CROSSED_TO_RIGHT, LANE_CHENGE_TO_LEFT, LANE_CHENGE_TO_RIGHT,
                                        LEFT_DEPARTURE, NO_LINES_RESET, NONE, RIGHT_DEPARTURE, DepartureConfig,
                                        DepartureDetector)
from rl.utitites.grass_detector import GrassConfig, GrassDetector
from rl.utitites.lane_kf import KalmanConfig, LineKalmanFilter
from rl.utitites.lane_observation import LaneObserver, ObserverConfig
from std_srvs.srv import Empty, SetBool

LANE_NAMES = {1: '左レーン', 0: '右レーン'}



class LaneObservationNode(Node):
    def __init__(self):
        super().__init__('lane_observation_node')
        cfg = ObserverConfig(**{
            k: type(v)(self.declare_parameter(k, v).value) for k, v in vars(ObserverConfig()).items()
        })
        self.observer = LaneObserver(cfg)
        kf_cfg = KalmanConfig(**{
            k: type(v)(self.declare_parameter(k, v).value) for k, v in vars(KalmanConfig()).items()
        })
        self.filters = [LineKalmanFilter(kf_cfg), LineKalmanFilter(kf_cfg)]
        dep_cfg = DepartureConfig(**{
            k: type(v)(self.declare_parameter(k, v).value) for k, v in vars(DepartureConfig()).items()
        })
        current_state = 1
        self.departure = DepartureDetector(dep_cfg, cfg, current_state)
        self.last_stamp = None

        self.Qos = rclpy.qos.QoSProfile(depth=10)
        self.Qos.reliability = rclpy.qos.ReliabilityPolicy.BEST_EFFORT
        self.Qos.durability = rclpy.qos.DurabilityPolicy.VOLATILE
        self.Qos.history = rclpy.qos.HistoryPolicy.KEEP_LAST

        self.image_sub = message_filters.Subscriber(self, Image, '/perception/lane_mask', self.Qos)
        # self.imu_sub = message_filters.Subscriber(self, Imu, '/vectornav/imu', self.Qos)
        # self.odom_sub = message_filters.Subscriber(self, Odometry, '/odom', self.Qos)

        self.ts = message_filters.ApproximateTimeSynchronizer([self.image_sub], self.Qos.depth, 0.1)
        self.ts.registerCallback(self.callback)

        self.pub = self.create_publisher(Float32MultiArray, '/lane_observation', self.Qos)
        self.state_pub = self.create_publisher(Float32MultiArray, '/lane_state', self.Qos)
        self.debug_pub = self.create_publisher(Image, '/lane_observation/debug', self.Qos)
        self.departure_pub = self.create_publisher(Int8, '/lane_departure', 10)

        # 芝生判定: 車の前方下が芝生なら脱線
        grass_cfg = GrassConfig(**{
            k: type(v)(self.declare_parameter(k, v).value) for k, v in vars(GrassConfig()).items()
        })
        self.grass = GrassDetector(grass_cfg)
        self.last_camera_stamp = None
        camera_topic = str(self.declare_parameter('camera_topic', '/zed/zed_node/rgb/image_rect_color').value)
        if grass_cfg.grass_enable:
            self.camera_sub = self.create_subscription(Image, camera_topic, self._camera_callback, self.Qos)
            # [全体, 左半分, 右半分] の緑の割合（確認用）
            self.grass_pub = self.create_publisher(Float32MultiArray, '/lane_observation/grass', self.Qos)
            self.get_logger().info(f'芝生判定: 有効 ({camera_topic}, 割合 {grass_cfg.grass_ratio} 以上で脱線)')

        # 今のレーンをログに出す間隔 [s]（0 以下で変化時だけ）
        self.lane_log_period = float(self.declare_parameter('lane_log_period', 1.0).value)
        # 脱線（±1, 6）のあと、リセットかこの時間 [s] まで判定を止める（誤ったレーン変更を防ぐ）
        self.departure_hold_sec = float(self.declare_parameter('departure_hold_sec', 3.0).value)
        self.departed_at: Optional[float] = None  # 脱線を出した時刻（止めていなければ None）

        self.reset_service = self.create_service(Empty, '/lane_observation/reset', self._reset_callback)
        # レーンを指定する（true=左, false=右）。ゲームパッドの X / B から
        self.set_lane_service = self.create_service(SetBool, '/lane_observation/set_lane', self._set_lane_callback)

    # 今のレーンをログに出す（変わったときと一定間隔）
    def log_lane(self, lane_before):
        lane = self.departure.current_state
        text = f'current_lane={lane} ({LANE_NAMES.get(lane, "?")})'
        if lane != lane_before:
            self.get_logger().info(f'{text} <- {lane_before} ({LANE_NAMES.get(lane_before, "?")}) から変わりました')
        elif self.lane_log_period > 0.0:
            self.get_logger().info(text, throttle_duration_sec=self.lane_log_period)

    # 脱線のあとリセット待ちで判定を止めている間 True
    def _holding(self) -> bool:
        if self.departed_at is None:
            return False
        if time.monotonic() - self.departed_at > self.departure_hold_sec:
            self.get_logger().info(f'脱線から {self.departure_hold_sec:.1f}s たったので判定を再開します（リセットは来ませんでした）')
            self.departed_at = None
            self.departure.reset(1)
            return False
        return True

    def _start_hold(self):
        self.departed_at = time.monotonic()

    def _camera_callback(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp == self.last_camera_stamp:  # Unity は同じ画像を繰り返し送るので、新しい画像だけ見る
            return
        self.last_camera_stamp = stamp
        channels = {'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4}.get(msg.encoding)
        if channels is None:
            self.get_logger().error(f'芝生判定: 未対応の encoding です: {msg.encoding}', throttle_duration_sec=5.0)
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * channels]
        img = img.reshape(msg.height, msg.width, channels)[:, :, :3]
        if msg.encoding.startswith('rgb'):
            img = img[:, :, ::-1]
        side, ratios = self.grass.update(img)
        self.grass_pub.publish(Float32MultiArray(data=list(ratios)))
        if side is None or self._holding():
            return
        result = LEFT_DEPARTURE if side < 0 else RIGHT_DEPARTURE
        self.departure_pub.publish(Int8(data=result))
        self.get_logger().info(f'lane_departure={result}: 芝生の上に出た（緑の割合 {ratios[0]:.2f}、'
                               f'左 {ratios[1]:.2f} / 右 {ratios[2]:.2f}）')
        # 白線フィルタ側の脱線と同じく、レーン状態を左レーンに戻す
        self.departure.reset(1)
        self._start_hold()

    def _reset_callback(self, request, response):
        self.departed_at = None
        self.grass.reset()
        self.departure.reset(1)
        for kf in self.filters:
            kf.reset()  # 瞬間移動の前に追っていた線を捨てる
        self.get_logger().info('リセット: current_state=1')
        return response

    def _set_lane_callback(self, request, response):
        lane = 1 if request.data else 0
        if lane == self.departure.current_state:  # 左レーンで X / 右レーンで B は無効
            response.success = False
            response.message = f'既に current_lane={lane} ({LANE_NAMES[lane]}) なので無効'
            self.get_logger().info(f'レーンの手動設定: {response.message}')
            return response
        self.departed_at = None  # 手動で指定したら、脱線のあとでも判定を再開する
        self.departure.set_lane(lane, self.last_stamp or 0.0)  # 候補も取り消す（白線の追跡は残す）
        # ±3 として知らせる
        self.departure_pub.publish(Int8(data=LANE_CHENGE_TO_LEFT if lane == 1 else LANE_CHENGE_TO_RIGHT))
        response.success = True
        response.message = f'current_lane={lane} ({LANE_NAMES[lane]})'
        self.get_logger().info(f'レーンを手動で設定: {response.message}')
        return response

    def callback(self, image_msg):
        if image_msg.encoding not in ('mono8', '8UC1'):
            self.get_logger().error(f'lane_mask は mono8 を想定しています: {image_msg.encoding}', throttle_duration_sec=5.0)
            return
        mask = np.frombuffer(image_msg.data, np.uint8).reshape(image_msg.height, image_msg.step)[:, :image_msg.width]
        stamp = image_msg.header.stamp.sec + image_msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.last_stamp is None else stamp - self.last_stamp
        self.last_stamp = stamp

        for kf in self.filters:
            kf.predict(dt)
        obs = self.observer.observe(mask, *(kf.prior() for kf in self.filters))
        for kf, o in zip(self.filters, obs):
            kf.update(o)

        out = Float32MultiArray()
        out.data = obs[0].to_list() + obs[1].to_list()
        self.pub.publish(out)
        state = Float32MultiArray()
        state.data = self.filters[0].to_list() + self.filters[1].to_list()
        self.state_pub.publish(state)

        events = [kf.pop_event() for kf in self.filters]
        lane_before = self.departure.current_state
        if self._holding():
            # リセット待ち（追跡は続け、判定はしない）
            self.departure_pub.publish(Int8(data=NONE))
            if self.debug_pub.get_subscription_count() > 0:
                self.publish_debug(mask, obs, image_msg.header)
            return
        result = self.departure.check(*events, width=mask.shape[1], height=mask.shape[0],
                                       left_kf=self.filters[0], right_kf=self.filters[1], stamp=stamp)
        self.departure_pub.publish(Int8(data=result))
        if result in (LEFT_DEPARTURE, RIGHT_DEPARTURE, NO_LINES_RESET):
            self._start_hold()
        # detector の print をログに出す（launch だと遅れるため）
        if result in (CROSSED_TO_LEFT, CROSSED_TO_RIGHT):
            self.get_logger().info(f'lane_departure={result}: 中央線をまたいだ（{"右" if result > 0 else "左"}へのレーン変更の候補）')
        elif result in (LANE_CHENGE_TO_LEFT, LANE_CHENGE_TO_RIGHT):
            self.get_logger().info(f'lane_departure={result}: {"右" if result > 0 else "左"}へのレーン変更を確定')
        if result == NO_LINES_RESET:
            self.get_logger().warn(f'左右どちらの白線も {self.departure.cfg.no_lines_timeout:.1f}s 追えなかったのでリセットしました'
                                   f' (current_lane={self.departure.current_state})')
        self.log_lane(lane_before)
        if any(e is not None for e in events):
            detail = ', '.join(
                f'{side}: {e.reason} track={e.track_time:.2f}s x_ref={e.state[0]:.1f} slope={e.state[1]:.2f} '
                f'x_bottom={self.departure.bottom_x(e, mask.shape[0]):.1f}'
                for side, e in zip(('L', 'R'), events) if e is not None)
            self.get_logger().info(f'lane_departure={result} current_lane={self.departure.current_state} ({detail})')

        if self.debug_pub.get_subscription_count() > 0:
            self.publish_debug(mask, obs, image_msg.header)

    def publish_debug(self, mask, obs, header):
        cfg = self.observer.cfg
        img = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR) // 2
        cv2.rectangle(img, (0, cfg.y_start), (img.shape[1] - 1, cfg.y_end - 1), (80, 80, 80), 1)
        for o, color in zip(obs, [(255, 128, 0), (0, 128, 255)]):
            if not o.valid:
                continue
            for y, x in o.points:
                img[int(y), int(round(x))] = color
            self._draw_line(img, o.x_ref, o.slope, color, 2)
            cv2.circle(img, (int(o.x_ref), cfg.y_ref), max(2, int(np.sqrt(o.var_x))), (0, 255, 0), 1)
        for kf in self.filters:
            if kf.initialized:
                self._draw_line(img, kf.s[0], kf.s[1], (255, 255, 255), 1)
        out = Image(header=header, height=img.shape[0], width=img.shape[1], encoding='bgr8', step=img.shape[1] * 3)
        # bytes だと約 30 ms かかるので array.array で代入（0.1 ms）
        out.data = array.array('B', np.ascontiguousarray(img).tobytes())
        self.debug_pub.publish(out)

    def _draw_line(self, img, x_ref, slope, color, thickness):
        cfg = self.observer.cfg
        p0 = (int(x_ref + slope * (cfg.y_start - cfg.y_ref)), cfg.y_start)
        p1 = (int(x_ref + slope * (cfg.y_end - 1 - cfg.y_ref)), cfg.y_end - 1)
        cv2.line(img, p0, p1, color, thickness)


def main(args=None):
    rclpy.init(args=args)
    node = LaneObservationNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
