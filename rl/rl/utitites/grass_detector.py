from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np


@dataclass
class GrassConfig:
    grass_enable: bool = True     # 芝生が見えたら脱線とする（シム用。実機は False）
    grass_y_start: int = 300      # 判定する領域の上端 [px]
    grass_x_start: int = 200      # 判定する領域の左端 [px]
    grass_x_end: int = 440        # 判定する領域の右端 [px]
    grass_h_min: int = 35         # 緑とみなす H の下限（OpenCV HSV, 0〜180）
    grass_h_max: int = 85         # 緑とみなす H の上限
    grass_s_min: int = 40         # 緑とみなす S の下限
    grass_v_min: int = 60         # 緑とみなす V の下限
    grass_ratio: float = 0.5      # 領域のうち緑の割合がこれ以上なら芝生
    grass_min_frames: int = 1     # この枚数続けて芝生なら脱線


class GrassDetector:
    def __init__(self, config: GrassConfig):
        self.cfg = config
        self.count = 0
        self.fired = False  # 脱線を出したあと。リセットか、芝生から出るまで出し直さない

    def reset(self):
        self.count = 0
        self.fired = False

    # (全体, 左半分, 右半分) の緑の割合
    def ratios(self, bgr: np.ndarray) -> Tuple[float, float, float]:
        c = self.cfg
        roi = bgr[c.grass_y_start:, c.grass_x_start:c.grass_x_end]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
        green = (h >= c.grass_h_min) & (h <= c.grass_h_max) & (s >= c.grass_s_min) & (v >= c.grass_v_min)
        half = green.shape[1] // 2
        return float(green.mean()), float(green[:, :half].mean()), float(green[:, half:].mean())

    # 芝生で脱線なら -1（左）/ 1（右）、それ以外は None
    def update(self, bgr: np.ndarray) -> Tuple[Optional[int], Tuple[float, float, float]]:
        r = self.ratios(bgr)
        if r[0] < self.cfg.grass_ratio:
            self.count = 0
            self.fired = False
            return None, r
        self.count += 1
        if self.fired or self.count < self.cfg.grass_min_frames:
            return None, r
        self.fired = True
        return (-1 if r[1] > r[2] else 1), r
