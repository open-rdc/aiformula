# トポロジカルマップ（OSM）の読み込み、GNSS → map 座標の変換、ノード到達の追跡
# 原点と向きは main_params.yaml の pose_estimater_node から読む
import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Dict, List, Optional, Set, Tuple

import yaml

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


@dataclass
class MapFrame:
    origin_lat: float
    origin_lon: float
    yaw_from_east: float = 0.0
    # シムの世界とずれていたときの補正 [m]（map 座標で足す）
    offset_x: float = 0.0
    offset_y: float = 0.0

    def __post_init__(self):
        lat0 = math.radians(self.origin_lat)
        s = math.sin(lat0)
        denom = math.sqrt(1.0 - WGS84_E2 * s * s)
        self._m_per_rad_lat = WGS84_A * (1.0 - WGS84_E2) / denom ** 3
        self._m_per_rad_lon = WGS84_A / denom * math.cos(lat0)
        self._cos, self._sin = math.cos(self.yaw_from_east), math.sin(self.yaw_from_east)

    def to_map(self, lat: float, lon: float) -> Tuple[float, float]:
        north = self._m_per_rad_lat * math.radians(lat - self.origin_lat)
        east = self._m_per_rad_lon * math.radians(lon - self.origin_lon)
        return (self._cos * east + self._sin * north + self.offset_x,
                -self._sin * east + self._cos * north + self.offset_y)


# main_params.yaml の pose_estimater_node から原点と向きを読む
def load_map_frame(offset_x: float = 0.0, offset_y: float = 0.0) -> MapFrame:
    from ament_index_python.packages import get_package_share_directory
    path = os.path.join(get_package_share_directory('main_executor'), 'config', 'main_params.yaml')
    with open(path) as f:
        p = yaml.safe_load(f)['pose_estimater_node']['ros__parameters']
    o = p['map_origin_geodetic']
    return MapFrame(float(o['latitude']), float(o['longitude']), float(p.get('map_yaw_from_east', 0.0)),
                    offset_x, offset_y)


@dataclass
class TopoNode:
    id: str
    lat: float
    lon: float
    x: float = 0.0  # map 座標 [m]
    y: float = 0.0


# OSM の node と topo_edge の way（nd の順が進む向き）
class TopoMap:

    def __init__(self, path: str, frame: MapFrame, reverse: bool = False):
        root = ET.parse(path).getroot()
        all_nodes = {n.get('id'): TopoNode(n.get('id'), float(n.get('lat')), float(n.get('lon')))
                     for n in root.iter('node')}
        self.successors: Dict[str, Set[str]] = {}
        self.edges: List[Tuple[str, str]] = []
        for way in root.iter('way'):
            tags = {t.get('k'): t.get('v') for t in way.iter('tag')}
            if tags.get('type') != 'topo_edge':
                continue
            refs = [nd.get('ref') for nd in way.iter('nd')]
            for a, b in zip(refs, refs[1:]):
                if reverse:
                    a, b = b, a
                if a != b and (a, b) not in self.edges:
                    self.edges.append((a, b))
                    self.successors.setdefault(a, set()).add(b)
        # 辺につながっているノードだけ使う
        used = {i for e in self.edges for i in e}
        self.nodes: Dict[str, TopoNode] = {i: all_nodes[i] for i in all_nodes if i in used}
        for n in self.nodes.values():
            n.x, n.y = frame.to_map(n.lat, n.lon)
        # 表示用の番号（OSM の出現順）
        self.index = {i: k for k, i in enumerate(self.nodes)}

    def dist(self, node_id: str, x: float, y: float) -> float:
        n = self.nodes[node_id]
        return math.hypot(n.x - x, n.y - y)

    def nearest(self, x: float, y: float) -> str:
        return min(self.nodes, key=lambda i: self.dist(i, x, y))


# GNSS の位置から目標ノードへの近づき方と到達を求める（route の順に目標を 1 つずつ切り替える）
class TopoProgress:

    def __init__(self, topomap: TopoMap, reach_radius: float, max_jump: float,
                 route: Optional[List[int]] = None, pass_lateral: float = 6.0):
        self.map = topomap
        self.reach_radius = reach_radius
        self.max_jump = max_jump
        self.pass_lateral = pass_lateral
        ids = list(topomap.nodes)
        if not route:
            route = self.default_route(topomap)
        self.route: List[str] = [ids[k] for k in route]
        self.reset()

    # 0 から番号の小さい後ろのノードへ進んで 0 に戻るまで
    @staticmethod
    def default_route(topomap: TopoMap) -> List[int]:
        ids = list(topomap.nodes)
        idx = topomap.index
        route, cur = [0], ids[0]
        while True:
            nxt = min(topomap.successors.get(cur, set()), key=lambda i: idx[i], default=None)
            if nxt is None or idx[nxt] == 0 or idx[nxt] in route:
                return route
            route.append(idx[nxt])
            cur = nxt

    def reset(self):
        self.k: Optional[int] = None       # 目標ノードの route 上の位置
        self.prev_dist: Optional[float] = None
        self.prev_pos: Optional[Tuple[float, float]] = None
        self.reached_count = 0
        self.laps = 0
        self.lap_completed = False        # 直前の update で 1 周したか
        self._lap_seen: set = set()       # 最初のノードに前に到達してから到達したノード

    @property
    def target(self) -> Optional[str]:
        return None if self.k is None else self.route[self.k]

    @property
    def previous(self) -> Optional[str]:
        return None if self.k is None else self.route[self.k - 1]

    # 線分 a→b に対する (位置 0〜1, 横のずれ [m], 距離 [m])
    def _segment(self, a: str, b: str, x: float, y: float) -> Tuple[float, float, float]:
        na, nb = self.map.nodes[a], self.map.nodes[b]
        dx, dy = nb.x - na.x, nb.y - na.y
        L2 = dx * dx + dy * dy
        s = ((x - na.x) * dx + (y - na.y) * dy) / L2 if L2 > 0 else 1.0
        lateral = abs((x - na.x) * dy - (y - na.y) * dx) / math.sqrt(L2) if L2 > 0 else 0.0
        sc = min(1.0, max(0.0, s))
        dist = math.hypot(na.x + sc * dx - x, na.y + sc * dy - y)
        return s, lateral, dist

    def _start(self, x: float, y: float):
        n = len(self.route)
        self.k = min(range(n), key=lambda k: self._segment(self.route[k - 1], self.route[k], x, y)[2])

    def _reached(self, x: float, y: float) -> bool:
        if self.map.dist(self.target, x, y) <= self.reach_radius:
            return True
        s, lateral, _ = self._segment(self.previous, self.target, x, y)
        if s >= 1.0 and lateral <= self.pass_lateral:
            return True
        nxt = self.route[(self.k + 1) % len(self.route)]
        s, lateral, _ = self._segment(self.target, nxt, x, y)
        return 0.0 < s < 0.5 and lateral <= self.pass_lateral

    # (近づいた距離 [m], 到達したノード or None)
    def update(self, x: float, y: float) -> Tuple[float, Optional[str]]:
        if self.prev_pos is not None and math.hypot(x - self.prev_pos[0], y - self.prev_pos[1]) > self.max_jump:
            # GNSS が飛んだ（瞬間移動など）。距離の基準だけ取り直す
            self.prev_pos = (x, y)
            self.prev_dist = self.map.dist(self.target, x, y) if self.k is not None else None
            return 0.0, None
        self.prev_pos = (x, y)
        self.lap_completed = False
        if self.k is None:
            self._start(x, y)
        d = self.map.dist(self.target, x, y)
        progress = 0.0 if self.prev_dist is None else self.prev_dist - d
        reached = None
        if self._reached(x, y):
            reached = self.target
            self.reached_count += 1
            if reached == self.route[0]:
                if self._lap_seen >= set(self.route[1:]):
                    self.laps += 1
                    self.lap_completed = True
                self._lap_seen = set()
            else:
                self._lap_seen.add(reached)
            self.k = (self.k + 1) % len(self.route)   # 次のノードへ切り替える
            d = self.map.dist(self.target, x, y)
        self.prev_dist = d
        return progress, reached

    # 目標ノードとそこまでの距離（ログ用）
    def target_info(self, x: float, y: float) -> Tuple[Optional[str], float]:
        if self.k is None:
            return None, math.nan
        return self.target, self.map.dist(self.target, x, y)
