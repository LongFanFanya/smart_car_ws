#!/usr/bin/env python3
"""
手工禁行区发布节点：把雷达扫不到的障碍（低矮台子、玻璃墙、镜面等）画进代价地图。

读取 YAML 里的多边形（map 坐标系，单位米），栅格化成 OccupancyGrid 掩膜，
发布给 nav2_costmap_2d::KeepoutFilter，让它把这些区域标成致命障碍。
—— 必须在 nav2_params.yaml 的 global/local costmap 里加了 keepout_filter 插件才会生效。

用法：
  source /opt/ros/humble/setup.bash
  python3 keepout_zones.py --zones ~/smart_car_ws/src/car_slam/config/keepout_zones.yaml

坐标怎么来：RViz 里把鼠标放到障碍上，底部状态栏显示的 x/y（map 系）就是。
"""

import argparse
import math

import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import OccupancyGrid, MapMetaData
from nav2_msgs.msg import CostmapFilterInfo
from std_msgs.msg import Header
from geometry_msgs.msg import Pose


MASK_TOPIC = "/keepout_mask"
INFO_TOPIC = "/costmap_filter_info"
RESOLUTION = 0.05          # 掩膜分辨率，跟代价地图一致
MARGIN = 0.5               # 掩膜比禁行区包围盒多扩出的边距（米）


def point_in_polygon(px, py, poly):
    """射线法：点 (px,py) 是否在多边形内。"""
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > py) != (yj > py) and \
                px < (xj - xi) * (py - yi) / (yj - yi + 1e-12) + xi:
            inside = not inside
        j = i
    return inside


class KeepoutZonesNode(Node):
    def __init__(self, zones_path):
        super().__init__("keepout_zones")

        with open(zones_path, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        zones = cfg.get("keepout_zones", [])
        if not zones:
            self.get_logger().warn("keepout_zones.yaml 里没有禁行区，掩膜为空")

        polys = []
        for z in zones:
            pts = [(float(p[0]), float(p[1])) for p in z["points"]]
            polys.append(pts)
        self.get_logger().info(f"加载 {len(polys)} 个禁行区多边形")

        # 所有多边形的包围盒，外扩 MARGIN
        xs = [p[0] for poly in polys for p in poly]
        ys = [p[1] for poly in polys for p in poly]
        min_x = min(xs) - MARGIN
        max_x = max(xs) + MARGIN
        min_y = min(ys) - MARGIN
        max_y = max(ys) + MARGIN

        width = int(math.ceil((max_x - min_x) / RESOLUTION))
        height = int(math.ceil((max_y - min_y) / RESOLUTION))

        # 栅格化：格子中心落在任一多边形内 -> 100（占）
        data = []
        for j in range(height):
            wy = min_y + (j + 0.5) * RESOLUTION
            for i in range(width):
                wx = min_x + (i + 0.5) * RESOLUTION
                occ = 0
                for poly in polys:
                    if point_in_polygon(wx, wy, poly):
                        occ = 100
                        break
                data.append(occ)

        # 构造掩膜 OccupancyGrid（frame=map）
        self.mask = OccupancyGrid()
        self.mask.header = Header()
        self.mask.header.frame_id = "map"
        self.mask.info = MapMetaData()
        self.mask.info.resolution = RESOLUTION
        self.mask.info.width = width
        self.mask.info.height = height
        self.mask.info.origin = Pose()
        self.mask.info.origin.position.x = min_x
        self.mask.info.origin.position.y = min_y
        self.mask.info.origin.position.z = 0.0
        self.mask.info.origin.orientation.w = 1.0
        self.mask.data = data

        # 构造 CostmapFilterInfo（keepout 要求 base=0、multiplier=1 默认值）
        self.info = CostmapFilterInfo()
        self.info.type = 0                          # 0 = keepout filter
        self.info.filter_mask_topic = MASK_TOPIC
        self.info.base = 0.0
        self.info.multiplier = 1.0

        # keepout_filter 用 transient_local + reliable 订阅，发布端必须匹配
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.mask_pub = self.create_publisher(OccupancyGrid, MASK_TOPIC, qos)
        self.info_pub = self.create_publisher(CostmapFilterInfo, INFO_TOPIC, qos)

        # 周期重发，保证代价地图重连/重启后也能拿到
        self.create_timer(2.0, self.publish_all)
        self.publish_all()
        self.get_logger().info(
            f"已发布禁行区掩膜 {width}x{height} @ {RESOLUTION}m/格，"
            f"x[{min_x:.2f},{max_x:.2f}] y[{min_y:.2f},{max_y:.2f}]")

    def publish_all(self):
        self.mask.header.stamp = self.get_clock().now().to_msg()
        self.mask_pub.publish(self.mask)
        self.info_pub.publish(self.info)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--zones", type=str,
                        default="/home/longrunfan/smart_car_ws/src/car_slam/config/keepout_zones.yaml")
    args = parser.parse_args()

    rclpy.init()
    node = KeepoutZonesNode(args.zones)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
