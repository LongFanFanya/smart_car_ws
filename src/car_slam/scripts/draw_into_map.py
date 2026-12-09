#!/usr/bin/env python3
"""
把手画禁行区（多边形）直接画进原始地图 PGM，成为永久静态障碍，不需要常驻节点。

比 KeepoutFilter 省事：障碍直接烘焙进地图，map_server 一加载就生效，
雷达扫不到的障碍（玻璃墙、低矮台子、镜面、坑边）也能被封住。

坐标怎么来：RViz 里把鼠标放到要封的障碍上，底部状态栏显示的 x/y（map 系，米）就是。
把顶点按顺序填进 keepout_zones.yaml 的 points，首尾自动闭合。

用法：
  source /opt/ros/humble/setup.bash
  python3 draw_into_map.py                              # 用默认 map + zones，覆盖写回（自动备份 .bak）
  python3 draw_into_map.py --out /tmp/test.pgm           # 只输出到别处，不动真实地图（预览/测试）

写完重启定位：
  ros2 launch car_slam localization.launch.py
"""

import argparse
import shutil
from pathlib import Path

import yaml

DEFAULT_MAP = Path("/home/longrunfan/smart_car_ws/src/car_slam/map/map_1796660080.yaml")
DEFAULT_ZONES = Path("/home/longrunfan/smart_car_ws/src/car_slam/config/keepout_zones.yaml")

WS = b" \t\r\n"


def parse_p5(data: bytes):
    """解析 P5 二进制 PGM，返回 (width, height, maxval, pixels)。"""
    if not data.startswith(b"P5"):
        raise ValueError("不是 P5 二进制 PGM")
    i = 2
    tokens = []
    while len(tokens) < 3:
        while i < len(data) and data[i] in WS:
            i += 1
        if i < len(data) and data[i] == 0x23:  # '#' 注释行
            while i < len(data) and data[i] != 0x0A:
                i += 1
            continue
        start = i
        while i < len(data) and data[i] not in WS:
            i += 1
        tokens.append(int(data[start:i]))
    width, height, maxval = tokens
    while i < len(data) and data[i] in WS:
        i += 1
    pixels = bytearray(data[i:i + width * height])
    if len(pixels) != width * height:
        raise ValueError(f"像素数据不完整：期望 {width * height}，实际 {len(pixels)}")
    return width, height, maxval, pixels


def serialize_p5(width, height, pixels) -> bytes:
    return b"P5\n%d %d\n255\n" % (width, height) + bytes(pixels)


def point_in_polygon(px, py, poly) -> bool:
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


def rasterize(width, height, origin_x, origin_y, res, polys, pixels) -> int:
    """把每个多边形栅格化：格子中心落进多边形 -> 置 0（黑=占）。返回改动的像素数。"""
    changed = 0
    for poly in polys:
        xs = [p[0] for p in poly]
        ys = [p[1] for p in poly]
        min_c = max(0, int((min(xs) - origin_x) / res) - 1)
        max_c = min(width - 1, int((max(xs) - origin_x) / res) + 1)
        min_r = max(0, int((min(ys) - origin_y) / res) - 1)
        max_r = min(height - 1, int((max(ys) - origin_y) / res) + 1)
        for r in range(min_r, max_r + 1):
            wy = origin_y + (r + 0.5) * res
            for c in range(min_c, max_c + 1):
                wx = origin_x + (c + 0.5) * res
                if point_in_polygon(wx, wy, poly):
                    idx = (height - 1 - r) * width + c  # PGM 第 0 行是顶部，Y 轴向上 -> 翻转
                    if pixels[idx] != 0:
                        pixels[idx] = 0
                        changed += 1
    return changed


def load_map(map_yaml: Path):
    cfg = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
    img = Path(cfg["image"])
    if not img.is_absolute():
        img = map_yaml.parent / img
    origin = cfg["origin"]
    negate = cfg.get("negate", 0)
    if negate != 0:
        raise ValueError(f"negate={negate} 不支持，本脚本按 negate=0（黑=障碍）处理")
    data = img.read_bytes()
    width, height, maxval, pixels = parse_p5(data)
    if maxval != 255:
        raise ValueError(f"maxval={maxval} 不是 255，本脚本只支持 8-bit PGM")
    return width, height, float(origin[0]), float(origin[1]), float(cfg["resolution"]), pixels


def load_zones(zones_path: Path):
    cfg = yaml.safe_load(zones_path.read_text(encoding="utf-8")) or {}
    zones = cfg.get("keepout_zones", [])
    polys = []
    for z in zones:
        pts = [(float(p[0]), float(p[1])) for p in z["points"]]
        polys.append((z.get("name", "未命名"), pts))
    return polys


def backup_once(path: Path):
    bak = path.with_suffix(path.suffix + ".bak")
    if not bak.exists():
        shutil.copy2(path, bak)
        print(f"  已备份原图 -> {bak}")
    else:
        print(f"  备份已存在，跳过 -> {bak}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", type=Path, default=DEFAULT_MAP, help="map.yaml 路径")
    ap.add_argument("--zones", type=Path, default=DEFAULT_ZONES, help="多边形定义 yaml")
    ap.add_argument("--out", type=Path, default=None, help="只输出到该 PGM，不动真实地图")
    ap.add_argument("--no-install", action="store_true", help="不同步 install 目录那份")
    args = ap.parse_args()

    polys = load_zones(args.zones)
    if not polys:
        print("keepout_zones.yaml 里没有多边形，什么都没画。")
        return

    width, height, ox, oy, res, pixels = load_map(args.map)
    print(f"地图：{width}x{height} @ {res}m/格，origin=({ox:.2f},{oy:.2f})")
    print(f"共 {len(polys)} 个多边形：")

    total = 0
    for name, poly in polys:
        n = rasterize(width, height, ox, oy, res, [poly], pixels)
        xs = [p[0] for p in poly]
        ys = [p[1] for p in poly]
        print(f"  - {name}: x[{min(xs):.2f},{max(xs):.2f}] y[{min(ys):.2f},{max(ys):.2f}] -> {n} 格变障碍")
        total += n
    print(f"合计 {total} 格变障碍")

    out_bytes = serialize_p5(width, height, pixels)

    if args.out is not None:
        args.out.write_bytes(out_bytes)
        print(f"预览输出 -> {args.out}（真实地图未改动）")
        return

    # 写回源码地图（按 yaml 里的 image 字段解析，支持相对/绝对路径）
    map_yaml = args.map.resolve()
    cfg = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
    img_field = Path(cfg["image"])
    if not img_field.is_absolute():
        img_field = map_yaml.parent / img_field
    src_img = img_field.resolve()

    print("\n写回真实地图：")
    backup_once(src_img)
    src_img.write_bytes(out_bytes)
    print(f"  已更新源码地图 -> {src_img}")

    # 同步 install 目录那份（localization.launch.py 用 get_package_share_directory 加载 install）
    if not args.no_install:
        ws_root = map_yaml.parents[3]
        install_img = ws_root / "install" / "car_slam" / "share" / "car_slam" / "map" / src_img.name
        if install_img.exists():
            backup_once(install_img)
            install_img.write_bytes(out_bytes)
            print(f"  已更新 install 地图 -> {install_img}")
        else:
            print(f"  install 目录未找到 {install_img}，请 colcon build --packages-select car_slam 后重试")

    print("\n完成。重启定位生效：ros2 launch car_slam localization.launch.py")


if __name__ == "__main__":
    main()
