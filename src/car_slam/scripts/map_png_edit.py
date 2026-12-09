#!/usr/bin/env python3
"""
地图 <-> PNG 转换，方便你用画图工具直接涂障碍（比读坐标简单多了）。

地图里三种像素值：黑=0 障碍，灰=205 未知，白=254 自由。转成 PNG 后：
  黑(0)   -> 纯黑，看得清
  灰(205) -> 中灰(128)，看得清
  白(254) -> 纯白

用法：
  # 1) 导出可编辑 PNG（生成在 map 目录下，跟 pgm 同名 .png）
  python3 map_png_edit.py export

  # 2) 用 GIMP / Krita / 画图 打开那个 png，用【纯黑】硬画笔（关抗锯齿）
  #     把障碍涂黑，保存回【同名 png】，尺寸不要改。

  # 3) 把改好的 png 转回地图（自动备份 .bak，并同步 install 目录）
  python3 map_png_edit.py apply <改好的.png>

  # 恢复备份（画错了想回退）
  #   把 map_xxx.pgm.bak 覆盖回 map_xxx.pgm（源码和 install 各一份）
"""

import argparse
import shutil
import sys
from pathlib import Path

import yaml
from PIL import Image

DEFAULT_MAP = Path("/home/longrunfan/smart_car_ws/src/car_slam/map/map_1796660080.yaml")

# apply（png->pgm）阈值：<64 黑(障碍) / 64~191 灰(未知) / >=192 白(自由)
TH_OCC = 64
TH_FREE = 192
# export（pgm->png）阈值：原始值只有 0/205/254，205(灰)和254(白)之间用 225 分开
TH_EXPORT_FREE = 225


def resolve_pgm(map_yaml: Path) -> Path:
    cfg = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
    img = Path(cfg["image"])
    if not img.is_absolute():
        img = map_yaml.parent / img
    return img.resolve()


def parse_p5(data: bytes):
    if not data.startswith(b"P5"):
        raise ValueError("不是 P5 二进制 PGM")
    i = 2
    tokens = []
    ws = b" \t\r\n"
    while len(tokens) < 3:
        while i < len(data) and data[i] in ws:
            i += 1
        if i < len(data) and data[i] == 0x23:
            while i < len(data) and data[i] != 0x0A:
                i += 1
            continue
        s = i
        while i < len(data) and data[i] not in ws:
            i += 1
        tokens.append(int(data[s:i]))
    w, h, mv = tokens
    while i < len(data) and data[i] in ws:
        i += 1
    px = bytearray(data[i:i + w * h])
    assert len(px) == w * h, f"像素不完整 {len(px)} != {w*h}"
    return w, h, mv, px


def serialize_p5(w, h, px) -> bytes:
    return b"P5\n%d %d\n255\n" % (w, h) + bytes(px)


def backup_once(path: Path):
    bak = path.with_suffix(path.suffix + ".bak")
    if not bak.exists():
        shutil.copy2(path, bak)
        print(f"  已备份 -> {bak}")
    else:
        print(f"  备份已存在，跳过 -> {bak}")


def cmd_export(map_yaml: Path):
    pgm = resolve_pgm(map_yaml)
    w, h, mv, px = parse_p5(pgm.read_bytes())
    # 映射到易看的灰阶：0->0, 205->128, 254->255
    out = bytearray(w * h)
    for i, v in enumerate(px):
        if v < TH_OCC:
            out[i] = 0
        elif v >= TH_EXPORT_FREE:
            out[i] = 255
        else:
            out[i] = 128
    img = Image.new("L", (w, h))
    img.putdata(list(out))
    png = pgm.with_suffix(".png")
    img.save(png)
    print(f"已导出 {w}x{h} -> {png}")
    print("用画图工具把障碍涂成【纯黑】，保存回同名 png，再跑 apply。")


def cmd_apply(map_yaml: Path, png_path: Path):
    pgm = resolve_pgm(map_yaml)
    w, h, mv, _ = parse_p5(pgm.read_bytes())

    img = Image.open(png_path).convert("L")
    if img.size != (w, h):
        print(f"尺寸不对：png 是 {img.size}，地图是 {(w, h)}。别改尺寸，重新导出。")
        sys.exit(1)

    src = list(img.getdata())
    out = bytearray(w * h)
    for i, v in enumerate(src):
        if v < TH_OCC:
            out[i] = 0
        elif v >= TH_FREE:
            out[i] = 254
        else:
            out[i] = 205
    data = serialize_p5(w, h, out)

    print("写回地图：")
    backup_once(pgm)
    pgm.write_bytes(data)
    print(f"  已更新源码地图 -> {pgm}")

    # 同步 install 目录（localization.launch 用 get_package_share_directory 加载 install）
    ws_root = map_yaml.resolve().parents[3]
    install_img = ws_root / "install" / "car_slam" / "share" / "car_slam" / "map" / pgm.name
    if install_img.exists():
        backup_once(install_img)
        install_img.write_bytes(data)
        print(f"  已更新 install 地图 -> {install_img}")
    else:
        print(f"  install 未找到 {install_img}，请 colcon build --packages-select car_slam")

    print("\n完成。重启定位生效：ros2 launch car_slam localization.launch.py")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["export", "apply"], help="export=地图转png；apply=png转回地图")
    ap.add_argument("path", nargs="?", type=Path, default=None, help="apply 时：改好的 png 路径")
    ap.add_argument("--map", type=Path, default=DEFAULT_MAP, help="map.yaml 路径")
    args = ap.parse_args()

    if args.cmd == "export":
        cmd_export(args.map)
    else:
        if args.path is None:
            print("apply 需要指定改好的 png 路径，例如：python3 map_png_edit.py apply map_xxx.png")
            sys.exit(1)
        cmd_apply(args.map, args.path)


if __name__ == "__main__":
    main()
