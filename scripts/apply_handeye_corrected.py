#!/usr/bin/env python3
"""把修正后的 .calib 写进视觉抓取参数（visual_grasp.yaml 的 he_translation / he_quaternion）。

为什么需要它：
  marker_pick_probe.py 按 r 只写 ~/.ros2/easy_handeye2/calibrations/*.calib，
  但真正跑抓取的 vision_bridge **不读 .calib**，它读的是
  src/dm_armx_visual_grasp/config/visual_grasp.yaml 里硬编码的 he_translation /
  he_quaternion（再由它发 base_link -> camera_optical_frame 静态 TF）。
  不同步这两行，抓取链路会一直用旧标定。

用法：
  cd /home/ylnn/DMArmx_learning
  pixi run python scripts/apply_handeye_corrected.py --dry-run        # 只看会改什么
  pixi run python scripts/apply_handeye_corrected.py                  # 改 src 里的 yaml
  pixi run python scripts/apply_handeye_corrected.py --also-install   # 顺带改 install/ 里那份
  pixi run python scripts/apply_handeye_corrected.py --calib dm_armx_handeye_fixed_corrected

注意：launch 通过 get_package_share_directory 读的是 install/ 下的副本。改完 src 后要么
  `pixi run colcon build --packages-select dm_armx_visual_grasp`
要么加 --also-install 直接同步；两种都行，最后都要重启 vision_bridge 才生效。
"""
from __future__ import annotations

import argparse
import os
import re
import sys
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
CALIB_DIR = os.path.expanduser('~/.ros2/easy_handeye2/calibrations')
SRC_YAML = os.path.join(ROOT, 'src', 'dm_armx_visual_grasp', 'config', 'visual_grasp.yaml')
INSTALL_YAML = os.path.join(
    ROOT, 'install', 'dm_armx_visual_grasp', 'share',
    'dm_armx_visual_grasp', 'config', 'visual_grasp.yaml')

RE_T = re.compile(r'^([ \t]*)he_translation:[ \t]*\[[^\]]*\][ \t]*$', re.M)
RE_Q = re.compile(r'^([ \t]*)he_quaternion:[ \t]*\[[^\]]*\][ \t]*$', re.M)
RE_COMMENT = re.compile(r'#\s*手眼：.*')


def load_calib(name):
    name = name[:-len('.calib')] if name.endswith('.calib') else name
    path = os.path.join(CALIB_DIR, name + '.calib')
    if not os.path.exists(path):
        raise SystemExit(f'找不到标定文件 {path}')
    d = yaml.safe_load(open(path))
    tr, rot = d['transform']['translation'], d['transform']['rotation']
    t = [float(tr['x']), float(tr['y']), float(tr['z'])]
    q = [float(rot['x']), float(rot['y']), float(rot['z']), float(rot['w'])]
    stamp = time.strftime('%F', time.localtime(os.path.getmtime(path)))
    return name, path, t, q, stamp


def fmt(vals):
    return '[' + ', '.join(repr(float(v)) for v in vals) + ']'


def patch_text(text, name, t, q, stamp):
    if len(RE_T.findall(text)) != 1 or len(RE_Q.findall(text)) != 1:
        raise SystemExit('visual_grasp.yaml 里 he_translation / he_quaternion 不是各一行，'
                         '先手工看一眼，避免改错文件')
    text = RE_T.sub(lambda m: f'{m.group(1)}he_translation: {fmt(t)}', text)
    text = RE_Q.sub(lambda m: f'{m.group(1)}he_quaternion: {fmt(q)}', text)
    # 注释里记下这份数值来自哪个标定、哪天的文件
    text = RE_COMMENT.sub(f'# 手眼：{name}.calib（{stamp}）', text, count=1)
    return text


def apply_one(path, text_new, dry_run):
    text_old = open(path).read()
    if text_old == text_new:
        print(f'  {path}\n    → 无变化（已是这份标定的数值）')
        return False
    old_t = RE_T.search(text_old).group(0).strip()
    old_q = RE_Q.search(text_old).group(0).strip()
    new_t = RE_T.search(text_new).group(0).strip()
    new_q = RE_Q.search(text_new).group(0).strip()
    print(f'  {path}')
    print(f'    - {old_t}\n    + {new_t}')
    print(f'    - {old_q}\n    + {new_q}')
    if dry_run:
        return True
    with open(path, 'w') as f:
        f.write(text_new)
    print('    ✔ 已写入')
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--calib', default='dm_armx_handeye_fixed_corrected',
                    help='要应用的标定名（.calib 可省略）')
    ap.add_argument('--yaml', default=SRC_YAML, help='视觉抓取参数文件（默认 src 下那份）')
    ap.add_argument('--also-install', action='store_true',
                    help='同时改 install/ 下的副本（launch 实际读的就是它）')
    ap.add_argument('--dry-run', action='store_true', help='只打印差异，不写文件')
    args = ap.parse_args()

    name, path, t, q, stamp = load_calib(args.calib)
    print(f'标定 : {path}')
    print(f'      translation_optical = {t}')
    print(f'      quaternion_xyzw     = {q}')
    print(f'目标 : {args.yaml}')
    text_new = patch_text(open(args.yaml).read(), name, t, q, stamp)

    changed = apply_one(args.yaml, text_new, args.dry_run)
    if args.also_install:
        if os.path.exists(INSTALL_YAML):
            text_new_i = patch_text(open(INSTALL_YAML).read(), name, t, q, stamp)
            changed = apply_one(INSTALL_YAML, text_new_i, args.dry_run) or changed
        else:
            print(f'  ⚠ 没有 {INSTALL_YAML}（还没 build 过？）')

    print()
    if args.dry_run:
        print('--dry-run：没有写文件。')
    elif changed:
        print('下一步（二选一，让运行时真的用上）：')
        print('  a) 已加 --also-install：直接重启抓取链路')
        print('  b) 只改了 src：pixi run colcon build --packages-select dm_armx_visual_grasp')
        print('然后：pixi run ros2 launch dm_armx_visual_grasp pick_place_full.launch.py')
        print('检查：ros2 param get /vision_bridge he_translation')
        print('      ros2 run tf2_ros tf2_echo base_link camera_optical_frame')
    else:
        print('没有需要同步的改动。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
