#!/usr/bin/env python3
"""Safely patch *the user's actual* mower_gazebo sim.launch.py.
Do not overwrite their entire world/bridge/robot launch configuration.
"""
import argparse
import ast
from datetime import datetime
from pathlib import Path
import re
import shutil
import sys


def patch_gazebo_launch(text):
    if "package='ros_gz_sim'" not in text or "executable='create'" not in text:
        raise ValueError('无法确认 ros_gz_sim/create 机器人生成段，不擅自修改')
    # Keep original garden world, bridge, lidar, plugin; only rewrite pose flags.
    before = text
    text = re.sub(r"^[ \t]*spawn_y[ \t]*=[ \t]*['\"]-5\.8['\"][ \t]*if[ \t]+world_name[ \t]*==[ \t]*['\"]lawn_garden['\"][ \t]*else[ \t]*['\"]0['\"][ \t]*\n", "", text, flags=re.M)
    pattern = r"(['\"]-x['\"],[ \t]*['\"]0['\"],[ \t]*['\"]-y['\"],[ \t]*)(spawn_y|['\"](?:-5\.8|0(?:\.0)?)['\"])([ \t]*,[ \t]*['\"]-z['\"],[ \t]*['\"]0\.012['\"])([ \t]*,[ \t]*['\"]-Y['\"],[ \t]*['\"]0['\"])?"
    matches = list(re.finditer(pattern, text))
    if len(matches) != 1:
        raise ValueError('找不到唯一的 Gazebo 生成坐标 x/y/z 段；为避免改错，已经停止，请提供 sim.launch.py')
    text=re.sub(pattern, "'-x', '0', '-y', '0', '-z', '0.012', '-Y', '0'", text, count=1)
    if 'spawn_y' in text:
        # Other uses may indicate additional robot / incompatible launch structure.
        raise ValueError('检测到未处理的 spawn_y，请发 sim.launch.py 给我核对')
    try:
        ast.parse(text)
    except SyntaxError as e:
        raise ValueError('改动后的启动文件语法检查失败：'+str(e))
    return text, (text != before)


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--workspace', default=str(Path.home()/'robot_projects/mower_415x_humble_ws'))
    ap.add_argument('--check', action='store_true')
    args=ap.parse_args()
    ws=Path(args.workspace).expanduser()
    file=ws/'src/mower_gazebo/launch/sim.launch.py'
    if not file.is_file():
        print('找不到 Gazebo 启动文件:', file, file=sys.stderr)
        return 2
    before=file.read_text(encoding='utf-8')
    try:
        after,changed=patch_gazebo_launch(before)
    except ValueError as e:
        print('启动位置补丁拒绝执行:',e,file=sys.stderr)
        return 2
    if args.check:
        if changed:
            print('Gazebo 出生坐标尚不是(0,0,0)，请先运行安装脚本',file=sys.stderr)
            return 2
        print('Gazebo robot spawn: x=0, y=0, yaw=0 [OK]')
        return 0
    if changed:
        backup=ws/'backups'/('sim_launch_before_origin00_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.py')
        backup.parent.mkdir(exist_ok=True,parents=True)
        shutil.copy2(file,backup)
        file.write_text(after,encoding='utf-8')
        print('已修改 Gazebo spawn 为 x=0,y=0,yaw=0；原文件备份:',backup)
    else:
        print('Gazebo spawn 已为 x=0,y=0,yaw=0，无需再次修改')
    return 0

if __name__=='__main__':
    raise SystemExit(main())
