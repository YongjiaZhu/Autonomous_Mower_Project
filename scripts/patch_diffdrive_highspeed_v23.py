#!/usr/bin/env python3
"""Idempotent, backup-first Gazebo DiffDrive speed patch for *simulation* only."""
import argparse,re,time,shutil
from pathlib import Path

TARGETS={
  'max_linear_velocity':'2.60',
  'min_linear_velocity':'-1.80',
  'max_angular_velocity':'1.50',
  'min_angular_velocity':'-1.50',
  'max_linear_acceleration':'2.20',
  'min_linear_acceleration':'-3.00',
  'max_angular_acceleration':'3.20',
  'min_angular_acceleration':'-3.20',
}

def patch_file(workspace,check=False):
    p=Path(workspace)/'src/mower_description/urdf/mower_415x.urdf.xacro'
    if not p.is_file(): raise SystemExit('找不到 URDF xacro：'+str(p))
    original=p.read_text(encoding='utf-8')
    m=re.search(r'<plugin\b[^>]*name="ignition::gazebo::systems::DiffDrive"[^>]*>.*?</plugin>', original, re.S)
    if not m: raise SystemExit('没找到匹配的 Gazebo Fortress DiffDrive，已拒绝修改。')
    block=m.group(0)
    for key,value in TARGETS.items():
        pattern=rf'(<{key}>)([^<]+)(</{key}>)'
        if len(re.findall(pattern,block)) != 1:
            raise SystemExit('DiffDrive 参数缺失/重复：'+key+'，未修改。')
        block=re.sub(pattern,lambda q:q.group(1)+value+q.group(3),block)
    updated=original[:m.start()]+block+original[m.end():]
    if check:
        if updated!=original: raise SystemExit('检查失败：Gazebo 底盘仍不是 V2.3 高速设定。')
        print('PASS: Gazebo DiffDrive cap 2.60 m/s, accel 2.20 m/s²')
    elif updated!=original:
        backup_dir=Path(workspace)/'backups'; backup_dir.mkdir(exist_ok=True)
        backup=backup_dir/(p.name+'.pre_highspeed_v23_'+time.strftime('%Y%m%d_%H%M%S'))
        shutil.copy2(p,backup)
        p.write_text(updated,encoding='utf-8')
        print('备份：',backup,'\n已调整：',p)
    else:
        print('已经是 V2.3 高速底盘配置，无需重复修改')

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--workspace',required=True);parser.add_argument('--check',action='store_true');args=parser.parse_args()
    patch_file(args.workspace,args.check)
