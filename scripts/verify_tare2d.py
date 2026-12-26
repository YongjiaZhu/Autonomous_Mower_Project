#!/usr/bin/env python3
"""Offline-only verification: can run before ROS2 is installed."""
import ast
import pathlib
import subprocess
import sys
import zipfile

root=pathlib.Path(__file__).resolve().parent.parent
pkg=root/'src'/'mower_tare2d'
required=[pkg/'mower_tare2d'/'grid_core.py',pkg/'mower_tare2d'/'explorer.py',
          pkg/'mower_tare2d'/'map_io.py',pkg/'launch'/'tare2d_mapping.launch.py',
          pkg/'config'/'tare2d_params.yaml',pkg/'package.xml',
          root/'scripts'/'start_tare2d_mapping.sh']
for path in required:
    assert path.is_file(),f'Missing: {path}'
for path in [*pkg.rglob('*.py')]:
    ast.parse(path.read_text(encoding='utf-8'),filename=str(path))
    print('PASS syntax:',path.relative_to(root))
try:
    import yaml
    parsed=yaml.safe_load((pkg/'config'/'tare2d_params.yaml').read_text())
    assert 'mower_tare2d_explorer' in parsed
    print('PASS config YAML')
except ImportError:
    print('NOTE PyYAML unavailable; ROS2 runtime should parse config')
proc=subprocess.run([sys.executable,'-m','unittest','discover',
                     '-s',str(pkg/'test'),'-v'],
                    env={**__import__('os').environ,
                         'PYTHONPATH':str(pkg)},check=False)
if proc.returncode:
    sys.exit(proc.returncode)
print('PASS offline tests. ROS2/Nav2/Gazebo runtime not checked.')
