import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from patch_spawn_origin_00 import patch_gazebo_launch


def test_unique_spawn_and_idempotency():
    src = """import os
from launch_ros.actions import Node
spawn_y = '-5.8' if world_name == 'lawn_garden' else '0'
spawn = Node(package='ros_gz_sim', executable='create', arguments=[
    '-world', world_name, '-file', urdf_path, '-name', 'mower_415x',
    '-x', '0', '-y', spawn_y, '-z', '0.012'])
"""
    rewritten, changed = patch_gazebo_launch(src)
    assert changed
    assert "'-x', '0', '-y', '0', '-z', '0.012', '-Y', '0'" in rewritten
    assert 'spawn_y' not in rewritten
    same, changed2 = patch_gazebo_launch(rewritten)
    assert not changed2 and same == rewritten
