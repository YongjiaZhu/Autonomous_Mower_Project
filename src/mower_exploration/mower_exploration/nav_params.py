"""Build Nav2 Humble params from system defaults + mower exploration overrides."""
import copy
import os
import tempfile
import yaml


def merge_config(base, changes):
    for key, value in changes.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge_config(base[key], value)
        else:
            base[key] = copy.deepcopy(value)
    return base


def generate_nav_params(default_file, overrides_file):
    with open(default_file, encoding='utf-8') as f:
        original = yaml.safe_load(f)
    with open(overrides_file, encoding='utf-8') as f:
        overrides = yaml.safe_load(f)
    merged = merge_config(original, overrides)
    # Ensure no Nav2 component accidentally uses wall-clock time.
    for name, cfg in merged.items():
        if isinstance(cfg, dict) and 'ros__parameters' in cfg:
            cfg['ros__parameters']['use_sim_time'] = True
        elif isinstance(cfg, dict):
            for sub_cfg in cfg.values():
                if isinstance(sub_cfg, dict) and 'ros__parameters' in sub_cfg:
                    sub_cfg['ros__parameters']['use_sim_time'] = True
    fd, path = tempfile.mkstemp(prefix='mower_nav2_explore_', suffix='.yaml')
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
        yaml.safe_dump(merged, f, sort_keys=False)
    return path
