"""Load the station layout and the item classes."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


def load(name):
    return yaml.safe_load((Path(get_package_share_directory('robot_simulation')) / 'config' / name).read_text())


def station():
    return load('rail_station.yaml')


def items():
    return load('items.yaml')


def rim_height(cfg):
    return cfg['stand']['top'] + cfg['tote']['size'][2]
