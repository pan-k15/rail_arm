"""Load the station layout, the item classes and the robots."""
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


def load(name):
    return yaml.safe_load((Path(get_package_share_directory('robot_simulation')) / 'config' / name).read_text())


def station():
    return load('rail_station.yaml')


def items():
    return load('items.yaml')


def robots():
    """Name and place of the robots of world:=two_cells."""
    return load('two_cells.yaml')


def for_robot(path, robot):
    """A parameter file for the nodes in the robot's namespace. The file itself if there is only one robot."""
    if not robot:
        return str(path)
    with tempfile.NamedTemporaryFile('w', prefix=f'{robot}_', suffix='.yaml', delete=False) as f:
        yaml.safe_dump({f'/{robot}/{node}': params for node, params in yaml.safe_load(Path(path).read_text()).items()}, f)
    return f.name


def rim_height(cfg):
    return cfg['stand']['top'] + cfg['tote']['size'][2]
