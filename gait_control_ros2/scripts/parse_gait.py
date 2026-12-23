#!/usr/bin/env python3
import argparse
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


def parse_gait(gait_file):
    path = Path(gait_file)
    if path.suffix != '.gait':
        path = path.with_suffix('.gait')
    if not path.is_absolute():
        path = Path(get_package_share_directory('gait_control_ros2')) / 'gaits' / path

    values = {}
    for line in path.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        key, value = line.split(maxsplit=1)
        values[key] = float(value)
    return values


def main():
    parser = argparse.ArgumentParser(description='Print a Pavlov gait profile')
    parser.add_argument('gait', nargs='?', default='diagonal')
    args = parser.parse_args()
    print(parse_gait(args.gait))


if __name__ == '__main__':
    main()
