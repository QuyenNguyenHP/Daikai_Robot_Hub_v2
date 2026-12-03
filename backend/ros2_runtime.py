"""Build a ROS-only subprocess environment without loading ROS into Unitree Python."""
import os
from pathlib import Path


def ros_environment():
    env = os.environ.copy()
    env['PYTHONNOUSERSITE'] = '1'
    # Do not inherit a backend virtualenv's Python search path into ROS.
    env.pop('PYTHONHOME', None)
    env.pop('PYTHONPATH', None)
    prefix = Path(env.get('R1_ROS_PREFIX', '/opt/ros/' + env.get('ROS_DISTRO', 'jazzy')))
    if not (prefix / 'share').is_dir():
        raise RuntimeError('ROS2 not found at %s. Set R1_ROS_PREFIX.' % prefix)
    visited = set()

    def read(path):
        path = path.resolve()
        if path in visited or not path.is_file():
            return
        visited.add(path)
        for line in path.read_text().splitlines():
            if not line or line.startswith('#'):
                continue
            parts = line.split(';')
            action = parts[0]
            if action == 'source':
                target = prefix / parts[1]
                read(target if target.suffix == '.dsv' else target.with_suffix('.dsv'))
                continue
            if len(parts) < 3:
                raise RuntimeError('Invalid ROS environment hook: %s' % path)
            key, value = parts[1], ';'.join(parts[2:])
            if action == 'set':
                env[key] = value
            elif action == 'set-if-unset':
                env.setdefault(key, value)
            elif action in ('prepend-non-duplicate', 'prepend-non-duplicate-if-exists'):
                value = str(prefix / value) if value else str(prefix)
                if action.endswith('if-exists') and not Path(value).exists():
                    continue
                env[key] = os.pathsep.join([value] + [p for p in env.get(key, '').split(os.pathsep) if p and p != value])
            else:
                raise RuntimeError('Unsupported ROS hook: %s' % action)

    for package in sorted((prefix / 'share').glob('*/package.dsv')):
        read(package)
    # ROS and Unitree must use separate DDS domains/participants.
    env['ROS_DOMAIN_ID'] = env.get('R1_CAMERA_ROS_DOMAIN_ID', '42')
    env.setdefault('ROS_LOCALHOST_ONLY', '1')
    env['OMP_NUM_THREADS'] = '1'
    env['OPENBLAS_NUM_THREADS'] = '1'
    return env
