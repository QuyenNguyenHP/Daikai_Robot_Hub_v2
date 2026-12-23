"""Build a ROS-only subprocess environment without loading ROS into Unitree Python."""
import os
from pathlib import Path


ROS2_DISTROS = ('jazzy', 'humble', 'foxy')


def ros_prefix(env=None):
    """ROS2 install prefix: R1_ROS_PREFIX, else /opt/ros/$ROS_DISTRO, else the
    first installed ROS2 distro (Jetson Orin: foxy; ROS1 noetic is skipped)."""
    env = os.environ if env is None else env
    if env.get('R1_ROS_PREFIX'):
        return Path(env['R1_ROS_PREFIX'])
    if env.get('ROS_DISTRO'):
        return Path('/opt/ros/' + env['ROS_DISTRO'])
    for distro in ROS2_DISTROS:
        candidate = Path('/opt/ros/' + distro)
        if (candidate / 'share/rclpy').is_dir():
            return candidate
    return Path('/opt/ros/' + ROS2_DISTROS[0])


def ros_environment(overlays=()):
    """Environment for ROS2 subprocesses; `overlays` are extra install prefixes
    (for example the lidar colcon workspace) applied on top of the base prefix."""
    env = os.environ.copy()
    localhost_only = env.get('ROS_LOCALHOST_ONLY', '1')
    env['PYTHONNOUSERSITE'] = '1'
    # Do not inherit a backend virtualenv's Python search path into ROS.
    env.pop('PYTHONHOME', None)
    env.pop('PYTHONPATH', None)
    # Unitree's Cyclone interface selection must not leak into ROS workers.
    env.pop('CYCLONEDDS_URI', None)
    if env.get('R1_ROS_RMW_IMPLEMENTATION'):
        env['RMW_IMPLEMENTATION'] = env['R1_ROS_RMW_IMPLEMENTATION']
    if env.get('R1_ROS_CYCLONEDDS_URI'):
        env['CYCLONEDDS_URI'] = env['R1_ROS_CYCLONEDDS_URI']
    prefix = ros_prefix(env)
    if not (prefix / 'share').is_dir():
        raise RuntimeError('ROS2 not found at %s. Set R1_ROS_PREFIX.' % prefix)
    visited = set()

    def read(path, prefix):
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
                read(target if target.suffix == '.dsv' else target.with_suffix('.dsv'), prefix)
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

    for base in (prefix, *[Path(overlay) for overlay in overlays]):
        for package in sorted((base / 'share').glob('*/package.dsv')):
            read(package, base)
    # ROS and Unitree must use separate DDS domains/participants.
    env['ROS_DOMAIN_ID'] = env.get('R1_CAMERA_ROS_DOMAIN_ID', '42')
    # ROS package hooks default this to 0; our camera workers default to local.
    env['ROS_LOCALHOST_ONLY'] = localhost_only
    # Every ROS process is one participant; Nav2, the lidar stack and the camera
    # together exceed Cyclone's default of 10 automatic participant indices.
    if env.get('RMW_IMPLEMENTATION') == 'rmw_cyclonedds_cpp' and env['ROS_LOCALHOST_ONLY'] == '1' and not env.get('CYCLONEDDS_URI'):
        env['CYCLONEDDS_URI'] = ('<CycloneDDS><Domain><General><NetworkInterfaceAddress>lo</NetworkInterfaceAddress>'
                                '<AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>64</MaxAutoParticipantIndex>'
                                '<Peers><Peer Address="localhost"/></Peers></Discovery></Domain></CycloneDDS>')
    env['OMP_NUM_THREADS'] = '1'
    env['OPENBLAS_NUM_THREADS'] = '1'
    return env
