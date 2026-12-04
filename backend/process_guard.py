"""Linux subprocess entry point: stop owned ROS workers if the Hub disappears."""
import ctypes
import os
import signal
import sys


def main():
    parent = int(sys.argv[1])
    command = sys.argv[2:]
    if not command:
        raise SystemExit('Missing guarded command')
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.prctl(1, signal.SIGINT, 0, 0, 0) != 0:
        raise OSError(ctypes.get_errno(), 'Could not set parent-death signal')
    if os.getppid() != parent:
        return
    os.execv(command[0], command)


if __name__ == '__main__':
    main()
