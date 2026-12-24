"""Ensure a killed supervisor cannot leave guarded ROS workers running."""
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path


@unittest.skipUnless(sys.platform == 'linux', 'Linux parent-death signal')
class ProcessGuardTests(unittest.TestCase):
    def test_ros_child_survives_request_worker_exit(self):
        from backend.shared.camera.ros2_camera import Ros2CameraService

        service = Ros2CameraService()
        service.python = sys.executable
        with tempfile.TemporaryDirectory() as directory:
            ready = Path(directory) / 'ready'
            release = threading.Event()
            command = [sys.executable, '-c',
                       'from pathlib import Path; import sys,time; Path(sys.argv[1]).touch(); time.sleep(30)',
                       str(ready)]

            def request():
                service._launch('bridge', command, os.environ.copy())
                release.wait(5)

            thread = threading.Thread(target=request)
            thread.start()
            try:
                deadline = time.monotonic() + 4
                while not ready.exists() and time.monotonic() < deadline:
                    time.sleep(0.02)
                self.assertTrue(ready.exists())
                process = service._processes['bridge']
                release.set()
                thread.join(2)
                self.assertFalse(thread.is_alive())
                with self.assertRaises(subprocess.TimeoutExpired):
                    process.wait(timeout=0.3)
            finally:
                release.set()
                thread.join(2)
                service.shutdown()

    def test_child_exits_if_supervisor_is_killed(self):
        with tempfile.TemporaryDirectory() as directory:
            pidfile = Path(directory) / 'child.pid'
            parent_code = "import os,subprocess,sys,time; p=subprocess.Popen([sys.executable,'-m','backend.infrastructure.process.guard',str(os.getpid()),sys.executable,'-c',\"import os,time; open(%r,'w').write(str(os.getpid())); time.sleep(60)\"]); time.sleep(60)" % str(pidfile)
            parent = subprocess.Popen([sys.executable, '-c', parent_code], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            child_pid = None
            try:
                deadline = time.monotonic() + 5
                while not pidfile.exists() and time.monotonic() < deadline:
                    time.sleep(0.02)
                self.assertTrue(pidfile.exists())
                child_pid = int(pidfile.read_text())
                parent.kill()
                parent.wait(timeout=3)
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    stat = Path('/proc/%d/stat' % child_pid)
                    if not stat.exists() or stat.read_text().split()[2] == 'Z':
                        break
                    time.sleep(0.02)
                else:
                    self.fail('Guarded child survived supervisor death')
            finally:
                if parent.poll() is None:
                    parent.kill()
                parent.wait(timeout=3)
                if child_pid is not None:
                    try:
                        os.kill(child_pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
