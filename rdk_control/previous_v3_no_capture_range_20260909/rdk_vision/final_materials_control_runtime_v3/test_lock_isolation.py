#!/usr/bin/env python3
"""Linux-only real FD inheritance regression; no ROS, nginx or vehicle needed."""
import os
import subprocess
import sys
import tempfile
import unittest

from vision_lock_owner import start_child


@unittest.skipUnless(sys.platform.startswith("linux"), "requires Linux flock")
class LockIsolationTest(unittest.TestCase):
    def test_live_descendant_does_not_keep_lock(self):
        import fcntl
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "test.lock")
            descriptor = os.open(path, os.O_RDWR | os.O_CREAT, 0o600)
            child = None
            probe = None
            try:
                fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
                child = start_child([sys.executable, "-c", "import time; time.sleep(30)"], descriptor)
                probe = os.open(path, os.O_RDWR)
                with self.assertRaises(BlockingIOError):
                    fcntl.flock(probe, fcntl.LOCK_EX | fcntl.LOCK_NB)
                os.close(descriptor)
                descriptor = None
                # The child is still alive, like a surviving nginx daemon.
                self.assertIsNone(child.poll())
                fcntl.flock(probe, fcntl.LOCK_EX | fcntl.LOCK_NB)
            finally:
                if descriptor is not None:
                    os.close(descriptor)
                if probe is not None:
                    os.close(probe)
                if child is not None:
                    child.terminate()
                    child.wait(timeout=5)


if __name__ == "__main__":
    unittest.main()
