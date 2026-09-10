#!/usr/bin/env python3
"""Hold the vision lock outside all ROS/nginx descendants."""

import os
from pathlib import Path
import signal
import subprocess
import sys

LOCK = Path("/tmp/rescue-switching-vision.lock")


def start_child(command, descriptor):
    # Both protections are intentional: CLOEXEC prevents exec inheritance;
    # close_fds also excludes the descriptor when subprocess starts the shell.
    os.set_inheritable(descriptor, False)
    environment = dict(os.environ, VISION_LOCK_OWNER_PID=str(os.getpid()))
    return subprocess.Popen(command, env=environment, close_fds=True)


def main():
    import fcntl
    if len(sys.argv) < 2:
        print("Usage: vision_lock_owner.py bash start_switching_depth.sh", file=sys.stderr)
        return 2
    descriptor = os.open(LOCK, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    try:
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print("Switching vision already running (or old v2 nginx still holds the lock).", file=sys.stderr)
            return 2
        child = None
        pending_signal = None

        def forward(signum, _frame):
            nonlocal pending_signal
            pending_signal = signum
            if child is not None and child.poll() is None:
                try:
                    child.send_signal(signum)
                except ProcessLookupError:
                    pass

        signal.signal(signal.SIGINT, forward)
        signal.signal(signal.SIGTERM, forward)
        child = start_child(sys.argv[1:], descriptor)
        if pending_signal is not None:
            forward(pending_signal, None)
        return child.wait()
    finally:
        # No unlink: release the actual locked inode after supervisor cleanup.
        os.close(descriptor)


if __name__ == "__main__":
    raise SystemExit(main())
