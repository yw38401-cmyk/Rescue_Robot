#!/usr/bin/env python3
"""Inspect/release the known orphan-nginx vision lock; never unlink the lock."""

import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import signal
import time

LOCK = Path("/tmp/rescue-switching-vision.lock")
VISION_NAMES = {
    "mipi_cam", "stereonet_model_node", "start_switching_depth.sh",
    "start_final_materials_control_vision.sh", "final_materials_switching_web.py",
    "final_materials_nearest_align_web.py", "ordinary_core_nearest_align_web.py",
    "final_materials_yolov5_camera_web.py", "final_materials_yolov5_camera_web_low_load.py",
}


@dataclass(frozen=True)
class Process:
    pid: int
    parent: int
    started: int
    name: str
    command: str
    holds_lock: bool
    holds_fd9: bool


def scan_processes(identity):
    processes = []
    for directory in Path("/proc").iterdir():
        if not directory.name.isdecimal():
            continue
        try:
            stat = (directory / "stat").read_text()
            fields = stat[stat.rfind(")") + 2:].split()
            name = (directory / "comm").read_text().strip()
            command = (directory / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
            holds_lock = False
            holds_fd9 = False
            for descriptor in (directory / "fd").iterdir():
                try:
                    info = descriptor.stat()
                except FileNotFoundError:
                    continue
                if (info.st_dev, info.st_ino) == identity:
                    holds_lock = True
                    if descriptor.name == "9":
                        holds_fd9 = True
            processes.append(Process(int(directory.name), int(fields[1]), int(fields[19]),
                                     name, command, holds_lock, holds_fd9))
        except (FileNotFoundError, ProcessLookupError):
            continue
        # Permission errors intentionally propagate: an incomplete process view
        # is not evidence that the camera has stopped.
    return processes


def select_orphan_master(processes, own_pid):
    others = [process for process in processes if process.pid != own_pid]
    for process in others:
        names = {Path(word).name for word in process.command.split()}
        if process.name in VISION_NAMES or names.intersection(VISION_NAMES):
            raise RuntimeError(f"Vision/camera still running: PID {process.pid}; stop it normally first")
    holders = [process for process in others if process.holds_lock]
    if not holders:
        raise RuntimeError("Lock busy but no identifiable holder; no signal sent")
    for process in holders:
        if process.name != "nginx" or not process.holds_fd9:
            raise RuntimeError(f"Unknown lock holder PID {process.pid}; no signal sent")
    masters = [process for process in holders
               if process.parent == 1
               and process.command == "nginx: master process ./sbin/nginx -p ."]
    if len(masters) != 1:
        raise RuntimeError("Not the known single orphan nginx master; no signal sent")
    master = masters[0]
    for process in holders:
        if process.pid == master.pid:
            continue
        if process.parent != master.pid or process.command != "nginx: worker process":
            raise RuntimeError("Unrelated nginx/other holder present; no signal sent")
    return master


def operate(release):
    import fcntl

    if os.geteuid() != 0:
        raise RuntimeError("Run with sudo so all lock holders can be inspected")
    try:
        descriptor = os.open(LOCK, os.O_RDONLY | os.O_NOFOLLOW)
    except FileNotFoundError:
        print("No lock file: nothing to release.")
        return 0
    try:
        info = os.fstat(descriptor)
        identity = (info.st_dev, info.st_ino)

        def acquire():
            # The inode must remain the original one. Never 'fix' a lock by
            # removing/recreating its filename, which could allow two owners.
            current = LOCK.stat(follow_symlinks=False)
            if (current.st_dev, current.st_ino) != identity:
                raise RuntimeError("Lock path changed during inspection; abort")
            try:
                fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
                return True
            except BlockingIOError:
                return False

        if acquire():
            print("Lock is already free. No process stopped; file preserved.")
            return 0
        master = select_orphan_master(scan_processes(identity), os.getpid())
        print(f"Known orphan nginx master PID {master.pid}: {master.command}")
        if not release:
            print("Check only. Stop the vehicle, then run again with --release to send SIGQUIT.")
            return 0
        if not hasattr(os, "pidfd_open") or not hasattr(signal, "pidfd_send_signal"):
            raise RuntimeError("pidfd support required to avoid signalling a reused PID; no signal sent")
        pid_descriptor = os.pidfd_open(master.pid)
        try:
            # Recheck after pinning the process identity, immediately before the
            # only destructive operation. Do not use killall, pkill or SIGKILL.
            confirmed = select_orphan_master(scan_processes(identity), os.getpid())
            if confirmed != master:
                raise RuntimeError("Holder identity changed; no signal sent")
            signal.pidfd_send_signal(pid_descriptor, signal.SIGQUIT)
        finally:
            os.close(pid_descriptor)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if acquire():
                print("Lock released; matching nginx service stopped. Lock file preserved.")
                return 0
            time.sleep(0.2)
        raise RuntimeError("nginx has not released the lock within 10 s; no forced kill performed")
    finally:
        os.close(descriptor)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--release", action="store_true", help="gracefully stop only the verified orphan nginx")
    args = parser.parse_args()
    try:
        return operate(args.release)
    except (OSError, RuntimeError) as error:
        print("REFUSED: " + str(error))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
