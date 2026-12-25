"""Prevent the integrated owner from competing with calibration applications."""
import fcntl
import json
import os
from pathlib import Path


def guard_path():
    root = Path(os.environ.get('XDG_DATA_HOME', Path.home()/'.local/share'))/'pickplace-workbench'
    root.mkdir(parents=True, exist_ok=True)
    return root/'production-stress.lock'


def check_production_closed():
    with guard_path().open('a+b') as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('Close PCB Production Stress Test before opening a calibration app') from exc


class ProductionReservation:
    def __init__(self):
        self.stream = guard_path().open('a+b')
        try:
            fcntl.flock(self.stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
            from launcher.processes import external_instances
            peers = external_instances('pcbvision.preview') + external_instances('fr3_cartesian')
            from .robot_link_client import descriptor_path
            if descriptor_path().exists():
                try:
                    pid = int(json.loads(descriptor_path().read_text())['pid'])
                    if pid != os.getpid():
                        os.kill(pid, 0)
                        peers.append(pid)
                except (ProcessLookupError, FileNotFoundError):
                    pass
            if peers:
                raise RuntimeError(f'Close Camera Preview and FR3 Studio normally first (PID {sorted(set(peers))})')
        except Exception:
            self.stream.close()
            raise

    def close(self):
        self.stream.close()
