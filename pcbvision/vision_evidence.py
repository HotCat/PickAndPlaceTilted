"""Local failure evidence for stress tests; never changes motion or detector gates."""
from datetime import datetime, timezone
import os
from pathlib import Path
import uuid

import cv2
from launcher.config import atomic_json


def save_failure(frame, metadata, *, root=None):
    root = Path(root) if root is not None else (
        Path(os.environ.get('XDG_STATE_HOME', Path.home()/'.local/state')) /
        'pickplace-workbench/production-stress/vision-failures')
    # Unique directory, no profile-supplied path components. Keep native raw
    # pixels for replay with that profile's lens calibration, not the overlay.
    stamp = datetime.now(timezone.utc)
    folder = root / (stamp.strftime('%Y%m%dT%H%M%S.%fZ')+'-'+uuid.uuid4().hex[:8])
    folder.mkdir(parents=True, exist_ok=False)
    if not cv2.imwrite(str(folder/'native.png'), frame):
        raise OSError('Failed to save native rejected image')
    atomic_json(folder/'diagnostics.json', dict(metadata, saved_at_utc=stamp.isoformat(),
                image='native.png', pixel_space='raw native; apply matching saved intrinsics for replay',
                native_size=[int(frame.shape[1]), int(frame.shape[0])]))
    return folder
