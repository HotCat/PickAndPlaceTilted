#!/usr/bin/env bash
# Launching this app authorizes automatic startup alignment and home movement.
# Close Studio/Preview first; all calibration is read from their existing files.
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$project_dir"
exec "$project_dir/.venv-camera/bin/python" -u -m pcbvision.production "$@"
