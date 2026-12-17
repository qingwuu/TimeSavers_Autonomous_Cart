#!/usr/bin/env bash
set -e
if ! command -v ros2 >/dev/null; then
  source /opt/ros/jazzy/setup.bash
fi
cd "$(dirname "${BASH_SOURCE[0]}")"
# UDP only: the Jetson's FastDDS shared-memory transport silently loses messages (see ros/config/fastdds_udp_only.xml)
export FASTRTPS_DEFAULT_PROFILES_FILE="$(cd .. && pwd)/ros/config/fastdds_udp_only.xml"
python=python3
if [[ -x .venv/bin/python ]]; then python=.venv/bin/python; fi
exec "$python" app.py --mode live --host 127.0.0.1 --port 18080 "$@"
