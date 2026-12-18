#!/usr/bin/env bash
# Unit tests on synthetic fixtures (no KITTI needed). Unsets PYTHONPATH so a sourced ROS install cannot inject pytest plugins.
set -euo pipefail
cd "$(dirname "$0")"
env -u PYTHONPATH PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q tests
