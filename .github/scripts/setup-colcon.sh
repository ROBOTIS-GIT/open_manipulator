#!/usr/bin/env bash
set -eu

# action-ros-ci clears ~/.colcon before the build.
defaults=$(mktemp)
printf '%s\n' '{"test": {"python-testing": "pytest"}}' > "$defaults"
echo "COLCON_DEFAULTS_FILE=$defaults" >> "$GITHUB_ENV"
