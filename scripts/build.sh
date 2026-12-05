#!/bin/bash
SCRIPTS="$(cd "$(dirname "$0")" && pwd)"
source "$SCRIPTS/setup_env.sh"
cd "$SCRIPTS/.."
colcon build --symlink-install
