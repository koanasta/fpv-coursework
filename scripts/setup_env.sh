#!/bin/bash
export GZ_VERSION=harmonic
export PATH=$HOME/.local/bin:$PATH
if [ -f "$HOME/venv-ardupilot/bin/activate" ]; then
    source "$HOME/venv-ardupilot/bin/activate"
fi
source /opt/ros/jazzy/setup.bash
source "$HOME/ardu_ws/install/setup.bash"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -f "$REPO_DIR/install/setup.bash" ]; then
    source "$REPO_DIR/install/setup.bash"
fi
export SDF_PATH=$SDF_PATH:$HOME/ardu_ws/install/ardupilot_gz_description/share/ardupilot_gz_description/models
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$HOME/ardu_ws/install/ardupilot_gazebo/share
