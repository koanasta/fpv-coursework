#!/bin/bash
cd "$(dirname "$0")/../src/maze_flight"
python3 -m pytest test -v --cov=maze_flight --cov-report=term-missing "$@"
