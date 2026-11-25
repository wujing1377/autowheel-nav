#!/bin/bash
set -e
mkdir -p /tmp/runtime-root
chmod 700 /tmp/runtime-root
source /opt/ros/jazzy/setup.bash
if [ -f /workspace/install/setup.bash ]; then
  source /workspace/install/setup.bash
fi
exec "$@"
