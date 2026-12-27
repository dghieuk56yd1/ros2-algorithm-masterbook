#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
exec "$@"            # the program replaces bash, so that docker stop reaches it
