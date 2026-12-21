#!/bin/sh
# Build and run the host test of robot_firmware (see sim.cpp).
set -e
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wno-unused-function -Istubs -I../robot_firmware -include array \
    -o /tmp/robot_firmware_host_test firmware.cpp sim.cpp
/tmp/robot_firmware_host_test
