#!/bin/bash
# Browser AWSIM (Simulator page of the competition site): instead of the native player, run AWSIM's web relay
# (web/aic_awsim). It hands the page dev.sh's race on ws://127.0.0.1:50050 and bridges it to ROS 2 for autoware-simulator.

RELAY_SRC=/aichallenge/simulator_scripts/web
export ROS_DOMAIN_ID=0
# Hosted Simulator pages the relay accepts besides localhost (comma-separated); set it empty for localhost only.
export AIC_AWSIM_ALLOW_ORIGINS="${AIC_AWSIM_ALLOW_ORIGINS-https://aichallenge-board.jsae.or.jp}"

# shellcheck disable=SC1091
source /autoware/install/setup.bash
export PYTHONPATH="${RELAY_SRC}${PYTHONPATH:+:${PYTHONPATH}}"
exec python3 -u -m aic_awsim.cli web-bridge -- \
    --venue citycircuit \
    --start-mode count \
    --start-count-seconds 5 \
    --vehicles 1 \
    --npcs 0 \
    --boosts 2 \
    --laps unlimited \
    --timeout 10000000.0 \
    --steer-source ackermann \
    --sound off \
    --collisions on \
    --handicap off \
    --wall-recovery off \
    --overtaking-lane off \
    --ranking off \
    --camera off \
    --lidar off
