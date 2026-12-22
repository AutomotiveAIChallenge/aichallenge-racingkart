#!/bin/bash
# Browser AWSIM (Simulator page of the competition site): instead of the native player, run AWSIM's web relay
# (web/aic_awsim). It hands the page dev.sh's race on ws://127.0.0.1:50050 and bridges it to ROS 2 for autoware-simulator.

export ROS_DOMAIN_ID=0

# shellcheck disable=SC1091
source /autoware/install/setup.bash
export PYTHONPATH="/aichallenge/simulator_scripts/web${PYTHONPATH:+:${PYTHONPATH}}"
# Besides localhost, accept the competition site's Simulator page (served from the site or its awsim. host; production and dev).
exec python3 -u -m aic_awsim.cli web-bridge \
    --allow-origin https://aichallenge-board.jsae.or.jp \
    --allow-origin https://awsim.aichallenge-board.jsae.or.jp \
    --allow-origin https://dev.aichallenge-board.jsae.or.jp \
    --allow-origin https://awsim.dev.aichallenge-board.jsae.or.jp \
    -- \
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
