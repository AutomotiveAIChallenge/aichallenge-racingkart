#!/bin/bash
# Browser AWSIM (aic-next Simulator page): the relay below stands in for AWSIM.x86_64,
# hands the page dev.sh's race and bridges it to ROS 2 for autoware-simulator.
# Place it with AWSIM's scripts/deploy_web.sh (aichallenge/simulator/AWSIM-web).

AWSIM_DIRECTORY=/aichallenge/simulator/AWSIM-web
export ROS_DOMAIN_ID=0
# Hosted simulator pages the relay accepts besides localhost (comma-separated).
export AIC_AWSIM_ALLOW_ORIGINS="${AIC_AWSIM_ALLOW_ORIGINS:-https://dev.aichallenge-board.jsae.or.jp}"

if [[ ! -x ${AWSIM_DIRECTORY}/AWSIM.x86_64 ]]; then
    echo "[ERROR] ${AWSIM_DIRECTORY}/AWSIM.x86_64 not found; place the relay with AWSIM's scripts/deploy_web.sh" >&2
    exit 1
fi

exec "${AWSIM_DIRECTORY}/AWSIM.x86_64" \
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
