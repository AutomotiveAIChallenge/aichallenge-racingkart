#!/bin/bash
# Browser AWSIM (aic-next Simulator page): instead of the native player, run AWSIM's web relay. It hands the
# page dev.sh's race on ws://127.0.0.1:50050 and bridges it to ROS 2 for autoware-simulator.
# aic-next's scripts/sync-awsim.sh places the relay (AWSIM tools/aic_awsim/src) in simulator/AWSIM-web/src.

RELAY_SRC=/aichallenge/simulator/AWSIM-web/src
export ROS_DOMAIN_ID=0
# Hosted Simulator pages the relay accepts besides localhost (comma-separated).
export AIC_AWSIM_ALLOW_ORIGINS="${AIC_AWSIM_ALLOW_ORIGINS:-https://aichallenge-board.jsae.or.jp,https://dev.aichallenge-board.jsae.or.jp}"

if [[ ! -f ${RELAY_SRC}/aic_awsim/web_bridge.py ]]; then
    echo "[ERROR] ${RELAY_SRC}/aic_awsim not found; place the relay with aic-next's scripts/sync-awsim.sh" >&2
    exit 1
fi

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
