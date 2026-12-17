#!/bin/bash
# dev.sh と同じレースを、ブラウザ版 AWSIM との中継で動かす
AWSIM_DIRECTORY=/aichallenge/simulator/AWSIM-web exec bash "$(dirname "$0")/dev.sh" "$@"
