#!/bin/sh
# Real code of the robot on fake hardware, in a container of a development VM: run.sh [VM] [tests.robot.test_robot.ZoneTest …]
# The credentials of config/ are blanked before anything leaves this machine.
set -eu
vm="${1:-field-ui}"
[ $# -eq 0 ] || shift
cd "$(dirname "$0")/../.."
copy=$(mktemp -d)
trap 'rm -rf "$copy"' EXIT
tar -c --exclude=__pycache__ --exclude=uiWebRobot/logs uiWebRobot shared_class tests adapters.py navigation.py utility.py \
    notification.py safe_import_of_config.py | tar -x -C "$copy"
mkdir "$copy/config"
sed -E 's/^([A-Z_0-9]*(NTRIP|USER|PASS|TOKEN|KEY|MOUNT|CASTER|HOST|URL|SECRET)[A-Z_0-9]* *= *)["'\''].*/\1"test"/' \
    config/config_v20_defaults.py > "$copy/config/config.py"
rsync -a --delete "$copy/" "$vm:robot-tests/"
ssh "$vm" "cd robot-tests && sudo docker build -q -t robot-tests -f tests/robot/Dockerfile . >/dev/null &&
    sudo docker run --rm --init --network none robot-tests python -m unittest -v ${*:-tests.robot.test_robot}"
