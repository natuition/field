#!/bin/sh
# Installs or updates the simulator in a development VM: deploy.sh [VM]
# Copies only what the simulator needs: never config/, which holds credentials.
set -eu
vm="${1:-field-ui}"
cd "$(dirname "$0")/../.."

ssh "$vm" 'command -v rsync >/dev/null && dpkg -s python3-venv >/dev/null 2>&1 || {
    sudo apt-get update -qq && sudo apt-get install -y -qq rsync python3-venv; }
sudo mkdir -p /opt/field-ui /opt/field-ui-venv && sudo chown dev: /opt/field-ui /opt/field-ui-venv'

rsync -a --delete --delete-excluded --relative --exclude __pycache__ \
    uiWebRobot/ui uiWebRobot/ui_api uiWebRobot/simulator uiWebRobot/static \
    uiWebRobot/ui_language.json uiWebRobot/setting_page.py \
    uiWebRobot/state_machine/Events.py uiWebRobot/state_machine/FrontEndObjects.py \
    tests deploy/ui-simulator "$vm:/opt/field-ui/"

ssh "$vm" 'set -e
[ -x /opt/field-ui-venv/bin/pip ] || python3 -m venv /opt/field-ui-venv
/opt/field-ui-venv/bin/pip install -q -r /opt/field-ui/deploy/ui-simulator/requirements.txt
sudo install -m 644 /opt/field-ui/deploy/ui-simulator/field-ui.service /etc/systemd/system/field-ui.service
sudo systemctl daemon-reload
sudo systemctl enable -q field-ui
sudo systemctl restart field-ui
for _ in 1 2 3 4 5 6 7 8 9 10; do
    curl -fsS -o /dev/null http://127.0.0.1:8000/api/v1/state && exit 0
    sleep 1
done
journalctl -u field-ui -n 30 --no-pager
exit 1'
echo "ok: http://$(ssh "$vm" hostname -I | cut -d' ' -f1):8000/ui/"
