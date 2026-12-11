#!/bin/sh
set -eu
project=/home/pi/code/drive_web
motor_unit=cherry5-drive-motor
web_unit=cherry5-drive-web

if ! systemctl is-active --quiet "$motor_unit"; then
    if ss -H -ltn 'sport = :2001' | grep -q .; then
        echo "2001/TCP is already in use. Check: ss -ltnp 'sport = :2001'" >&2
        exit 1
    fi
    systemd-run --collect --unit="$motor_unit" -p Type=exec \
        -p StandardOutput=append:/run/cherry5-drive-motor.log \
        "$project/task26_motor" 2001
fi
if ! systemctl is-active --quiet "$web_unit"; then
    systemd-run --collect --unit="$web_unit" -p Type=exec -p User=pi -p SupplementaryGroups=gpio \
        "$project/.venv/bin/python" "$project/drive_web.py"
fi
