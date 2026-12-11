#!/bin/sh
set -eu
# 脚本自身所在目录就是 web 目录（仓库即运行目录，不再写死绝对路径）。
project=$(cd "$(dirname "$0")" && pwd -P)
code=$(dirname "$project")
motor_unit=cherry5-drive-motor
web_unit=cherry5-drive-web
if [ "$#" -gt 1 ] || { [ "$#" -eq 1 ] && [ "$1" != "--with-camera" ]; }; then
    echo "Usage: $0 [--with-camera]" >&2
    exit 2
fi

if ! systemctl is-active --quiet "$motor_unit"; then
    if ss -H -ltn 'sport = :2001' | grep -q .; then
        echo "2001/TCP is already in use. Check: ss -ltnp 'sport = :2001'" >&2
        exit 1
    fi
    systemd-run --collect --unit="$motor_unit" -p Type=exec \
        -p StandardOutput=append:/run/cherry5-drive-motor.log \
        "$code/motor/task26_motor" --local-only 2001
fi
if ! systemctl is-active --quiet "$web_unit"; then
    systemd-run --collect --unit="$web_unit" -p Type=exec -p User=root -p 'SupplementaryGroups=gpio i2c video' \
        "$project/.venv/bin/python" "$project/drive_web.py" --combined-port 8200
fi

if [ "$#" -eq 0 ] || systemctl is-active --quiet cherry5-camera; then
    exit 0
fi
camera=/dev/v4l/by-id/usb-Generic_USB2.0_PC_CAMERA-video-index0
streamer=/home/pi/mjpg-streamer/mjpg-streamer-experimental
if [ ! -e "$camera" ] || [ ! -x "$streamer/mjpg_streamer" ]; then
    echo "Camera device or mjpg_streamer unavailable." >&2
    exit 1
fi
if ss -H -ltn 'sport = :8080' | grep -q .; then
    echo "8080/TCP is already in use. Check: ss -ltnp 'sport = :8080'" >&2
    exit 1
fi
systemd-run --collect --unit=cherry5-camera -p Type=exec -p User=pi -p SupplementaryGroups=video \
    -p "WorkingDirectory=$streamer" "$streamer/mjpg_streamer" \
    -i "./input_uvc.so -d $camera -r 640x480 -f 15 -y -q 75 -n" \
    -o "./output_http.so -p 8080 -w ./www -n"
