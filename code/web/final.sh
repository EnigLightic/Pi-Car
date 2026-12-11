#!/bin/sh
# final.sh —— 一键启动：电机后台 + 网页 + 红外遥控（可选摄像头）
#
# 用法：sudo sh <仓库>/code/drive_web/final.sh [--with-camera]
#
# 车轮只有一个写者：网页空闲时由红外遥控驱动；网页一开始驱动车轮（方向键
# 或自动模式），红外遥控自动让位；停车或断连后自动交还给红外遥控。
#
# 网页服务以 root 运行（仓库放在 /root/Pi-Car，pi 用户无法穿行 /root）。
set -eu

# 脚本自身所在目录就是 web 目录，它上一级就是仓库的 code/ 目录。
project=$(cd "$(dirname "$0")" && pwd -P)
code=$(dirname "$project")
motor_unit=cherry5-drive-motor
web_unit=cherry5-drive-web

# ─────────────────────────────────────────────────────────────
#  红外遥控：以后要改名，只改下面这一行
#     把 ir_car.c 改成 new_name.c → 二进制自动变成 new_name
#     （脚本会按需重新编译，并把新路径传给网页后台）
# ─────────────────────────────────────────────────────────────
ir_source=$code/remote/ir_car.c
# ─────────────────────────────────────────────────────────────
ir_program=${ir_source%.c}

if [ "$#" -gt 1 ] || { [ "$#" -eq 1 ] && [ "$1" != "--with-camera" ]; }; then
    echo "Usage: $0 [--with-camera]" >&2
    exit 2
fi

# 1) LIRC 接收服务
if ! systemctl is-active --quiet lircd; then
    systemctl start lircd
fi
tries=0
while [ ! -S /run/lirc/lircd ]; do
    tries=$((tries + 1))
    if [ "$tries" -gt 25 ]; then
        echo "LIRC socket /run/lirc/lircd missing." >&2
        exit 1
    fi
    sleep 0.2
done

# 2) 红外遥控程序：源码比二进制新就重新编译
if [ -f "$ir_source" ]; then
    if [ ! -x "$ir_program" ] || [ "$ir_source" -nt "$ir_program" ]; then
        echo "building $ir_program from $ir_source"
        gcc -O2 -o "$ir_program" "$ir_source" -lwiringPi -llirc_client
    fi
elif [ ! -x "$ir_program" ]; then
    echo "Neither $ir_source nor $ir_program found." >&2
    exit 1
fi

# 3) 电机后台
if ! systemctl is-active --quiet "$motor_unit"; then
    if ss -H -ltn 'sport = :2001' | grep -q .; then
        echo "2001/TCP is already in use. Check: ss -ltnp 'sport = :2001'" >&2
        exit 1
    fi
    systemd-run --collect --unit="$motor_unit" -p Type=exec \
        -p StandardOutput=append:/run/cherry5-drive-motor.log \
        "$code/motor/task26_motor" --local-only 2001
fi

# 4) 网页与红外遥控。程序路径变了就重启网页单元，让新程序生效。
if systemctl is-active --quiet "$web_unit"; then
    running=$(systemctl show -p ExecStart --value "$web_unit" 2>/dev/null || true)
    case "$running" in
        *"$ir_program"*) : ;;
        *) systemctl stop "$web_unit" ;;
    esac
fi
if ! systemctl is-active --quiet "$web_unit"; then
    if ss -H -ltn 'sport = :8200' | grep -q .; then
        echo "8200/TCP is already in use. Check: ss -ltnp 'sport = :8200'" >&2
        exit 1
    fi
    systemd-run --collect --unit="$web_unit" -p Type=exec -p User=root \
        -p 'SupplementaryGroups=gpio i2c video' \
        "$project/.venv/bin/python" "$project/drive_web.py" \
        --combined-port 8200 --ir-program "$ir_program"
fi

# 5) 摄像头（可选；不开时也随时能在 /manual/ 页面里启停）
if [ "$#" -eq 1 ] && ! systemctl is-active --quiet cherry5-camera; then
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
    systemd-run --collect --unit=cherry5-camera -p Type=exec -p User=pi \
        -p SupplementaryGroups=video -p "WorkingDirectory=$streamer" \
        "$streamer/mjpg_streamer" \
        -i "./input_uvc.so -d $camera -r 640x480 -f 15 -y -q 75 -n" \
        -o "./output_http.so -p 8080 -w ./www -n"
fi

sleep 1
echo "== 状态 =="
systemctl is-active "$motor_unit" "$web_unit" || true
if ! systemctl is-active --quiet cherry5-camera; then
    echo "摄像头：未启动（可在 /manual/ 页面打开）"
fi
pgrep -a -f "$ir_program --drive" || echo "红外遥控：未运行，查看 journalctl -u $web_unit"
