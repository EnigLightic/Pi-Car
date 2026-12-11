#!/bin/sh
set -eu
cd /home/pi/code/drive_web
stage=$1
case "$stage" in .task26-????????) ;; *) exit 2 ;; esac
for f in index.html drive_web.py start.sh; do cp -p "$f" "$stage/$f.before"; done
if ss -Hnt state established '( sport = :8000 or sport = :2001 )' | grep -q .; then
    echo "controller in use" >&2
    exit 3
fi
sudo -v
rollback() {
    sudo -n systemctl stop cherry5-drive-web.service cherry5-drive-motor.service || true
    for f in index.html drive_web.py start.sh; do cp -p "$stage/$f.before" "$f"; done
    sudo -n sh ./start.sh
}
trap rollback EXIT
sudo -n systemctl stop cherry5-drive-web.service cherry5-drive-motor.service
for f in index.html drive_web.py start.sh task26_motor task26_motor.c alarm_music alarm_music.c; do
    cp -p "$stage/$f" "$stage/$f.install"
    mv "$stage/$f.install" "$f"
done
sudo -n sh ./start.sh
sleep 1
systemctl is-active --quiet cherry5-drive-web.service
systemctl is-active --quiet cherry5-drive-motor.service
curl --noproxy '*' --max-time 3 -fsS http://127.0.0.1:8000/ >/dev/null
trap - EXIT
