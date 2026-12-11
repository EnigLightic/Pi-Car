#!/bin/sh
set -eu
cd /home/pi/code/drive_web
stage=$1
case "$stage" in .control8200-????????) ;; *) exit 2 ;; esac
if ss -Hnt state established 'sport = :8000' | grep -q .; then
    echo "Drive controller in use"; exit 3
fi
for item in '23060:./car_server1 8888' '23139:python web.py'; do
    pid=${item%%:*}
    [ "$(sudo -n readlink /proc/"$pid"/cwd)" = /home/pi/code ]
    [ "$(ps -p "$pid" -o args=)" = "${item#*:}" ]
done
files='drive_web.py index.html requirements.txt start.sh'
for f in $files; do cmp "$f" "$stage/$f.before"; done
rollback() {
    sudo -n systemctl stop cherry5-drive-web || true
    for f in $files; do cp -p "$stage/$f.before" "$f"; done
    sudo -n sh ./start.sh
}
trap rollback EXIT
sudo -n kill -TERM 23139
sleep .2
sudo -n kill -TERM 23060
sudo -n systemctl stop cherry5-drive-web
for f in $files gimbal.py; do
    cp "$stage/$f" "$stage/$f.install"
    if [ "$f" = start.sh ]; then chmod 755 "$stage/$f.install"; fi
    mv -f "$stage/$f.install" "$f"
done
sudo -n sh ./start.sh
for wait in $(seq 1 25); do
    if curl -fsS --max-time 1 http://127.0.0.1:8200/ 2>/dev/null | grep -q 'body class="combined"'; then
        curl -fsS --max-time 2 http://127.0.0.1:7000/state
        curl -fsS --max-time 2 -o /dev/null http://127.0.0.1:8000/
        trap - EXIT
        exit 0
    fi
    sleep .25
done
exit 4
