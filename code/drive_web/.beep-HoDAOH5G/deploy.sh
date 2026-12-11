#!/bin/sh
set -eu
cd /home/pi/code/drive_web
stage=$1
case "$stage" in .beep-????????) ;; *) exit 2 ;; esac
if ss -Hnt state established '( sport = :8000 )' | grep -q .; then
    echo 'Controller currently connected' >&2
    exit 3
fi
files='alarm_music.c alarm_music index.html drive_web.py'
for file in $files; do cp -p "$file" "$stage/$file.before"; done
sudo -v
rollback() {
    for file in $files; do cp -p "$stage/$file.before" "$stage/$file.rollback"; mv -f "$stage/$file.rollback" "$file"; done
    sudo -n systemctl restart cherry5-drive-web
}
trap rollback EXIT
for file in $files; do cp -p "$stage/$file" "$stage/$file.install"; mv -f "$stage/$file.install" "$file"; done
sudo -n systemctl restart cherry5-drive-web
for attempt in 1 2 3 4 5 6 7 8 9 10; do
    if curl -fsS --max-time 1 http://127.0.0.1:8000/ 2>/dev/null | grep -q 'id="beep"'; then
        trap - EXIT
        exit 0
    fi
    sleep .3
done
exit 1
