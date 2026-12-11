#!/bin/sh
set -eu
cd /home/pi/code/drive_web
stage=$1
case "$stage" in .taunt-????????) ;; *) exit 2 ;; esac
sudo -n true
.venv/bin/python -m py_compile "$stage"/drive_web.py "$stage"/gimbal.py
shasum_expected='964d142e8b85d519bde14ca51b8c2a8613684c67586cbd48c711768f3b2a8fdd  drive_web.py
cbfae38edd584df699c171d787d44b630e110bc8c1e1b191fbbc058143c6bcec  gimbal.py
d4b179b40a5466bd8364176067c3f31497e1a9ef4bd4c3f61f235f2afc7d3857  index.html'
echo "$shasum_expected" | sha256sum -c -
files='drive_web.py gimbal.py index.html'
for f in $files; do cp -p "$f" "$stage/$f.before"; done
if ss -Hnt state established '( sport = :7000 or sport = :8000 or sport = :8200 )' | grep -q .; then
    echo 'Controller busy'; exit 3
fi
rollback() {
    for f in $files; do cp -p "$stage/$f.before" "$f"; done
    sudo -n systemctl restart cherry5-drive-web
}
trap rollback EXIT
for f in $files; do cp -p "$stage/$f" "$stage/$f.install"; mv -f "$stage/$f.install" "$f"; done
sudo -n systemctl restart cherry5-drive-web
for attempt in $(seq 1 25); do
    if curl -fsS --max-time 1 http://127.0.0.1:8200/ 2>/dev/null | grep -q 'button disabled data-gimbal="taunt"'; then
        trap - EXIT
        echo 'New controls live'
        exit 0
    fi
    sleep .3
done
exit 4
