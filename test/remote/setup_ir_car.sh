#!/bin/bash
# Run as root after confirming the IR receiver output on BCM GPIO4 is 3.3 V safe.
set -euo pipefail

fail() {
    printf '%s\n' "$*" >&2
    exit 1
}

[[ $EUID == 0 ]] || fail 'Run with sudo or from the root terminal.'
exec 9>/run/lock/cherry5-ir-setup.lock
flock -n 9 || fail 'The IR setup is already running.'

source_dir=$(cd -- "$(dirname -- "$0")" && pwd)
remote_config="$source_dir/cherry5-car.lircd.conf"
boot_config=/boot/firmware/config.txt
lirc_options=/etc/lirc/lirc_options.conf
installed_remote=/etc/lirc/lircd.conf.d/cherry5-car.lircd.conf
overlay_line=dtoverlay=gpio-ir,gpio_pin=4

[[ -f $remote_config && -f $boot_config && -f $lirc_options &&
   -f /boot/firmware/overlays/gpio-ir.dtbo ]] || fail 'An IR setup file is missing.'
lirc-lsremotes "$remote_config" | grep -F 'cherry5_car' >/dev/null \
    || fail 'LIRC could not read the cherry5_car remote configuration.'

overlay_setting=$(awk '
    /^[[:space:]]*\[/ { section = $0 }
    /^[[:space:]]*dtoverlay[[:space:]]*=[[:space:]]*gpio-ir([[:space:],#]|$)/ {
        found++
        if ((section == "" || section ~ /^[[:space:]]*\[all\][[:space:]]*$/) &&
            $0 ~ /^[[:space:]]*dtoverlay[[:space:]]*=[[:space:]]*gpio-ir,gpio_pin=4[[:space:]]*(#.*)?$/)
            matching++
    }
    END {
        if (found == 0) print "absent"
        else if (found == 1 && matching == 1) print "present"
        else print "conflict"
    }
' "$boot_config")
[[ $overlay_setting != conflict ]] || fail "Review the existing gpio-ir setting in $boot_config."

gpio_receiver=
for node in /sys/bus/platform/devices/*/of_node; do
    [[ -r $node/compatible ]] || continue
    tr '\000' '\n' < "$node/compatible" | grep -Fx 'gpio-ir-receiver' >/dev/null || continue
    gpio_pin=$(od -An -v -t x1 -j 4 -N 4 "$node/gpios" | tr -d '[:space:]')
    [[ $gpio_pin == 00000004 && -z $gpio_receiver ]] \
        || fail 'An existing gpio-ir device conflicts with the BCM GPIO4 receiver.'
    gpio_receiver=${node%/of_node}
done

if [[ -z $gpio_receiver ]]; then
    if pgrep -x csbbz >/dev/null; then
        fail 'Stop the old csbbz program before configuring BCM GPIO4.'
    fi
    pinctrl get 4 | grep -E '^[[:space:]]*4:[[:space:]]*ip([[:space:]]|$)' >/dev/null \
        || fail 'BCM GPIO4 must be free and configured as an input before loading the overlay.'
fi

backup_dir=$(mktemp -d /var/backups/cherry5-ir.XXXXXX)
cp -p -- "$boot_config" "$lirc_options" "$backup_dir/"
if [[ -e $installed_remote ]]; then
    cp -p -- "$installed_remote" "$backup_dir/"
fi

overlay_added=false
lirc_changed=false
boot_changed=false
finish() {
    local status=$?
    trap - EXIT
    if (( status == 0 )); then
        return
    fi
    set +e
    if $boot_changed; then
        cp -- "$backup_dir/config.txt" "$boot_config"
    fi
    if $lirc_changed; then
        systemctl stop lircd.socket lircd.service
        cp -p -- "$backup_dir/lirc_options.conf" "$lirc_options"
        if [[ -e $backup_dir/cherry5-car.lircd.conf ]]; then
            cp -p -- "$backup_dir/cherry5-car.lircd.conf" "$installed_remote"
        else
            rm -f -- "$installed_remote"
        fi
    fi
    if $overlay_added; then
        dtoverlay -r gpio-ir
    fi
    if $lirc_changed; then
        systemctl start lircd.socket lircd.service
    fi
    printf 'IR setup stopped. Configuration backup: %s\n' "$backup_dir" >&2
    exit "$status"
}
trap finish EXIT

if [[ -z $gpio_receiver ]]; then
    dtoverlay gpio-ir gpio_pin=4
    overlay_added=true
fi

# rc-core puts the raw LIRC node beneath the gpio-ir platform device.
lirc_device=
for (( attempt = 0; attempt < 30; attempt++ )); do
    for entry in /sys/bus/platform/devices/*/rc/rc*/lirc*; do
        node="${entry%/rc/rc*/lirc*}/of_node"
        [[ -r $node/compatible ]] || continue
        tr '\000' '\n' < "$node/compatible" | grep -Fx 'gpio-ir-receiver' >/dev/null || continue
        gpio_pin=$(od -An -v -t x1 -j 4 -N 4 "$node/gpios" | tr -d '[:space:]')
        [[ $gpio_pin == 00000004 ]] || continue
        device="/dev/${entry##*/}"
        [[ -c $device ]] || continue
        [[ -z $lirc_device ]] || fail 'More than one raw LIRC device matched BCM GPIO4.'
        lirc_device=$device
    done
    [[ -z $lirc_device ]] || break
    sleep 0.2
done
[[ $lirc_device == /dev/lirc0 ]] || fail 'Expected BCM GPIO4 to provide /dev/lirc0.'

awk -v device="$lirc_device" '
    /^[[:space:]]*\[/ {
        lircd = $0 ~ /^[[:space:]]*\[lircd\][[:space:]]*$/
        if (lircd) {
            seen++
            print
            print "driver          = default"
            print "device          = " device
            next
        }
    }
    lircd && /^[[:space:]]*(driver|device)[[:space:]]*=/ { next }
    { print }
    END { if (seen != 1) exit 1 }
' "$lirc_options" > "$backup_dir/new-lirc-options.conf"

lirc_changed=true
systemctl stop lircd.socket lircd.service
install -m 0644 -- "$remote_config" "$installed_remote"
install -m 0644 -- "$backup_dir/new-lirc-options.conf" "$lirc_options"
systemctl start lircd.socket lircd.service
[[ -S /run/lirc/lircd ]] || fail 'The LIRC socket did not appear at /run/lirc/lircd.'
systemctl is-active --quiet lircd.service

if [[ $overlay_setting == absent ]]; then
    boot_changed=true
    printf '\n[all]\n%s\n' "$overlay_line" >> "$boot_config"
fi
printf 'BCM GPIO4 receiver ready on %s. Configuration backup: %s\n' "$lirc_device" "$backup_dir"
printf 'Press the five buttons with irw or ./ir_car running.\n'
