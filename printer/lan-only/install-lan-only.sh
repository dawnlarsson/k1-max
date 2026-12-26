#!/bin/sh
# SPDX-License-Identifier: LicenseRef-MITNC-1.0
# Hardens a rooted Creality K1 / K1 Max (firmware 1.3.x) into a strict LAN-only printer:
#   1. Disables Creality cloud telemetry (/usr/bin/app-server -> Alibaba Cloud MQTT 47.253.214.226:1883),
#      OTA daemon (/usr/bin/upgrade-server), and cloud WebRTC signaling (/usr/bin/webrtc).
#   2. Sinkholes Creality cloud hostnames in /etc/hosts.
#   3. Installs /usr/data/lan-only.sh + early-boot /etc/init.d/S39lan_only (runs before S40network)
#      enforcing an in-kernel IPv4 default-route blackhole, disabling IPv6, and clearing WAN DNS.
#   4. Patches /usr/share/udhcpc/default.script in-place so DHCP lease renewals never reinstall a
#      default gateway or DNS resolvers unless /tmp/allow_wan is explicitly set.
#   5. Replaces cloud-coupled WebRTC video with a loopback-bound MJPEG streamer (127.0.0.1:8080)
#      proxied locally by nginx on :4408 (Fluidd) and :4409 (Mainsail / OrcaSlicer).

set -e

echo "[1/5] Disabling cloud telemetry, OTA, and cloud WebRTC daemons..."
if [ -f /etc/init.d/S97webrtc ]; then
    cp -n /etc/init.d/S97webrtc /etc/init.d/S97webrtc.bak 2>/dev/null || true
    sed -i 's|^\([[:space:]]*\)start-stop-daemon -S -b -m -p \$PID_FILE|\1# DISABLED_CLOUD: start-stop-daemon -S -b -m -p $PID_FILE|' /etc/init.d/S97webrtc
    sed -i 's|^\([[:space:]]*\)--exec \$PROG -- \$DEVICE_NUM|\1# DISABLED_CLOUD: --exec $PROG -- $DEVICE_NUM|' /etc/init.d/S97webrtc
    sed -i 's|^\([[:space:]]*\)\$ENV_NUM|\1# DISABLED_CLOUD: $ENV_NUM|' /etc/init.d/S97webrtc
fi
killall webrtc 2>/dev/null || true

if [ -f /etc/init.d/S99start_app ]; then
    cp -n /etc/init.d/S99start_app /etc/init.d/S99start_app.bak 2>/dev/null || true
    sed -i 's|^\([[:space:]]*\)\[ -x "\$BIN_PATH/\$APP_SERVER" \]|\1# DISABLED_CLOUD: [ -x "$BIN_PATH/$APP_SERVER" ]|' /etc/init.d/S99start_app
    sed -i 's|^\([[:space:]]*\)\[ -x "\$BIN_PATH/\$UPGRADE_SERVER" \]|\1# DISABLED_CLOUD: [ -x "$BIN_PATH/$UPGRADE_SERVER" ]|' /etc/init.d/S99start_app
fi
killall app-server 2>/dev/null || true
killall upgrade-server 2>/dev/null || true

echo "[2/5] Adding /etc/hosts sinkhole entries..."
cp -n /etc/hosts /etc/hosts.bak 2>/dev/null || true
if ! grep -q "BLOCK_CREALITY_CLOUD" /etc/hosts; then
cat <<'HOSTS' >> /etc/hosts

# BLOCK_CREALITY_CLOUD
0.0.0.0 crealitycloud.com
0.0.0.0 www.crealitycloud.com
0.0.0.0 api.crealitycloud.com
0.0.0.0 model-api.crealitycloud.com
0.0.0.0 iot.crealitycloud.com
0.0.0.0 mqtt.crealitycloud.com
0.0.0.0 crealitycloud.cn
0.0.0.0 api.crealitycloud.cn
0.0.0.0 iot.crealitycloud.cn
0.0.0.0 mqtt.crealitycloud.cn
0.0.0.0 creality.com
0.0.0.0 www.creality.com
0.0.0.0 api.creality.com
0.0.0.0 ota.creality.com
0.0.0.0 cxsw3d.com
0.0.0.0 api.cxsw3d.com
0.0.0.0 ota.cxsw3d.com
0.0.0.0 file-cdn.crealitycloud.com
0.0.0.0 pic1-cdn.crealitycloud.com
0.0.0.0 rtc.crealitycloud.com
0.0.0.0 webrtc.crealitycloud.com
0.0.0.0 log.crealitycloud.com
0.0.0.0 report.crealitycloud.com
HOSTS
fi

echo "[3/5] Installing /usr/data/lan-only.sh and early-boot /etc/init.d/S39lan_only..."
cat <<'SCRIPT' > /usr/data/lan-only.sh
#!/bin/sh
GW_FILE=/usr/data/.saved_default_gw
ALLOW_FLAG=/tmp/allow_wan

case "$1" in
    on|"")
        rm -f "$ALLOW_FLAG"
        GW=$(ip route 2>/dev/null | awk '/^default via / {print $3; exit}')
        DEV=$(ip route 2>/dev/null | awk '/^default via / {print $5; exit}')
        [ -n "$GW" ] && [ -n "$DEV" ] && echo "$GW $DEV" > "$GW_FILE"
        while ip route del default 2>/dev/null; do :; done
        ip route replace blackhole default 2>/dev/null || true
        [ -w /proc/sys/net/ipv6/conf/all/disable_ipv6 ] && echo 1 > /proc/sys/net/ipv6/conf/all/disable_ipv6 2>/dev/null || true
        [ -w /proc/sys/net/ipv6/conf/default/disable_ipv6 ] && echo 1 > /proc/sys/net/ipv6/conf/default/disable_ipv6 2>/dev/null || true
        : > /etc/resolv.conf
        echo "Kernel LAN-only mode: ON (blackhole default + IPv6 off + DNS cleared)"
        ;;
    off)
        touch "$ALLOW_FLAG"
        ip route del blackhole default 2>/dev/null || true
        if [ -f "$GW_FILE" ]; then
            read GW DEV < "$GW_FILE"
            ip route replace default via "$GW" dev "$DEV" 2>/dev/null || true
        fi
        echo "nameserver 1.1.1.1" > /etc/resolv.conf
        echo "LAN-only mode: OFF (temporary WAN access enabled until reboot or 'lan-only.sh on')"
        ;;
    status)
        echo "=== Routing Table ==="
        ip route 2>/dev/null || route -n
        echo "=== /etc/resolv.conf ==="
        cat /etc/resolv.conf
        ;;
    *)
        echo "Usage: $0 {on|off|status}"
        exit 1
        ;;
esac
SCRIPT
chmod 755 /usr/data/lan-only.sh

rm -f /etc/init.d/S99lan_only
cat <<'INIT' > /etc/init.d/S39lan_only
#!/bin/sh
case "$1" in
    start|restart)
        [ ! -f /tmp/allow_wan ] && /usr/data/lan-only.sh on
        ;;
    stop)
        ;;
esac
INIT
chmod 700 /etc/init.d/S39lan_only

echo "[4/5] Installing DHCP renewal hook so udhcpc never restores default gw..."
mkdir -p /usr/share/udhcpc/default.script.d
cat <<'HOOK' > /usr/share/udhcpc/default.script.d/99-lan-only
#!/bin/sh
if [ ! -f /tmp/allow_wan ]; then
    /usr/data/lan-only.sh on >/dev/null 2>&1 || true
fi
HOOK
chmod 755 /usr/share/udhcpc/default.script.d/99-lan-only

if [ -f /usr/share/udhcpc/default.script ] && ! grep -q "allow_wan" /usr/share/udhcpc/default.script; then
    cp -n /usr/share/udhcpc/default.script /usr/share/udhcpc/default.script.bak 2>/dev/null || true
    sed -i 's|route add default gw \$i dev \$interface|if [ -f /tmp/allow_wan ]; then route add default gw $i dev $interface; else echo "$i $interface" > /usr/data/.saved_default_gw; ip route replace blackhole default 2>/dev/null || true; fi|' /usr/share/udhcpc/default.script
    sed -i 's|echo "nameserver \$i # \$interface" >> \$RESOLV_CONF|[ -f /tmp/allow_wan ] \&\& echo "nameserver $i # $interface" >> $RESOLV_CONF|' /usr/share/udhcpc/default.script
fi

/usr/data/lan-only.sh on

echo "[5/5] Installing local-only MJPEG camera service (127.0.0.1:8080)..."
if [ -x /usr/bin/mjpg_streamer ] && [ -f /usr/lib/mjpg-streamer/input_memfd.so ]; then
    DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
    if [ -f "$DIR/S98local_mjpg" ]; then
        cp "$DIR/S98local_mjpg" /etc/init.d/S98local_mjpg
        chmod 755 /etc/init.d/S98local_mjpg
        /etc/init.d/S98local_mjpg restart || true
    fi
fi

echo "Done. Verify with: ip route && ping -c 1 -W 1 47.253.214.226"
