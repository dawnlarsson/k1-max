#!/bin/sh
# SPDX-License-Identifier: LicenseRef-MITNC-1.0
# Verifies that the K1 Max kernel LAN-only lock and cloud daemon blocks are active.

set -e

echo "=== 1. Kernel IPv4 Routing Table ==="
ip route
if ip route | grep -q "^blackhole default"; then
    echo "PASS: blackhole default route active"
else
    echo "FAIL: blackhole default route missing"
    exit 1
fi

echo "=== 2. Cloud / OTA Daemons ==="
if ps | grep -E "/usr/bin/(app-server|upgrade-server|webrtc)([[:space:]]|$)" | grep -v grep; then
    echo "FAIL: cloud daemon still running"
    exit 1
else
    echo "PASS: app-server, upgrade-server, and cloud webrtc stopped"
fi

echo "=== 3. Outbound WAN Packet Block Check ==="
if ping -c 1 -W 1 47.253.214.226 >/dev/null 2>&1; then
    echo "FAIL: Alibaba Cloud MQTT IP reachable"
    exit 1
else
    echo "PASS: outbound traffic to 47.253.214.226 rejected by kernel"
fi

echo "=== 4. Local Loopback MJPEG Camera ==="
if wget -q -O /dev/null "http://127.0.0.1:8080/?action=snapshot" 2>/dev/null; then
    echo "PASS: local camera snapshot responding on 127.0.0.1:8080"
else
    echo "WARN: 127.0.0.1:8080 snapshot did not respond (check /etc/init.d/S98local_mjpg)"
fi
