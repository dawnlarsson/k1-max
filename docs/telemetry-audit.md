# Outbound Telemetry Audit and Kernel LAN Isolation (`1.3.5.22`)

This document records the active network sockets, processes, log payloads, and audio device nodes observed on a rooted Creality K1 Max running stock firmware `1.3.5.22` (`CR4CU220812S12`), followed by the kernel-level isolation mechanism used to keep the printer strictly on the local subnet across boots and DHCP renewals.

## 1. Pre-isolation process and socket inspection

Before hardening, Creality Cloud participation was left unconfigured on the touchscreen: no account was logged in, and `"data_collect": 0` was set in `/usr/data/creality/userdata/config/system_config.json`.

Inspecting `/proc/net/tcp` and `ps` showed an established outbound TCP session on port `1883` (hex `075B`) to `47.253.214.226` (hex `E2D6FD2F`, Alibaba Cloud LLC, AS45102 US-West), held by `/usr/bin/app-server`. Two companion cloud binaries were also running from `/etc/init.d/`: `/usr/bin/upgrade-server` (spawned alongside `app-server` by `/etc/init.d/S99start_app`) and `/usr/bin/webrtc` (spawned by `/etc/init.d/S97webrtc`).

## 2. What each daemon transmitted

Creality's userland services log verbose debug traces to `/usr/data/creality/userdata/log/`.

### `/usr/bin/app-server` (live MQTT telemetry to Alibaba Cloud)

`app-server.log` confirmed that `src/cloudTools/cloudMqttServer.cpp` (line 455) published JSON status frames every 3 to 6 seconds over MQTT to `47.253.214.226:1883`, interleaved with warnings from `src/cloudInfo/userInfo.cpp` (line 85) confirming no user account existed on disk:

```text
[DEBUG]-[src/cloudTools/cloudMqttServer.cpp](455) Telemetry send status 3 data: { "nozzleTemp": 100 }
[DEBUG]-[src/cloudTools/cloudMqttServer.cpp](455) Telemetry send status 3 data: { "bedTemp": 46 }
[WARNING]-[src/cloudInfo/userInfo.cpp](85) no userinfo info in file
[DEBUG]-[src/cloudTools/cloudMqttServer.cpp](455) Telemetry send status 3 data: { "curPosition": "X:237.75 Y:5.00 Z:3.52" }
[DEBUG]-[src/cloudTools/cloudMqttServer.cpp](455) Telemetry send status 3 data: { "curPosition": "X:294.78 Y:62.50 Z:3.47" }
[DEBUG]-[src/cloudTools/cloudMqttServer.cpp](455) Telemetry send status 3 data: { "curHome": "X:1 Y:1 Z:1", "curPosition": "X:156.66 Y:155.09 Z:0.00" }
```

Fields observed across `app-server.log` included real-time XYZ toolhead coordinates during homing, bed meshing, and printing (`curPosition`), thermal readings (`nozzleTemp`, `bedTemp`, `boxTemp`), axis home flags (`curHome`), storage presence (`tfCard`), connection state (`connect`), fault codes (`err`, `errSubType`), and job progress.

### `/usr/bin/webrtc` (cloud camera signaling)

`S97webrtc` reads `system_config.json` and launches `/usr/bin/webrtc` with device identification arguments. Its log (`signaling_mqtt.c`) recorded transmission of the 14-digit hardware serial number (`device_sn: <REDACTED_14_DIGIT_SN>`), network MAC (`device_mac: <REDACTED_MAC>`), and model string (`CR-K1 Max`) while maintaining a persistent cloud signaling MQTT session (`mqtt connected!!!`) ready to negotiate remote WebRTC video streams.

### `/usr/bin/upgrade-server` (OTA check-in)

`upgrade-server` (`Message/ServerMessage.c`, line 749) transmitted board and firmware revision metadata (`sys = 1.3.5.22, hw = CR4CU220812S11, model = 1004, str = CR-K1 Max, creality_num = 1`) and unpacked LZMA2/7zAES firmware archives pushed from Creality OTA servers.

## 3. Audio and microphone hardware check

Because the printer ships with an internal USB camera (`cam_app` / `cx_ai_middleware`) and runs `/usr/bin/audio-server`, ALSA devices and audio logs were audited directly:

* `/proc/asound/cards` lists a single device: `0 [icodecsoundcard]: icodec-sound-ca` (the Ingenic SoC onboard codec driving the UI speaker/buzzer).
* `/dev/v4l/by-id/` exposes only the USB video capture interface; the chamber camera has no USB audio descriptor or microphone capsule.
* `/usr/data/creality/userdata/log/audio-server.log` records only local 16-byte IPC packets (`origin 12, cmd 802, message len 0` in `Message/ServerMessage.c:204`) sent by `display-server` when playing touchscreen tap and alert tones. No audio capture occurs on the printer.

## 4. Why `/etc/hosts` and manual route deletion fail across reboots

Two stock firmware behaviors defeat naive blocking:

1. **Direct IP connections and DNS resets:** `app-server` holds endpoints such as `47.253.214.226:1883` that bypass hostname sinkholes, and `/usr/share/udhcpc/default.script` rewrites `/etc/resolv.conf` on every DHCP lease bound/renew event.
2. **Boot ordering and DHCP renewals:** Ingenic Linux lacks `iptables`/`nftables` binaries in userland on stock `1.3.5.22`, and `udhcpc` executes `route add default gw $i dev $interface` whenever a DHCP lease is acquired (`S40network` / `S44wifi_bcm_up` / `S45ifplugd`) or renewed mid-print.

## 5. Three-layer kernel LAN-only architecture

[`printer/lan-only/install-lan-only.sh`](../printer/lan-only/install-lan-only.sh) enforces LAN-only operation without relying on `iptables`:

1. **Daemon disablement:** Comments out the `app-server`, `upgrade-server`, and cloud `webrtc` launch lines in `/etc/init.d/S99start_app` and `/etc/init.d/S97webrtc` (preserving `.bak` copies) while leaving `display-server`, `cx_ai_middleware`, `klipper`, `moonraker`, and `nginx` untouched.
2. **Pre-network kernel blackhole (`/etc/init.d/S39lan_only`):** Runs numerically before `S40network`. Calls `/usr/data/lan-only.sh on`, which deletes any default gateway, installs `ip route replace blackhole default` in the Linux kernel FIB, writes `1` to `/proc/sys/net/ipv6/conf/{all,default}/disable_ipv6`, and truncates `/etc/resolv.conf`. Any packet addressed outside the local `/24` or `/22` link route fails immediately inside `ip_route_output_flow()` with `EINVAL` (`ping: sendto: Invalid argument`) before touching the NIC driver.
3. **DHCP renewal interception:** Hooks `/usr/share/udhcpc/default.script` and `/usr/share/udhcpc/default.script.d/99-lan-only` so DHCP leases configure the LAN IP and subnet mask, save the router IP to `/usr/data/.saved_default_gw`, and re-assert `blackhole default` instead of adding a default gateway unless `/tmp/allow_wan` exists in volatile RAM.

## 6. Restoring local-only 720p video (`S98local_mjpg`)

On firmware `1.3.5.22`, `cam_app` publishes JPEG frames into a shared memory descriptor consumed by `/usr/lib/mjpg-streamer/input_memfd.so`. When cloud WebRTC is disabled or `webrtc_local` fails to bind port `8080`, Mainsail (`:4409/webcam/?action=snapshot`), Fluidd (`:4408/webcam/?action=snapshot`), and OrcaSlicer return connection errors.

[`printer/lan-only/S98local_mjpg`](../printer/lan-only/S98local_mjpg) starts `/usr/bin/mjpg_streamer` reading from `input_memfd.so -t 0` and binding `output_http.so` strictly to loopback (`-l 127.0.0.1 -p 8080 -n`). Local nginx reverse-proxies `/webcam/` on LAN ports `4408` and `4409` to `127.0.0.1:8080`, keeping raw `mjpg_streamer` unexposed while serving 720p streams and snapshots to OrcaSlicer and [`monitor/k1max-watch.ts`](../monitor/k1max-watch.ts). `S70cx_ai_middleware` must remain enabled because it completes the local `cam_app` shared-memory handshake at boot; with `blackhole default` active in the kernel, `cx_ai_middleware` cannot reach external networks.
