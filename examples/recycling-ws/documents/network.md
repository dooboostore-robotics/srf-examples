English · [한국어](network_KO.md)

# Network — machines · addresses · ports

Goal: the robot (pak), GPU server (pa200) and development PC find each other by name on the same wireless network and connect only on the ports they need.

```text
                 browser
                    │ HTTP + WebSocket :8080
 dev PC ── srf_recycling_ws_viz_web ── SRF TCP :9000 ──┐
   │  (data-maker also via :9000)                       │
   │  object-detector ── via viz-web :9100 ──        pak (robot engine srf_recycling_ws_real :9000, UDP 9099 announce)
   │      │ detection POST :8768 /detect/<model>          │
 pa200 ── detect_server :8768 ◀┘                          │
       └─ vla_server    :8766 ◀── VLA POST /act/<run>/<step> ┘
```

## Ports (with code references)

| Port | Opened by | Connected by | Reference |
|---|---|---|---|
| TCP **9000** | Robot engine · simulator (SRF server) | Web viz gateway · data-maker | `engine/run.cpp` (`--port`, `SRF_RECYCLING_WS_SERVER_PORT`) · `simulator/main.cpp` |
| TCP **9100** | Web viz gateway | `object-detector` · `run-cartographer.sh` on the PC, and robots started with `SRF_VIZ_SERVER` — the robot then sends to the PC only once | `run-viz-web.sh` (`SRF_RECYCLING_WS_VIZ_PEER_PORT`, 0 = off) |
| UDP **9099** | Robot engine broadcasts every 1 s (name · port) | `srf discover` · `--server auto` | `../../libs/srf-engine/include/srf_engine/net/net_peer.hpp` (`discovery_port`) · disable with `--no-announce` |
| TCP **8080** | Web viz gateway (`0.0.0.0`) — HTTP and WebSocket `/ws` on the same port | Browser | `run-viz-web.sh` · `../../libs/srf-viz/include/srf_viz/web/viz_web.hpp` |
| TCP **8768** | Detector server `tools/detect_server.py` (`0.0.0.0`) | `object-detector` (PC program) | `tools/run-detect.sh` · `object-detector/main.cpp` (`--detect-url`) |
| TCP **8766** | VLA server `tools/vla_server.py` (`0.0.0.0`) | Robot engine `vla_pilot` node | `tools/run-vla.sh` · policy `pick.vla.url` |
| TCP **8769** | AI API gateway `tools/cloude/cloude_ai_server.py` (PC) | `vla_pilot`, only to show its `/health` (nothing asks it for a grasp now) | `tools/run-cloude.sh` · policy `pick.planner.url` |
| TCP **7860** | Labeler (`127.0.0.1` — this computer only) | Browser | `data-maker/run-labeler.sh` → `libs/data-studio` |

Change the AI servers' bind address with `SRF_RECYCLING_WS_AI_BIND` (default `0.0.0.0`).
Who may connect to the engine and the gateway is set in the `network` section of the file given with `--config` (`security` · `key_file` · `clients` · `servers`). Security is off unless `security: true` is written. While it is off, anyone on the same network can connect and send commands. Both sides must have it on, or both off. The gateway also takes `--security on|off` · `--key-file` · `--server-key`. Details: [srf-engine](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network.md#5-security).

## Addresses · names (defaults baked into the code)

| Where | Default | Changed in |
|---|---|---|
| Web viz → robot | `pak.local:9000` | `SRF_RECYCLING_WS_VIZ_HOST` · `SRF_RECYCLING_WS_VIZ_PORT` (`run-viz-web.sh`) |
| data-maker → robot | `pak.local:9000` | `ROBOT` (`data-maker/maker/run-maker.sh`) |
| `object-detector` → robot | `127.0.0.1:9000` | `--server` or `SRF_SERVER` (`127.0.0.1:9100` to go through viz-web) |
| `object-detector` → detector | `http://127.0.0.1:8768/detect` | `--detect-url` or `SRF_RECYCLING_WS_DETECT_URL` |
| Robot → VLA | `http://pa200.local:8766/act` | Policy `pick.vla.url` (`artifacts/srf_recycling_ws/configs/policy/mission/default.yaml`; `vla-local.yaml` uses `127.0.0.1:8766`) |
| Robot → AI API gateway | `http://192.0.2.31:8769/opencode-go/vla` | Policy `pick.planner.url` (`default.yaml` · `engine/nodes/mission/mission_policy.hpp`) |
| PC → pak (ssh · rsync) | ssh name `pak`, location `/home/pak/srf-robot` | `PI_HOST` · `PI_ROOT` (`tools/cross/*.sh`) |

- `pak.local` · `pa200.local` must resolve via mDNS (avahi) or `/etc/hosts`. VLA works only if **`pa200.local` resolves on pak**; detection needs it only on the PC that runs `object-detector`.
- `192.0.2.31` stands for the development PC's address, which the policy file has **hard-coded as an IP** (it can change, since it's DHCP). If it changes, update `pick.planner.url` in the policy file.
- The web viz and labeler browsers don't connect to the AI servers directly. Robot nodes measure server status and publish it on topics.

## Wireless setup (machine-side configuration — outside this repo's code)

The following is configured on the machines, so it can't be verified from the repo's code. The only trace left in the code is the development PC's address in the policy file. IP addresses, MAC addresses and SSIDs in this document are examples: put your own in their place.

Goal: keep pak's wireless from dropping. On the router (office-ap), pak saw heavy packet loss (viz disconnected every few seconds), so **pa200 gets internet over Ethernet and runs an AP (hotspot) on its wireless card.** pak and the development PC join this AP.

```text
 internet ─ wired ─ pa200 (enp129s0)
                   │ NetworkManager "Hotspot" (wlp128s20f3 = 192.0.2.1, NAT · DHCP · DNS)
                   │ SSID robot-ap · 2.4 GHz
          ┌────────┴────────┐
        pak (wlan0)      dev PC
        192.0.2.203      192.0.2.31     (both DHCP)
```

| Machine | Address | Name | Wireless MAC |
|---|---|---|---|
| pa200 (AP · detector · VLA) | 192.0.2.1 (gateway) | pa200.local | `02:00:00:00:00:01` |
| pak (robot) | 192.0.2.203 (DHCP) | pak.local | `02:00:00:00:00:02` (wired eth0 `02:00:00:00:00:03`, normally unplugged) |
| Dev PC | 192.0.2.31 (DHCP) | | `02:00:00:00:00:04` |

- mDNS passes through this AP, so `.local` names resolve directly (don't add them to `/etc/hosts`). cloud-init rewrites pak's `/etc/hosts` on every boot, so when editing it also edit `/etc/cloud/templates/hosts.debian.tmpl`.
- pak wireless config: `/etc/netplan/50-cloud-init.yaml`. netplan has no AP priority key, so `/usr/local/sbin/wifi-priority.sh` injects priorities just before wpa_supplicant starts (robot-ap > office-ap > backup-ap).
  Priority is used **only when choosing which AP to join** → if the robot-ap AP goes down briefly, pak switches to another AP and **does not come back on its own.** Reboot pak in that case.
- The first ssh by IP fails with `Host key verification failed` → accept the key once with `ssh -o StrictHostKeyChecking=accept-new pa200@192.0.2.1`.

List devices on the AP (on pa200):

```bash
sudo cat /var/lib/NetworkManager/dnsmasq-wlp128s20f3.leases   # leased IP · MAC · name (disconnected devices remain)
ip neigh show dev wlp128s20f3                                  # devices answering now
nmcli -t -f NAME,DEVICE con show --active                      # is the Hotspot up
```
