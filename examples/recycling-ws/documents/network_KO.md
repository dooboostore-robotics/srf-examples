[English](network.md) · 한국어

# 네트워크 — 컴퓨터 · 주소 · 포트

목표: 로봇 (pak), GPU 서버 (pa200), 개발 PC 가 같은 무선망에서 이름으로 서로를 찾고, 필요한 포트로만 붙는다.

```text
                 브라우저
                    │ HTTP + WebSocket :8080
 개발 PC ── srf_recycling_ws_viz_web ── SRF TCP :9000 ──┐
   │  (data-maker 도 :9000 으로)                        │
   │  object-detector ── viz-web :9100 을 거쳐 ──    pak (로봇 엔진 srf_recycling_ws_real :9000, UDP 9099 알림)
   │      │ 검출 POST :8768 /detect/<model>               │
 pa200 ── detect_server :8768 ◀┘                          │
       └─ vla_server    :8766 ◀── VLA POST /act/<run>/<step> ┘
```

## 포트 (코드 자리와 함께)

| 포트 | 여는 쪽 | 붙는 쪽 | 코드 |
|---|---|---|---|
| TCP **9000** | 로봇 엔진 · 시뮬레이터 (SRF 서버) | 웹 viz 관문 · data-maker | `engine/run.cpp` (`--port`, `SRF_RECYCLING_WS_SERVER_PORT`) · `simulator/main.cpp` |
| TCP **9100** | 웹 viz 관문 | PC 의 `object-detector` · `run-cartographer.sh`, 그리고 `SRF_VIZ_SERVER` 로 켠 로봇 — 그러면 로봇은 PC 로 한 번만 보낸다 | `run-viz-web.sh` (`SRF_RECYCLING_WS_VIZ_PEER_PORT`, 0 = 끔) |
| UDP **9099** | 로봇 엔진이 1 s 마다 알린다 (이름 · 포트) | `srf discover` · `--server auto` | `../../libs/srf-engine/include/srf_engine/net/net_peer.hpp` (`discovery_port`) · `--no-announce` 로 끈다 |
| TCP **8080** | 웹 viz 관문 (`0.0.0.0`) — HTTP 와 WebSocket `/ws` 가 같은 포트 | 브라우저 | `run-viz-web.sh` · `../../libs/srf-viz/include/srf_viz/web/viz_web.hpp` |
| TCP **8768** | 검출 서버 `tools/detect_server.py` (`0.0.0.0`) | `object-detector` (PC 프로그램) | `tools/run-detect.sh` · `object-detector/main.cpp` (`--detect-url`) |
| TCP **8766** | VLA 서버 `tools/vla_server.py` (`0.0.0.0`) | 로봇 엔진의 `vla_pilot` 노드 | `tools/run-vla.sh` · 정책 `pick.vla.url` |
| TCP **8769** | AI API 관문 `tools/cloude/cloude_ai_server.py` (PC) | `vla_pilot`, `/health` 를 보여 주려고만 (지금은 아무도 집기를 묻지 않는다) | `tools/run-cloude.sh` · 정책 `pick.planner.url` |
| TCP **7860** | 라벨러 (`127.0.0.1` — 이 컴퓨터에서만) | 브라우저 | `data-maker/run-labeler.sh` → `libs/data-studio` |

AI 서버가 듣는 주소는 `SRF_RECYCLING_WS_AI_BIND` 로 바꾼다 (기본 `0.0.0.0`).
누가 엔진과 관문에 붙을 수 있는지는 `--config` 로 준 파일의 `network` 절에서 정한다 (`security` · `key_file` · `clients` · `servers`). `security: true` 를 적지 않으면 보안은 꺼져 있고, 같은 네트워크의 누구나 붙어 명령할 수 있다. 양쪽 다 켜거나 양쪽 다 꺼야 한다. 관문은 `--security on|off` · `--key-file` · `--server-key` 도 받는다. 자세히: [srf-engine](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network_KO.md#5-보안).

## 주소 · 이름 (코드에 박힌 기본값)

| 어디 | 기본 | 바꾸는 곳 |
|---|---|---|
| 웹 viz → 로봇 | `pak.local:9000` | `SRF_RECYCLING_WS_VIZ_HOST` · `SRF_RECYCLING_WS_VIZ_PORT` (`run-viz-web.sh`) |
| data-maker → 로봇 | `pak.local:9000` | `ROBOT` (`data-maker/maker/run-maker.sh`) |
| `object-detector` → 로봇 | `127.0.0.1:9000` | `--server` 또는 `SRF_SERVER` (viz-web 을 거치려면 `127.0.0.1:9100`) |
| `object-detector` → 검출 서버 | `http://127.0.0.1:8768/detect` | `--detect-url` 또는 `SRF_RECYCLING_WS_DETECT_URL` |
| 로봇 → VLA | `http://pa200.local:8766/act` | 정책 `pick.vla.url` (`artifacts/srf_recycling_ws/configs/policy/mission/default.yaml`; `vla-local.yaml` 은 `127.0.0.1:8766`) |
| 로봇 → AI API 관문 | `http://192.0.2.31:8769/opencode-go/vla` | 정책 `pick.planner.url` (`default.yaml` · `engine/nodes/mission/mission_policy.hpp`) |
| PC → pak (ssh · rsync) | ssh 이름 `pak`, 자리 `/home/pak/srf-robot` | `PI_HOST` · `PI_ROOT` (`tools/cross/*.sh`) |

- `pak.local` · `pa200.local` 은 mDNS (avahi) 나 `/etc/hosts` 로 풀려야 한다. VLA 는 **pak 에서 `pa200.local` 이 풀려야** 되고, 검출은 `object-detector` 를 돌리는 PC 에서만 풀리면 된다.
- `192.0.2.31` 은 개발 PC 의 주소를 대신 적은 것이다. 정책 파일에는 **IP 로 박혀** 있다 (DHCP 라 바뀔 수 있다). 바뀌면 정책 파일의 `pick.planner.url` 을 고쳐야 한다.
- 웹 viz 와 라벨러의 브라우저는 AI 서버에 바로 붙지 않는다. 로봇 노드가 서버 상태를 재서 토픽으로 낸다.

## 무선 설정 (컴퓨터 쪽 설정 — 이 저장소 코드 밖)

아래는 컴퓨터에 해 둔 설정이라 저장소 코드로는 확인할 수 없다. 코드에 남은 흔적은 정책 파일의 개발 PC 주소뿐이다. 이 문서의 IP 주소, MAC 주소, SSID 는 보기다. 자기 것으로 바꿔야 한다.

목표: pak 의 무선이 안 끊기게 한다. 공유기 (office-ap) 에서는 pak 의 패킷 손실이 컸다 (viz 가 몇 초마다 끊겼다). 그래서 **pa200 이 인터넷은 유선으로 받고 무선 카드로 AP (핫스팟) 를 낸다.** pak 과 개발 PC 는 이 AP 에 붙는다.

```text
 인터넷 ─ 유선 ─ pa200 (enp129s0)
                   │ NetworkManager "Hotspot" (wlp128s20f3 = 192.0.2.1, NAT · DHCP · DNS)
                   │ SSID robot-ap · 2.4 GHz
          ┌────────┴────────┐
        pak (wlan0)      개발 PC
        192.0.2.203      192.0.2.31     (둘 다 DHCP)
```

| 컴퓨터 | 주소 | 이름 | 무선 MAC |
|---|---|---|---|
| pa200 (AP · 검출 · VLA) | 192.0.2.1 (게이트웨이) | pa200.local | `02:00:00:00:00:01` |
| pak (로봇) | 192.0.2.203 (DHCP) | pak.local | `02:00:00:00:00:02` (유선 eth0 `02:00:00:00:00:03`, 보통 안 꽂음) |
| 개발 PC | 192.0.2.31 (DHCP) | | `02:00:00:00:00:04` |

- 이 AP 에서는 mDNS 가 지나가서 `.local` 이름이 바로 풀린다 (`/etc/hosts` 에 적지 않는다). cloud-init 이 켤 때마다 pak 의 `/etc/hosts` 를 다시 쓰므로, 고칠 때는 `/etc/cloud/templates/hosts.debian.tmpl` 도 같이 고친다.
- pak 의 무선 설정: `/etc/netplan/50-cloud-init.yaml`. netplan 에는 AP 우선순위 키가 없어서, `/usr/local/sbin/wifi-priority.sh` 가 wpa_supplicant 가 켜지기 직전에 우선순위를 넣는다 (robot-ap > office-ap > backup-ap).
  우선순위는 **어느 AP 에 붙을지 고를 때만** 쓰인다 → robot-ap 이 잠깐 꺼지면 pak 은 다른 AP 로 옮기고 **저절로 돌아오지 않는다.** 그때는 pak 을 다시 켜야 한다.
- IP 로 처음 ssh 하면 `Host key verification failed` 로 실패한다 → `ssh -o StrictHostKeyChecking=accept-new pa200@192.0.2.1` 로 키를 한 번 받는다.

AP 에 붙은 장치 보기 (pa200 에서):

```bash
sudo cat /var/lib/NetworkManager/dnsmasq-wlp128s20f3.leases   # 빌려 준 IP · MAC · 이름 (끊긴 장치도 남는다)
ip neigh show dev wlp128s20f3                                  # 지금 대답하는 장치
nmcli -t -f NAME,DEVICE con show --active                      # Hotspot 이 켜져 있나
```
