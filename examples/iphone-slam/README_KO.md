[English](README.md) · 한국어

# iphone-slam

아이폰 하나만으로 SLAM: 위치, 2D 지도, 색 있는 3D 지도를 브라우저로 본다. RealSense · 바퀴 · 라이다가 없다.
폰에서는 [SensorStream](https://github.com/martijnhabers/sensorstream_driver) 앱을 켠다. 드라이버는 [iphone-srf](../../libs/iphone-srf) 다.

```bash
./run-real.sh        # 빌드하고 앱과 웹 뷰어를 띄운다: http://localhost:8091/   (끝내기: Ctrl-C)
```

폰에서: **Settings › Network** → 와이파이, 이 컴퓨터의 주소 (뷰어의 iPhone 패널에 나온다), 포트 5678. IMU 와 RGB, 그리고
**Point Cloud** (색 있는 지도) 나 **Depth** (세 배 자주 오고 양은 3 분의 1, 지도는 회색) 를 켜고 **Start Streaming** 을 누른다. 케이블로는 `configs/sensor_stream.yaml` 의 `connection: usb`. 라이트닝 케이블은
점 구름을 끊김 없이 나르지 못한다. 프로그램을 다시 켜면 **Start Streaming** 도 다시 누른다.

벽이나 가구가 보이게 들고 천천히 움직인다. 얼굴이나 손이 화면을 많이 가리지 않게 한다.

지도 패널에서 지도를 **저장**하면 `splats.ply` 도 적는다: 걷는 동안 RGB 사진으로 배운 사진 같은 지도 (가우시안 스플랫). RGB 와 GPU 가 있어야 하고, 그때까지 배운 것이 담긴다.

## 폰 여러 대

폰들을 나란히 보인다: 저마다 영상 · IMU · GPS, 그리고 누를 수 있는 화면 (`<폰>/touch` 로 나온다). SLAM 은 하지 않는다.

```bash
CONFIG=configs/two_phones.yaml ./run-real.sh
```

`configs/phones.yaml` 에 이름 (`iphone_left`, `iphone_right`) 과 와이파이 포트 (5678, 5679) 가 있다. 그 폰의 앱에 그 포트를 넣는다. 깊이만 해도 폰마다 약 14 MB/s 다.
지어낸 폰 두 대로 해 봤고, 진짜 두 대로는 아직이다.

## 설정

| `configs/` 의 파일 | |
|---|---|
| `sensor_stream.yaml` | 와이파이 · USB, 받을 데이터, 사진의 크기 |
| `rgbd.yaml` | 폰의 렌즈 값: iPhone 11 Pro Max 전면 카메라. 다른 폰은 그 폰의 값이 있어야 한다 |
| `point_cloud_reconstruction.yaml` | `voxel_size`: 3D 지도의 한 칸 (3 cm) |
| `gaussian_splatting.yaml` | 스플랫 |
| `icp_odometry.yaml`, `cartographer_node.yaml` | 위치와 그 보정 |

알려진 한계: 빨리 움직이거나 손이 화면을 가득 채우면 위치를 놓치고, 지도가 기운다. 정확도는 재지 않았다.
빌드에는 srf-engine 과 iphone-srf 가 쓰는 것이 있어야 한다 (libjpeg 포함).
