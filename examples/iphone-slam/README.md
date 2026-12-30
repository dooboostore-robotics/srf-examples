English · [한국어](README_KO.md)

# iphone-slam

SLAM with nothing but an iPhone: position, a 2D map and a colored 3D map in the browser. No RealSense, wheels or lidar.
The phone runs the [SensorStream](https://github.com/martijnhabers/sensorstream_driver) app; the driver is [iphone-srf](../../libs/iphone-srf).

```bash
./run-real.sh        # builds, starts the app and the web viewer: http://localhost:8091/   (Ctrl-C ends it)
```

On the phone: **Settings › Network** → Wi-Fi, the address of this computer (the iPhone panel of the viewer shows it) and port 5678. Turn on IMU, RGB and
**Point Cloud** (colored map) or **Depth** (three times the rate, a third of the data, but a gray map), then **Start Streaming**. Over a cable: `connection: usb` in `configs/sensor_stream.yaml`; a Lightning cable
does not carry the point cloud without gaps. When the program is started again, tap **Start Streaming** again.

Hold the phone so that walls or furniture are in view, move slowly, and keep faces and hands out of most of the picture.

**Saving** the map in the Map panel also writes `splats.ply`, a photo-like Gaussian splat map learned from the RGB pictures while walking (needs RGB and a GPU). It holds what was learned until then.

## Several phones

Shows the phones side by side, each with its pictures, IMU, GPS and a screen to press (published on `<phone>/touch`). No SLAM.

```bash
CONFIG=configs/two_phones.yaml ./run-real.sh
```

`configs/phones.yaml` names them (`iphone_left`, `iphone_right`) and gives each its Wi-Fi port: 5678 and 5679. Put that port into the app of that phone. Depth alone is about 14 MB/s for each phone.
Tried with two made-up phones, not yet with two real ones.

## Settings

| File in `configs/` | |
|---|---|
| `sensor_stream.yaml` | Wi-Fi or USB, which data to take, size of the pictures |
| `rgbd.yaml` | The lens of the phone: iPhone 11 Pro Max, front camera. Another phone needs its own values |
| `point_cloud_reconstruction.yaml` | `voxel_size`: one cell of the 3D map (3 cm) |
| `gaussian_splatting.yaml` | Splats |
| `icp_odometry.yaml`, `cartographer_node.yaml` | Position, and its correction |

Known limits: a quick movement or a picture filled by a hand can lose the position, and the map then tilts. Accuracy has not been measured.
Building needs what srf-engine and iphone-srf need (among them libjpeg).
