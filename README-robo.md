# pose_estimation

ROS 2 Jazzy package: USB webcam pose estimation for tagged (ArUco) and
untagged objects. One setup ([pixi](https://pixi.sh) + RoboStack) runs on Windows,
Linux PCs and a Raspberry Pi (64-bit OS).

## Layout

```
pose_estimation/
├── pose_estimation/
│   ├── aruco_node.py             # ArUco detect + solvePnP(IPPE_SQUARE) + TF
│   └── object_detection_node.py  # untagged: color / ball / texture
├── config/
│   ├── camera_calibration.yaml   # YOUR calibrated file (replace placeholder!)
│   └── objects.yaml              # HSV ranges + sizes of the 3 objects
├── launch/pose_estimation.launch.py
└── rviz/pose_estimation.rviz
```

## Setup (once)

ROS 2, OpenCV and all deps install into `.pixi/` inside the repo (like a venv). No system ROS install.

**Windows** (PowerShell):
```powershell
irm -useb https://pixi.sh/install.ps1 | iex     # once, then open a new terminal
git clone <labcode url> pde3802; cd pde3802
pixi install
pixi run launch
```

**Linux / Raspberry Pi** (64-bit OS, e.g. Raspberry Pi OS or Ubuntu):
```bash
git clone <labcode url> pde3802 && cd pde3802
bash install.sh       # pixi, camera permissions, environment, build
pixi run launch       # in a new terminal
```

`pixi run launch` builds first, then starts the camera, detectors and RViz.
After editing code or config, no rebuild is needed. After **adding** a new file (e.g. a reference photo in `config/`), run `pixi run build`.

To run other ROS commands (calibration, `tf2_echo`, ...), open a ROS shell first:
```bash
pixi shell
source install/setup.bash      # Windows: install\setup.bat
```

**Do NOT `pip install opencv-python`**: it clashes with `cv_bridge`. Add packages to `pixi.toml` instead.

## Calibration (Phase 4)

1. Drive autofocus off (name varies): `v4l2-ctl -d /dev/video0 -c focus_automatic_continuous=0`
2. Run:
   ```bash
   ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
     --ros-args -r image:=/camera/image_raw -p camera:=/camera
   ```
3. Gate: RMS < 0.5 px. Save, copy `ost.yaml` over
   `config/camera_calibration.yaml`, verify:
   ```bash
   ros2 topic echo /camera/camera_info --once   # k must be non-zero
   ```

## Run everything (Phase 7 gate)

```bash
pixi run launch
```

Override as needed (inside the ROS shell above):
```bash
ros2 launch pose_estimation pose_estimation.launch.py \
  camera_device:=/dev/video0 marker_size:=0.047 use_rviz:=true
```
On Windows `camera_device` is the webcam number (`0`, `1`, ...).

## Nodes

| Node | Purpose | Verify |
|---|---|---|
| `v4l2_camera_node` (Linux) / `image_publisher` (Windows) | webcam -> `/camera/image_raw` | `ros2 topic hz /camera/image_raw` >= 15 Hz |
| `static_transform_publisher` | `camera_link` -> `camera_optical_frame` | `ros2 run tf2_tools view_frames` |
| `aruco_node` | markers IDs 3, 7 -> TF `aruco_<id>` | marker at 50 cm: `ros2 run tf2_ros tf2_echo camera_optical_frame aruco_3` shows z ~ 0.50 |
| `object_detection_node` | untagged objects -> TF | frames move in RViz, vanish when removed |
| `rviz2` | saved config | Fixed Frame `camera_link`, TF names on |

## Testing per object (Phase 9)

- Depth check: tape measure vs `tf2_echo` z at 0.25 / 0.50 / 1.00 m.
- Robustness: move sideways, tilt, partial occlusion, change background/lighting.
- Re-tune HSV on the Pi (its lighting differs from WSL): adjust
  `config/objects.yaml`, `--symlink-install` picks up changes without rebuild.

## Troubleshooting

| Problem | Fix |
|---|---|
| Windows: `DLL load failed while importing _rclpy_pybind11` | Another Python's DLLs are on PATH (e.g. `anaconda3\Library\bin`). Remove them from your user PATH |
| Windows: Python nodes crash (exit code 3221225477) | RoboStack `rclpy` bug with params files / long `-p` strings. Keep Python node settings as defaults in the code |
| Camera node shows no image on Windows | Close other apps using the webcam; try `camera_device:=1` |
| RViz black/crashes | `export LIBGL_ALWAYS_SOFTWARE=1` before launching |
| Permission denied on `/dev/video0` | Re-run `bash install.sh`, then log out and in (WSL: `wsl --shutdown`) |
| v4l2_camera rejects format | Linux: swap in `usb_cam` with `pixel_format:=mjpeg2rgb` |

WSL only, webcam (PowerShell, once as admin): `winget install --exact --id dorssel.usbipd-win --source winget`,
`usbipd bind --busid <id>`; then each session: `usbipd attach --wsl --busid <id>`.
Clone the repo inside WSL (`~/`), not on `/mnt/c` or `/mnt/d`: `.pixi/` is per-OS.
