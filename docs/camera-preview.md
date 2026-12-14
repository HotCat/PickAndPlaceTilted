# Camera preview / 相机预览

The standalone preview reuses the PCB registration tool's camera window. It can
run as a camera-only viewer, rectify frames for calibration workflows, and
estimate a PCB's coarse image-space pose from CAD. It does not control the
robot. Choose either SDK at launch. Device enumeration, acquisition and
parameter writes run on one worker thread; the GUI never owns native camera
buffers.

Use **Intrinsic calibration / 相机内参标定…** in the preview to collect chessboard
views, fit K/distortion, inspect pixel errors and export profiles. See the
[intrinsic calibration guide / 内参标定说明](camera-intrinsics.md) for the verified
11 × 8 inner-corner, 3 mm board and the collection workflow.

Use **Planar XY calibration / 平面 XY 标定…** to fit an undistorted camera-pixel
to FR3 workpiece-plane X/Y/yaw mapping from **9 translation + 3 yaw stopped robot
poses**. The default board size is editable **11 × 8 inner corners**, with
**1.5 mm** square spacing. It saves the calibration workpiece Z, checks live Z
before vision moves, and provides a bounded restore-Z action. It
requires selecting the fitted `intrinsics.json` matching the open camera mode;
the tool undistorts live and captured frames before detection, fitting and
verification. It uses FR3 Studio's loopback-only, tokenized link for robot state
and explicitly confirmed, bounded verification moves. Read the full
[planar calibration guide / 平面标定说明](planar-camera-calibration.md) before
using it on the real robot.

## PCB center and rotation from CAD / 通过 CAD 估计 PCB 中心与旋转

In **PCB CAD pose / PCB CAD 位姿**, open the board's ASCII DXF, select the layer
containing one closed board outline, and select the fitted intrinsic profile
for the currently open camera. The profile must match the camera backend and
serial, native resolution preset, image dimensions, and mirror state. Click
**Estimate PCB pose from snapshot / 拍照估计 PCB 位姿**. The app captures a new
full-resolution image, undistorts it with the profile's OpenCV Brown-5 `K` and
`D`, then estimates the CAD pose from the H98 fixture-hole geometry and visible
partial contour. The green line is the projected CAD outline; the red cross
marks its area centroid. Results report the centroid in DXF-local millimetres,
its pixel location in the undistorted image, the CAD `+X` angle (positive
clockwise in image coordinates), scale, contour support, and fit time. The
overlay stays on screen until **Resume live preview** is clicked.

The selected DXF/layer and intrinsic file are remembered locally for the next
preview launch. This parser supports the project's millimetre ASCII DXF recipe;
binary DWG files must first be exported as DXF. Current registration expects a
single closed outline and the four H98 corner fixture circles. Pose is an
image-space coarse estimate for visual aiming, not a robot/workpiece transform,
hand-eye calibration, or qualified placement result. The frame's `+X` rotation
is measured relative to camera image axes; it does not by itself say which
direction the robot should rotate. Validate the overlay and repeatability at
the intended camera height, focus, lighting, and production resolution before
using estimates for motion.

## Launch on this workstation / 本机启动

```bash
cd /home/hotcat/Downloads/fr3robot/PickAndPlaceTilted
./preview-camera.sh
```

The default backend is **MindVision**, using the **installed `libMVSDK.so`**, the
same library loaded by the working GTK demo (`/usr/lib/libMVSDK.so` here).
The library under the unpacked `linuxSDK_V2.1.0.6/lib/x64/` has a different hash
and finds zero devices on this workstation, while the installed version detects
the `MV-GE502M-T`. The launcher therefore no longer forces the unpacked SDK root.
No system files are modified. The scan status shows the library being loaded.

默认使用 GTK 演示程序所用的已安装 SDK。本机压缩包内的库与已安装库不同，前者无法
检测到这台相机，因此启动脚本已取消强制使用该目录。

Select the device → **Open camera** → **Start live view**. Use resolution, exposure,
auto exposure, gain, gamma, contrast and mirror controls. **Exposure, Gain, Gamma
and Contrast have horizontal drag sliders beside their numeric editors**, like
the OCR application's camera controls. Drag to tune the live image, or type an
exact value and press Enter/leave the editor; no Apply click is needed for these
four parameters. Writes are coalesced on the camera worker, with at most one
write/readback in flight; slider updates do not stop/restart acquisition.
Exposure uses a logarithmic scale when the SDK range is wide so short exposures
remain easy to adjust. Other parameters use linear native SDK scales. Unsupported
controls are disabled. Opening does not overwrite exposure or gain.
Use **Apply parameters** for resolution and mirror changes (or to apply the whole
form). These changes retain the existing acquisition pause/resume behavior.
MindVision gain uses native integer SDK units; Hikvision gain uses dB.

For **manual exposure**, click **Manual exposure / 手动曝光** (or uncheck Auto
exposure), then drag Exposure or enter microseconds. The auto-exposure checkbox
also applies immediately; manual exposure controls are disabled while it is on.
Gamma and contrast use the same native scales as GTK_demo (100 is neutral on
this camera). Applying them selects the SDK's parameter-generated LUT so their
changes affect the processed image.

## Camera profiles / 相机参数配置

At the top of **Camera parameters / 相机参数**:

- **Save as… / 另存为…**: name a new profile after tuning, for example
  `Chessboard` or `Part inspection`. The name must be unique for this camera.
- **Save / 保存**: update the selected profile with the current camera values.
- Select a profile, then **Load / 加载** to apply it. Selecting a name alone
  does not change the camera. Profiles are discovered again when opening the
  camera, so they remain available after restarting preview.

Each profile is a separate, editable UTF-8 JSON configuration file underneath:

```text
~/.config/pickplace-workbench/camera-profiles/<backend>/<camera-serial-scope>/<profile-name-scope>.json
```

The scopes include readable names and hashes to keep file paths unambiguous.
The complete path is shown beneath the profile buttons and in launcher logs.
`XDG_CONFIG_HOME` overrides `~/.config`. English and Chinese names are supported.
Profiles are independent of the source checkout and are not committed to Git.

Save waits for any queued/in-flight slider edits, then records **actual SDK
readback**: exposure, gain, gamma, contrast where supported, auto exposure,
mirrors, native image size, resolution preset and ROI/binning geometry. Apply
pending resolution/mirror form edits first if you want those saved; Save does
not silently apply an unapplied form. When auto exposure is on, the saved
exposure is a snapshot; loading restores automatic mode rather than fixing that
exposure value. Existing profiles are updated only by the explicit Save button.

Load checks backend/serial, supported parameters, ranges and resolution preset
before writing. It cancels queued slider edits, waits for any in-flight write,
pauses live acquisition, applies the profile, checks SDK readback and resumes
live acquisition if previously running. An SDK failure is reported and actual
readback is shown; hardware parameter writes are not transactional, so a partial
failure can leave some settings changed. Invalid profiles are never silently
clamped or applied to a different camera. Malformed files are listed in the
profile panel instead of hiding the error.

MindVision presets can be restored directly. Custom ROIs and Hikvision
ROI/binning modes currently require their saved geometry to match the camera's
current mode; otherwise loading stops with an explanation. Profiles contain
camera tuning settings, **not** intrinsic K/distortion, lens focus or robot
calibration. Changing resolution or mirrors may invalidate a previously fitted
intrinsic calibration. Camera open continues to preserve the camera's existing
settings; profiles are applied only when Load is clicked.

在 **相机参数** 顶部，调节好后点击 **另存为…** 创建命名配置，例如“棋盘标定”或
“零件检测”。点击 **保存** 更新当前选中的配置；切换到其他配置后点击 **加载**
才会应用。每个配置独立保存为 JSON 文件，按相机接口和序列号隔离，重启后仍可选择。
保存会等待滑块写入完成，再读取相机的实际参数；未应用的分辨率、镜像修改需先点击
Apply。加载会校验配置、应用参数并恢复之前的实时预览，失败时显示错误。
文件路径显示在按钮下方及启动器日志中。配置不包含相机内参、镜头对焦或机器人标定。

The **Resolution / 分辨率** list comes from `CameraGetCapability`, just like
GTK_demo. It selects a real acquisition preset with its complete ROI/binning
configuration, not just display resizing. Acquisition pauses while settings are
applied and then resumes if it was running. This GE502M exposes:

| Preset | Mode |
| --- | --- |
| 2592 × 1944 | Full 5 MP |
| 2048 × 1536 | ROI |
| 1920 × 1080 | ROI |
| 1280 × 1024 | ROI |
| 640 × 480 | ROI |
| 1296 × 972 | BIN2X2 |

The preview image is scaled to fit the window; native acquisition uses the
selected preset. A banner above the image reports the actual native output size,
active preset, and any selected-but-not-applied preset. A resolution combo change
is only pending until **Apply parameters** is clicked. After Apply, compare the
native-size banner and the scene/FOV, not the displayed window size. ROI can crop
the field of view, and binning reduces spatial resolution. Recheck fiducial/
crosshair alignment after changing presets.

选择相机 → **Open camera（打开）** → **Start live view（实时预览）**。
曝光、增益、伽马和对比度支持横向拖动滑块，实时生效，无需逐次点击应用。
右侧可输入精确数值，按回车或离开输入框生效。曝光范围较大时使用对数滑块，方便
调节短曝光；其余使用 SDK 原生线性刻度。不支持的参数会变灰。
手动曝光请点击 **Manual exposure / 手动曝光**，关闭自动曝光后拖动或输入微秒值。
自动曝光勾选项也立即生效。分辨率和镜像仍点击 **Apply parameters** 应用。
分辨率列表与 GTK_demo 一样来自相机 SDK，实际
修改采集模式，而非仅缩放显示。ROI 可能裁剪视野，切换后请重新检查十字线对准。
默认显示中心十字线，便于粗略对准标记；十字线只叠加在显示画面上。

For the existing Hikvision camera / 使用现有海康相机：

```bash
./preview-camera.sh --backend hikvision
```

Hikvision uses the installed MVS SDK at `/opt/MVS`; override with
`HIKVISION_MVS_ROOT` if needed. The full PCB registration application remains
available via `python tools/select_pcb_holes.py`; its existing camera button still
opens Hikvision capture for registration.

## Recreate environment / 重建环境

The dedicated `.venv-camera` is independent of the robot's `.venv`:

```bash
/usr/bin/python3 -m venv .venv-camera
.venv-camera/bin/python -m pip install -r requirements-preview.txt
```

The preview uses PySide6 6.8.3 and headless OpenCV (OpenCV is only used for image
processing). This avoids competing Qt plugin paths and a Qt 6.12 shutdown heap
error reproduced with the existing camera-window tests on this machine.

To use a different SDK / 指定其他 SDK：

```bash
./preview-camera.sh --sdk-root /path/to/linuxSDK_V2.1.0.6
# Force the same exact library as this workstation's GTK demo:
./preview-camera.sh --sdk-library /usr/lib/libMVSDK.so
# Equivalent direct entry point:
.venv-camera/bin/python -m pcbvision.preview --backend mindvision --sdk-root /path/to/linuxSDK
```

`MINDVISION_SDK_ROOT` selects the architecture subdirectory in `lib/`;
`MINDVISION_SDK_LIBRARY` overrides the exact `.so` path. Libraries are not bundled
in Git. The older `app.py` MindVision rectification workbench also honors these
environment variables through the shared vendor wrapper.

## Aiming and detection / 对准与设备检测

The crosshair marks the **image center**, not a calibrated TCP projection. A
TCP-mounted camera has an optical offset, lens distortion and an aiming error
that changes with working distance. Preview supports rough fiducial aiming;
accurate robot coordinates require camera/hand–eye calibration or a separately
validated fixed working-distance offset. This tool does not change robot planes
or move the robot.

十字线表示图像中心，并不等同于 TCP 投影。相机与 TCP 的偏移、镜头畸变及工作距离
都会影响瞄准精度。本工具适合粗定位；精确标定还需手眼标定或经过验证的固定工作距离
偏移补偿。预览程序不会连接机器人，也不会修改工件平面。

If no cameras are found, click **Find cameras** after checking power/cable and
closing vendor camera applications. For GigE cameras check the host interface
and camera subnet; for USB cameras check USB detection and device permissions.
The SDK's `88-mvusb.rules` may be needed on systems without camera USB permissions;
it is not installed automatically. SDK loading and finding a physical device are
separate checks.

Verified MindVision acquisition from `MV-GE502M-T (051020320321)`, a monochrome
2592 × 1944 camera, using the installed SDK. Close GTK_demo before opening it in
our preview: camera acquisition requires exclusive access. The unrelated USB
Hikvision `MV-CB013-20UM-C` remains available through the Hikvision backend.

## Tests

```bash
.venv-camera/bin/python -m pip install pytest
QT_QPA_PLATFORM=offscreen .venv-camera/bin/python -m pytest \
  tests/test_mindvision_camera.py tests/test_hikvision_camera.py tests/test_camera_window.py
```

Mock SDK tests cover native-buffer release on ISP failure, independent frame
ownership, mono/color output, transport errors versus ordinary timeouts, snapshot
freshness, parameter errors and cleanup after disconnect/partial initialization.
