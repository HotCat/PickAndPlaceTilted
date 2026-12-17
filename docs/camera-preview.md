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

The preview now uses named **Production profiles / 生产配置** as the operator
entry point. Create one profile during setup (for example `H89二代key`), attach
the board DXF and matching intrinsic calibration, then use **Register using probe pads…** to match at least two pads
and teach a SIFT reference from the verified overlay. Click **Save profile** to
bundle the current setup. Camera settings (exposure, gain, gamma, contrast,
resolution, auto exposure and X/Y mirrors), CAD layer, calibration files,
probe recipe and SIFT template are saved together. The planar camera-to-workpiece
calibration is shared across products, selected once in the planar calibration window.

In production, select the profile name. The preview validates and loads its
camera settings and vision assets into memory, then waits with live preview
running. **Evaluate PCB registration / 评估 PCB 配准** captures a fresh frame,
undistorts it with the profile's OpenCV Brown-5 `K` and `D`, locates the saved
probe pads using the SIFT pose seed plus local circle refinement, and draws the
CAD contour and red PCB-center mark over the captured image. Results report the
center in DXF-local millimetres and undistorted image pixels, plus the CAD `+X`
angle (positive clockwise in image coordinates). The overlay stays visible
until **Resume live preview** is clicked. This evaluation only estimates an
image-space pose; it does not command the robot.

The first-time setup controls are under **Profile setup and camera parameters…**.
After changing a calibration or camera setting, click **Save profile** to
update the selected bundle. **Save as…** creates a new production profile.
Each profile is stored together under:

```text
~/.local/share/pickplace-workbench/production-profiles/<profile-name-scope>/
```

The profile is tied to a camera backend and serial. Activation refuses a
different camera or any missing, invalid, or CAD-incompatible asset before
starting an evaluation.

This parser supports the project's millimetre ASCII DXF recipe; binary DWG
files must first be exported as DXF. Validate the overlay and repeatability at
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

## Camera-only settings profiles / 单独的相机参数配置

Operators use the bundled **Production profile / 生产配置** at the top of the
main window. Former camera-only JSON settings remain on disk for compatibility,
but their separate Save/Load controls are hidden. Camera exposure, gain, gamma,
contrast, resolution and X/Y mirrors are saved with the CAD, intrinsic
calibration, probe-anchor recipe and SIFT reference
in one production profile. Tune or change setup assets, then click **Save
profile / 保存配置** to update the selected profile, or **Save as… / 另存为…**
to create another. Activation applies camera values and loads the whole validated
bundle together.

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

## Vision-guided backtracking / 视觉回溯定位

**Vision-guided backtracking… / 视觉回溯定位…** in the main production-profile
panel teaches the camera appearance of a correctly located nozzle, then aligns
new PCB images to that appearance. Restart both Camera Preview and FR3 Studio
after installing this version (the bridge now publishes TCP identity and fresh
feedback timestamps).

1. Save the production profile with CAD, probe recipe, SIFT and matching intrinsics.
   Open **Planar XY calibration → Load profile** once and choose your fitted
   **9 XY + 3 yaw calibration**. A successful Load or Save makes it the shared
   station calibration immediately, without another production-profile Save.
   The selection persists across application restarts and product changes.
2. In FR3 Studio, select the calibrated plane, verify the TCP, align/lock its
   orientation, verify axes/limits and enable Cartesian motion. Enable the
   existing permission for reviewed camera moves while Studio is unfocused.
3. Jog the nozzle to the desired pickup contact and click **Record current
   pickup pose** in backtracking. This records workpiece XYZ, heading and TCP
   identity; it sends no motion.
4. Lift **only workpiece Z**, preserving XY/yaw, to the saved planar calibration's
   capture height. Keep the reference PCB fixed. Click **Capture and save
   backtracking template**. It captures and undistorts a fresh image, registers
   the PCB, and saves its center/heading plus the pickup and capture poses inside
   the current production profile's `profile.json` (`backtracking` field).
5. With a new PCB at capture height, click **Align PCB to template…** and review
   the correction-area clearance. The algorithm corrects yaw first, obtains
   fresh stopped feedback and a new frame, then corrects XY. It repeats until
   measured center/yaw errors satisfy the chosen tolerances (defaults 0.20 mm
   and 0.30°). The tolerance defaults are stored when teaching a template.

The allowed correction range is ±20 mm per workpiece X/Y axis and ±20° yaw.
Each move is further limited by FR3 Studio's shared travel limits and the
existing 10 mm / 10° camera correction caps. Z remains at capture height
(with a 0.5 mm interlock); this action **does not descend or operate vacuum**.
It reports measured image alignment, not a guaranteed physical pickup accuracy.
Verify residual nozzle-to-board accuracy independently before production use.

Yaw is computed using the calibrated orbit basis so image mirroring and angle
signs are handled explicitly. Center translation includes the TCP-to-camera
lever arm: rotations happen around the calibrated TCP-axis projection, not
around the image center or the PCB center. The XY Jacobian rotates with current
TCP yaw. Re-imaging after each step corrects prediction error instead of
assuming command acceptance means alignment succeeded.

The loop stops on incompatible camera/plane/TCP calibration, Z mismatch, stale
state, session changes, poor scale agreement, non-convergence, a failed capture,
or 16 corrections. Move completion requires three fresh stopped feedback samples
at the commanded target, followed by a settling delay for the rolling-shutter
camera. An in-flight failure or Cancel requests Studio's software stop (which
requires reconnecting/rearming as with Studio's Stop button); a failed stop
request is reported explicitly. Closing the dialog waits for this cancellation.

先手动对准吸嘴并记录取料位姿，再仅沿工件 Z 抬升到平面标定的拍照高度，采集并保存
回溯模板。新 PCB 进入视野后，在相同拍照高度点击“将 PCB 对齐模板”，确认运动空间。
系统先校正偏航，再重新拍照校正 XY，直到视觉测量误差小于所设容差。模板保存在当前
生产配置中；更换相机模式、内参、平面、TCP 或配准资产后需要重新示教。此功能只完成
拍照高度的对齐，不执行下降或吸取。

### Shared planar calibration / 全局平面标定

The planar mapping describes the camera/robot/workpiece setup, so it is selected
once for the station. Its calibration JSON and sample images stay in their
original folder. The selection is recorded in
`~/.config/pickplace-workbench/shared-planar-calibration.json`
(`XDG_CONFIG_HOME` is respected). The main window shows the selected file and
capture Z. Selecting H89A or another product does not replace it.

A shared mapping is reused only when camera mode, lens parameters, workpiece
plane and capture Z match; changing those requires the corresponding calibration.
Backtracking templates still belong to individual products. Their geometry
fingerprints require reteaching when the shared mapping changes. Older product
bundles with a planar asset remain usable until a shared selection is made; a
broken or incompatible shared selection never silently falls back to an old asset.

在“平面相机标定”中成功加载或保存一次后，该标定立即成为所有产品共用的全局标定，
重启或切换产品后仍有效，无需另行添加到 H89A 或点击“保存生产配置”。全局共用不
代表可以跨不同相机模式、工件平面或拍照高度使用；视觉动作仍会检查这些条件。

### Live backtracking display / 回溯定位实时画面

Opening **Vision-guided backtracking** resumes the main camera live view.
**Show template contour and center (cyan)** overlays the saved target on the
undistorted stream. The checkbox controls only this visual guide; it does not
change the alignment target or enable motion. Native detection images remain
separate from the resized display.

During **3 Align PCB to template**, fresh captures and intermediate detections
leave the video running without detected-pose overlays. Once alignment succeeds,
an **orange center and rotated bounding box** show the final measured pose over
the live video, alongside the optional cyan template. This is labeled as a final
measurement, not continuous tracking; starting another operation clears it.

打开“视觉回溯定位”会恢复主窗口实时画面。勾选“显示模板轮廓与中心（青色）”后，
模板叠加在去畸变的实时图像上。定位运动期间不显示中间检测结果；成功完成后，以橙色
显示最终检测中心与旋转包围框，与青色模板对比。橙色结果是最后一次测量，并非实时跟踪；
开始下一次操作时自动清除。复选框仅控制显示，不改变定位目标或运动使能。
