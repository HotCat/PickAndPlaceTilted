# Camera intrinsic calibration / 相机内参标定

Open **Pick & Place Workbench → Camera preview → Start**, then click
**Intrinsic calibration / 相机内参标定…** underneath the camera open/live controls.
If preview is already running an older version, use **Restart** in the launcher.
The robot is not connected or moved by this feature.

The live camera was checked: **MV-GE502M-T, serial 051020320321**, monochrome,
2592 × 1944. OpenCV detected all **88 inner corners** on the board marked
`GP050 12*9-3`: 12 × 9 squares correspond to **11 × 8 inner corners**; square
side is **3 mm**. These are the new window's defaults. The older `app.py`
rectification tool's independent 5 mm default is not used here.

## Collecting a dataset

1. Choose the camera's resolution preset **before** collecting. Calibrate at the
   exact mode used in production: image dimensions, ROI/crop, binning and mirror
   settings must match. For this precision-first pick/place camera, start with
   **2592 × 1944 full 5 MP** if its field of view and cycle time suit the station.
   ROI can retain pixel scale while cropping field of view; BIN2X2 halves each
   output dimension and may improve frame rate/sensitivity, but reduces spatial
   resolution. Use either only after checking that pick features remain visible
   with enough pixels, then calibrate that mode separately. Fix focus, aperture
   and lens mounting. Enter an identifying lens/focus description and
   check **Focus/aperture fixed; board flat**. If focus changes, start a new session.
2. This is a rolling-shutter camera. Keep the camera and target stationary during
   calibration exposure. In production, stop robot/camera motion before capturing
   whenever possible: short exposure reduces blur but does not remove rolling-
   shutter skew caused by motion during sensor readout. Keep the full chessboard
   sharp and visible with some border around it. Avoid glare, motion blur and
   bending the target. Exposure/gain can be adjusted to keep images usable.
3. Click **Capture view / 采集当前视图**. A fresh full-resolution frame is acquired
   on the camera worker, then detected on another worker. The selected
   sample displays all 88 colored corners. GUI preview resizing/crosshairs never
   enter the calibration measurements. Raw images and refined corners are saved
   immediately; closing the program does not lose accepted samples.
   OpenCV's sector-based (SB) detector already provides subpixel corners. Native
   detection is attempted first; oversized projected squares may need a smaller
   detection image. The working size is recorded and pixel centers are mapped
   back to native coordinates. There is **no extra `cornerSubPix` pass**.
   Enable **Live framing / 实时取景** while arranging the next view (start live
   view in the camera window first). Capture switches back to the saved native
   image/corner overlay. Live framing is display-only and does not add samples.
4. Collect **20–30 different views**, with the board near the image center, edges
   and corners, at several distances, and tilted roughly 15–35° about **both**
   board axes where detection/focus permit. Include some larger board images to
   constrain distortion. Keep focus fixed. In-plane rotation alone is inadequate.
   The first verification image occupied about 5% of the image. That describes
   only that initial view, not the coverage of a subsequently collected dataset.
5. With the robot stationary, move the board by hand if practical. This window
   sends no robot commands. Moving a wrist-mounted camera through varied poses
   using separate teaching controls is also possible, but automatic robot motion
   collection and robot/camera synchronization are outside this feature.
6. **Fit intrinsics / 计算内参** becomes available after at least **10 enabled**
   views. Ten is a minimum, not an accuracy guarantee. Near-duplicate observations
   are rejected; geometrically degenerate/front-parallel datasets are rejected
   even if a numerical fit could produce a deceptively small error.

The first live view used for verification is retained at:

```text
~/.local/share/pickplace-workbench/camera-calibration/ge502m-11x8-3mm-initial/
```

The window restores the last saved session automatically. Confirm the lens/focus
setup is unchanged before adding views. This initial view is **not a completed
calibration**. New sessions receive a separate timestamped directory; older data
is preserved. Use **Resume session / 恢复采集** to choose another session folder.

## Inspecting and exporting

The fit uses OpenCV's pinhole model with five Brown distortion coefficients:

```text
K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]
D = [k1, k2, p1, p2, k3]
```

The window reports global RMS and each view's RMS in **native image pixels**,
focal lengths/principal point, observed-corner grid coverage, corner hull coverage,
and fitted board-normal diversity. The saved result also contains intrinsic
parameter standard deviations and per-view board-to-camera extrinsics.

Coverage uses **corner observations**, not chessboard centers. The nine grid
regions, X/Y corner spans and convex hull area are reported separately. Board
center statistics remain in JSON for information, but do not drive coverage
warnings: a large board can cover the edges while its center remains central.
Coverage and pixel-residual warning thresholds are advisory heuristics; neither
identifies the cause of an error or proves that image collection was faulty.

Inspect high-error samples in the list. Uncheck an unusable sample to exclude
it and refit; this keeps its image for later review. Select one or more rows and
use **Delete selected sample(s)… / 删除选中样本…** to remove observations and
their saved PNGs after confirmation. Deletion invalidates the old fit, and
export stays disabled until refitting. There is no silent removal of outliers.
Adding/excluding views invalidates the previous result until a new fit completes.
Warnings identify limited coverage, insufficient second-axis tilt, fewer than
20 views, large residuals, implausible parameters and large focal uncertainty.
A low training residual is not an independent validation of physical accuracy.

After fitting, **Show undistorted selected image** previews distortion removal
using the fitted K. **Export JSON / XML** writes either:

- JSON: camera/mode/lens identity, board dimensions, K/D, diagnostics and per-view
  residuals/extrinsics. Every fit also saves `intrinsics.json` in its session.
- OpenCV XML: K/D compatible with the older rectification loader, image size and
  serial; a companion JSON preserves all metadata. XML contains no robot frame.

New session images/manifests/results live beneath:

```text
~/.local/share/pickplace-workbench/camera-calibration/
```

`XDG_DATA_HOME` changes this root. Each `view-*.png` is stored at the native
capture dimensions, not the scaled live-preview size. The saved GE502M images
are **2592 × 1944** (full 5 MP); the original and corrected sessions each
contain 21 images, with 20 enabled observations. The UI shows the dimensions and
filename when a sample is selected. The first images are:

```text
~/.local/share/pickplace-workbench/camera-calibration/ge502m-11x8-3mm-initial/view-476a8b5a9420.png
~/.local/share/pickplace-workbench/camera-calibration/ge502m-11x8-3mm-sb-corrected-20261127-211147/view-476a8b5a9420.png
```

`session.json` stores all refined corner coordinates, camera settings per image,
enabled/excluded views and the current result. Configuration/lens controls are fixed after the first accepted view.
Samples with different camera serials, full image sizes, native ROI/binning/zoom,
resolution presets, mirror states or lens setup descriptions cannot be mixed.
A calibration is valid only for that recorded camera mode and physical lens setup;
do not apply full-resolution K unchanged to an ROI/binned mode. Externally changed
focus cannot be detected automatically; the operator must confirm it.

## What this does and does not establish

Intrinsics characterize **the lens and sensor projection**. No assumption is made
that the camera optical axis and TCP +Z coincide or are parallel. The mounting
photo shows a camera offset from the diamond tip; an image cannot measure that
rigid transform accurately. The existing four-point TCP calibration is preserved.

Intrinsics alone still do not estimate a robot-base workpiece plane or align the
TCP. The FR3 application now provides a separate [chessboard workplane
calibration workflow](chessboard-workplane.md) that estimates camera-to-TCP and
base-to-board transforms from multiple stopped robot poses while the board stays
fixed. That workflow is what uses these intrinsics. A simple unmarked chessboard
has a 180° coordinate-index ambiguity for workpiece +X/+Y; it does not prevent
estimating the plane normal. Pixel residuals must not be reported as TCP
millimetre positioning accuracy.

## Reprocessing sessions captured by the first implementation

The first version ran `cornerSubPix` with a 5 × 5 half-window after SB detection.
That additional gradient refinement can degrade SB's estimates on soft or
asymmetric edges. On the workstation's actual 20 enabled views, this step raised
the same-data fit from approximately **0.314 px** to **1.050 px**. Corrected native
SB detection with scale fallback gives **0.311 px**, maximum per-view **0.582 px**,
using every one of the same 20 views. No new images, discarded outliers or more
flexible distortion model were used. This is a software measurement issue.

That dataset also exposed the centroid-coverage heuristic's false positive:
only three board-center cells were occupied, but observed corners occupied all
nine regions and spanned about 93.3% of width and 90.2% of height, with a 76.8%
convex hull. The corrected coverage check no longer issues that warning.

For any old session, click **Reprocess saved images / 重新检测已保存图像**.
This creates an independent session directory, copies raw images unchanged,
re-detects every image, preserves include/exclude choices and automatically fits
when at least ten views are enabled. It does not mutate the source session or
silently drop failed images. Detection failure removes the incomplete copy;
fit failure retains the fully reprocessed dataset for review. The resulting
session is restored next time. Old samples are marked in the UI and old-corner
fits carry an explicit warning until reprocessed.

The corrected camera matrix differs from the old fit (focal length approximately
3094 px instead of 2966 px). Use the corrected result for subsequent work, while
still validating it independently: lower training RMS alone is not a physical
accuracy guarantee. Camera/hand–eye/robot settings were not changed.

旧版在 SB 检测后额外调用小窗口 `cornerSubPix`，在这组图像上反而使角点偏移。
同样20张有效图像、不增加图像、不剔除更多样本，修正后 RMS 从1.050降到0.311像素。
旧版还误把棋盘中心位置覆盖当成角点覆盖，导致错误提示采集范围不足。
点击 **重新检测已保存图像** 会新建独立副本并重新计算，保留原始图像、原始采集和
所有勾选状态。界面会恢复修正后的副本；后续使用新结果，仍需独立验证实际精度。

## 简体中文步骤

1. 精度优先从 **2592 × 1944 全5MP**开始，并确保生产时使用相同分辨率与采集模式。
   ROI或BIN2X2需确认视野与特征像素足够，并对新模式单独标定。滚动快门取像时保持
   相机和目标静止，生产取像前停止机器人运动。
2. 启动器选择 **Camera preview / 相机预览**，点击启动。在预览窗口点击
   **Intrinsic calibration / 相机内参标定**。
3. 棋盘填写 **11列 × 8行内角点，3 mm 方格边长**。先固定镜头对焦/光圈、分辨率及
   相机模式，填写镜头状态并勾选确认。
4. 每次保持完整棋盘清晰可见，点击 **采集当前视图**。采集会保存原图和亚像素角点。
5. 采集 **20–30张**：覆盖中心、边缘、角落，改变距离，并绕棋盘两个方向倾斜。
   建议固定机器人、手动移动平整的棋盘。仅平移或在平面内旋转不够。
6. 最少10张才允许计算；检查全局和每张图的重投影误差、覆盖率和警告。
   取消勾选坏样本后重新计算。点击导出保存 JSON 或 XML。
7. 取消勾选仅排除样本且保留图像；选中一行或多行并确认删除会移除样本及 PNG。
   自动恢复上次采集；镜头、分辨率、ROI、合并像素或镜像设置改变时必须新建。
   已采集的第一张实际图像保留在上面的 `ge502m-11x8-3mm-initial` 目录中，尚未完成标定。

内参只描述相机投影，不会把相机光轴当成 TCP +Z，也不会替换四点 TCP 标定。FR3 程序新增了
[棋盘工件平面标定流程](chessboard-workplane.md)，通过棋盘固定时的多组机器人姿态求相机到 TCP
及棋盘到基座的变换，再用已有的安全操作对齐 TCP。无标记棋盘的 +X/+Y 方向存在180°歧义。
下一步手眼标定才会确定相机与机器人之间的刚体变换。

## Verification

Synthetic tests recover known K/distortion from varied camera poses, reject
front-parallel degenerate views, check duplicates and geometry/lens mismatches,
and verify saved sessions and JSON/XML exports. Qt tests cover native capture,
background detection, persistence/recovery, failed captures and safe close during
calculation. The actual camera was used to capture/refine an 88-corner native
2592 × 1944 view. A complete physical calibration awaits the operator's varied
views; no fictitious intrinsics are generated from the single test view.

```bash
QT_QPA_PLATFORM=offscreen .venv-camera/bin/python -m pytest \
  tests/test_intrinsics.py tests/test_intrinsic_window.py tests/test_camera_window.py -q
```
