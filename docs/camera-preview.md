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
3. Click **4 Return to initial vision position** (the first planar XY capture / yaw
   pivot). Put the reference PCB in the camera field of view. Click **1 Record
   initial vision position**, then **2 Capture and save backtracking template**
   without moving the robot or PCB between these two actions. This saves the
   absolute workpiece capture XYZ, TCP orientation and undistorted PCB image pose
   in the current production profile's `profile.json` (`backtracking` field).
4. Keep this PCB fixed. Manually jog the nozzle onto its desired pickup target,
   including descending to the surface if needed. Click **Record nozzle target
   (absolute workpiece XYZ)**. This records the absolute target and calculates
   **offset = nozzle target − saved vision capture position**. The page shows
   both XYZ positions and their difference. Recording the target again replaces
   only the target; it never resets the vision reference.
5. The operational sequence is **4 → 3 → 5**. Return to the initial vision position
   with **4**, put the PCB in view, then click **3 Align PCB to template**.
   The algorithm sends XY translation and yaw together in one controller MoveL
   target, obtains fresh stopped feedback and captures a new frame. It repeats
   until measured center/yaw errors satisfy the chosen tolerances (defaults
   0.20 mm and 0.30°). Each measurement is written to the camera status and launcher
   log with measured center/yaw errors and observed/template image poses.
6. Click **5 Apply saved nozzle offset at vision Z**. It applies the saved relative
   XY/yaw transform from the aligned pose. When alignment changes TCP yaw, the
   taught XY vector rotates by that yaw difference. Current vision Z is preserved;
   **the recorded target surface Z is saved for inspection but is not commanded**.
   Manually descend afterward to verify the pickup position. Button 3 performs
   alignment only and never applies the nozzle offset automatically.

The old A/B buttons are removed. Existing A/B offsets cannot be used with this
workflow: teach **4 → 1 → 2**, then jog and **Record nozzle target** once. Saving a
new image template clears the previous nozzle target because the PCB placement
may have changed. The vision template and its target are saved together under the
current production profile and restored when reopening the app.

Taught nozzle offsets allow up to **100 mm total XY distance and ±20° yaw**,
independently of the ±20 mm PCB vision-correction region. Button 5 sends **one
MoveL combining the entire XY translation and yaw rotation**, preserving vision Z.
Studio checks the plane bounds, 100 mm distance and 20° orientation limits again
before dispatch. Restart both Camera Preview and FR3 Studio for this protocol.
To teach yaw, jog the nozzle to the desired heading before recording its target.
After alignment, final yaw = aligned yaw + taught yaw difference; the taught XY
vector rotates by the alignment yaw difference. Roll/pitch offsets are not taught.
If target recording fails, the reason remains beside button 5 until a target is
successfully saved. If the target has the same XY/yaw as the
vision reference (for example, only surface Z differs), button 5 reports that no
movement is needed and sends no command. Clicking 4 when already at the initial
vision pose likewise sends no command.

For faster operation, use **3 + 5 Combined move (no image recheck)…** below
button 5. Existing templates and nozzle targets work with this additional action;
buttons 3 and 5 retain their independent behavior. Start at vision Z with the PCB
visible, or return there with button 4 first.

The combined action captures and undistorts one fresh frame, measures the PCB,
and calculates the full vision XY/yaw correction. It then rotates the taught
nozzle XY offset by the predicted alignment heading and adds the taught yaw
difference. The resulting final pose is sent as **one straight MoveL**, with no
stop at an intermediate camera-aligned pose, no second image, and no retry loop.
It uses the existing workpiece TCP speed and keeps current vision Z. Robot
feedback still confirms arrival, but there is no image-settling delay afterward.
The log labels the image error as an initial measurement; final visual error is
unmeasured, so no detected final overlay is shown. Live video and the optional
template overlay continue normally. The separate destination-fixture secondary
correction is taught and run with its own buttons; it does not alter this action.

The initial vision correction must be within ±20 mm per XY axis and ±20° yaw;
the **combined** command must fit within 100 mm total XY / ±20° yaw and Studio
plane bounds. Two individually valid transforms can have a sum above these
limits; the action rejects that sum without clipping it or splitting movement.
The direct path differs from doing 3 and 5 separately, so review its clearance
in the confirmation dialog. This action does not descend or operate vacuum.

### Secondary vision correction at the destination fixture

The separate **Record destination fixture baseline** action teaches the desired
PCB pose after the board has been seated completely in the tight-fit fixture.
Keep the robot stopped, jog the TCP/nozzle to the intended placement pose, and
record a fresh camera frame. The saved profile stores the undistorted PCB image
pose together with the TCP workpiece XYZ/yaw, base TCP record, tool identity,
plane signature, and a fingerprint of the CAD, SIFT, anchors, intrinsics and
shared planar mapping. Re-teach if those calibration assets change.

During production, carry a PCB to a clear position near the fixture where the
camera can see a textured PCB patch, then use **Secondary fixture correction
(carrying PCB)**. It uses the same undistorted planar camera-to-workpiece
mapping, and permits a partial PCB view while preserving SIFT inlier and
consensus checks. It rejects scale disagreement above 5%, which guards against
using the shared planar mapping when the carried-board camera height differs
too much from the taught fixture height. The current nozzle/PCB setup has been
operator-tested with acceptable secondary-correction precision using this shared
mapping; no dedicated hand-eye calibration is required for that setup. A future
height or mounting change requires accuracy to be checked again.

The correction composes the observed camera-relative PCB transform with the
saved fixture TCP pose, accounting for the PCB being rigidly carried by the
nozzle. It sends at most one coordinated workpiece-frame XY/yaw MoveL, capped
at 10 mm and ±10° and by the current shared Studio travel limits; larger
corrections are rejected and require repositioning.
The current workpiece Z is explicitly held, robot feedback must confirm the
target, and no descent or gripper/vacuum action occurs. This is a one-shot
correction: it does not recapture the image or measure the remaining visual
error after motion. The operator must review the straight path and confirm the
board is retained before running it; verify fixture seating independently.

### Supervised one-board cycle

Open **Supervised pick/place cycle** from PCB backtracking. The active
production profile must contain the pickup vision template, taught nozzle
target and destination fixture baseline. Jog the nozzle to the desired PCB
touch position and use **Record current TCP as nozzle-touch Z**. This saves a
signed relative workpiece-Z delta from the original vision snapshot, not an
absolute planar coordinate. Add base-TCP transit waypoints by jogging to each
clearance pose and capturing it. Jog to the desired stationary approach pose
above the destination fixture, then click **Record current TCP as placement
checkpoint** below the waypoint table. This captures the full base XYZ/RX/RY/RZ
pose and displays its workpiece XYZ. It sends no robot motion. The checkpoint
is appended after the last transit waypoint as the exact-stop endpoint; its Z
and orientation are used as taught, without substituting the vision baseline's
position or the pickup snapshot height.

The checkpoint, speed, relative touch delta and route waypoints are saved in
the active production profile and restored after restart. Existing profiles
require a checkpoint to be taught before starting either cycle stage. Changing
the checkpoint clears route review; changed plane/TCP/calibration identities
require teaching it again. Review the final waypoint-to-checkpoint segment and
fixture clearance, then check the review acknowledgement.

After reaching the checkpoint with fresh stationary completion feedback, the
cycle calls the same **Secondary fixture correction (carrying PCB)** algorithm
and saved visual/fixture baseline as the standalone action. It holds the
checkpoint's workpiece Z and corrects XY/yaw toward that baseline's placement
target. Teaching a checkpoint does not reteach or relocate the vision baseline.
Teach the checkpoint near the intended fixture target, within the secondary
correction travel limits. Final descent remains manual.

For stage **2 PCB held: ascend, transport and correct**, set **Transport segment
travel limit** below the transport speed (1–1000 mm, default 100 mm). It saves
automatically per profile and covers the distance from the current TCP to the
first route point, every intermediate segment, and the final fixture segment.
Changing it clears the route-review checkbox. Camera Preview, Studio and the
worker enforce the same value; restart both apps after updating. This is
separate from **Return-to-vision travel limit**. Relative pickup Z limits and
secondary correction limits remain unchanged. Longer segments still use
controller-blended MoveL with sequential IK and an exact-stop endpoint; they
do not add obstacle avoidance.

第二阶段的“运输单段行程上限”位于运输速度下方，范围 1–1000 mm、默认 100 mm，自动
保存在当前生产配置中。覆盖当前 TCP 至首个路点、各中间段及夹具终点段。修改后须重新
勾选路线确认；该值独立于返回拍照位置行程上限，不改变接触 Z 或二次校正的限制。

After reviewing the route and checking the acknowledgement, **Start pickup
stage** aligns TCP +Z to the planar calibration's taught normal pose, returns to
the first calibrated XY/yaw capture, runs the existing one-image combined
vision + nozzle-offset MoveL, and descends by relative workpiece Z. The cycle
pauses at the touch pose. Confirm that the PCB is held (vacuum/gripper I/O is
not controlled by this app) before clicking **PCB held: ascend, transport and
correct**. The robot ascends using the inverse relative Z distance, then uses
FR3 Studio's existing sequential-IK, controller-side blended MoveL route and
exact-stop destination endpoint. Once over the fixture it runs the one-shot
secondary correction and stops for supervised final descent.

For a continuous latency measurement, use the separate **1 + 2 Run continuous
cycle (latency test)** button below the two stage buttons. After one initial
confirmation it runs the same pickup and transport operations, proceeding
directly from confirmed nozzle-touch Z to ascent without the PCB-held pause
or a programmed pickup dwell. Arrange PCB retention externally before starting:
the app neither controls nor verifies vacuum/gripper operation. The original
two-stage workflow remains available for manual retention confirmation.

Continuous mode requires the same taught checkpoint and route review. Cancel,
endpoint feedback, travel limits and image-motion guards remain active; failure
does not skip ahead to the next stage. It stops at the corrected fixture
approach, leaving final descent manual. Stage durations and total elapsed time
appear in the dialog and launcher log. Total time starts inside the worker
after the confirmation dialog and ends after secondary correction; it includes
capture, registration, motion and feedback waits, but not human confirmation
time. A failed/cancelled run logs elapsed time without claiming completion.

Relative pickup descent/ascent holds the live TCP attitude captured at dispatch,
rather than moving back to a historical orientation lock. After completion the
orientation lock is refreshed from the measured endpoint. The existing lock
drift, capture-pose, travel and path checks still apply. A vertical-path error
reports measured ΔX, ΔY, yaw drift, thresholds and Z progress. During travel,
the lateral tracking envelope is 0.25 mm and yaw drift remains limited to
0.15°. This accommodates small transient tracking deviations without relaxing
the stationary endpoint requirement: 0.10 mm total XYZ error and 0.15° yaw
error. A matching completed command outside that endpoint tolerance fails
immediately; transport cannot start from it. The cycle status and launcher log
identify ascent, blended transport and secondary correction separately, with
start/completion and elapsed-time messages for pickup motions and ascent.

During blended transport, Studio publishes TCP and safety status from the
independent robot feedback socket, including while sequential IK or the final
blocking MoveL occupies the command channel. The monitor makes no additional
controller RPC calls and preserves each packet's receive timestamp. Feedback
loss, stale packets, controller faults and tool/workpiece changes still fail
the route and trigger Studio's independent stop path. Route progress never
marks the motion complete; the matching worker reply and endpoint checks do.

Motion handoffs use the matching Studio worker-completion ID together with a
fresh, stationary endpoint snapshot. The completion records its feedback
timestamp; the current snapshot must be at least that new, newer than the
pre-move sample, motion-ready, and within the existing pose tolerances. The
cycle proceeds on the first qualifying snapshot instead of waiting for three
idle samples. Pending/mismatched outcomes cannot advance the cycle. Local
status checks remain 150 ms apart while waiting; no extra controller polling
is introduced. Legacy commands without motion IDs retain the conservative
three-sample fallback. The rolling-shutter settling delay for iterative
re-imaging remains; cycle motion-to-motion handoffs do not use it.

循环使用匹配的命令完成 ID 和新鲜、静止且到位的反馈继续下一步，不再额外等待三次空闲
采样。完成事件绑定反馈时间戳；会话、TCP、平面、权限、位置容差、取消和超时检查保留。
等待期间仍每 150 ms 读取本地状态，不增加控制器 RPC 轮询频率。

The cycle never sends an absolute pickup Z target, never releases the PCB, and
does not automate final descent or fixture insertion. Stop/cancel requests use
FR3 Studio's stop path; an uncertain in-flight command is not retried. Review
clearance for the complete path, especially blended corners, and keep physical
robot stop access available. Begin with low transport speed and raise it only
after supervised trials. Camera Preview and FR3 Studio must both be restarted
to load the new authenticated route/orientation bridge support.

“受监督取放循环”在当前生产配置内保存相对接触 Z、基坐标 TCP 中转路点和 MoveL 速度。
先记录吸嘴接触点相对原拍照 Z 的工件 Z 差值，再示教安全中转路点。取料阶段对齐 TCP +Z，
返回首个平面标定位置，执行已有的单次 3 + 5 合并视觉运动，并按相对 Z 下降。应用会暂停，
等待操作员确认 PCB 已被吸住；本程序不控制真空/夹爪。确认后按相反相对 Z 上升，通过 FR3
Studio 的顺序 IK 和控制器端 MoveL 拐角平滑路线到达夹具上方，执行一次二次视觉校正，
随后停止并由操作员手动完成最终下降。请低速开始并检查整个路径及平滑拐角的安全间隙。

“Record destination fixture baseline” 记录 PCB 完全入夹具后的目标 PCB/TCP 相对位姿，保存在
当前生产配置中。运输阶段在夹具附近且相机能看到 PCB 纹理时，运行“Secondary fixture
correction”。它允许局部 PCB 画面，但要求比例差不超过 5%，并且只发送一条不超过
10 mm / ±10° 的工件坐标 XY/偏航 MoveL；保持当前 Z，不下降、不松夹爪、不复拍验证。
当前吸嘴/PCB 配置已实测确认精度可接受，继续共用平面标定，无需专用手眼标定。
若后续高度或安装位置改变，需要重新验证精度。

The planar calibration page's **Z tolerance** and **max correction** controls
are stored automatically in the active production profile whenever changed.
They are restored when that profile is activated and the page is reopened.
Existing profiles without these values use the original defaults: 0.5 mm Z
tolerance and 2.0 mm maximum correction. These limits belong to the product
profile's verification workflow; the shared planar transform remains global.

“3 + 5 合并运动（不复拍）”只采集一次图像，将视觉校正与示教吸嘴 XY/偏航偏移
合成为一条直线 MoveL，保持当前拍照 Z。机器人反馈确认到位，但不复拍验证、不迭代；
最终视觉误差未经测量，不绘制最终检测叠加。原有 3、5 按钮保持原来的功能。
合并结果必须满足总 XY 100 mm、偏航 ±20° 和工件平面边界限制；二次视觉校正使用独立按钮执行。

For the original **3 Align PCB to template**, the allowed correction range is
±20 mm per workpiece X/Y axis and ±20° yaw.
Each move is further limited by FR3 Studio's shared travel limits and the
existing 10 mm / 10° camera correction caps. Z remains at capture height
(with a 0.5 mm interlock); this action **does not descend or operate vacuum**.
It reports measured image alignment, not a guaranteed physical pickup accuracy.
Verify residual nozzle-to-board accuracy independently before production use.

Yaw is computed using the calibrated orbit basis so image mirroring and angle
signs are handled explicitly. Center translation includes the TCP-to-camera
lever arm: rotations happen around the calibrated TCP-axis projection, not
around the image center or the PCB center. The XY Jacobian rotates with current
TCP yaw. When yaw is travel-limited, XY is recalculated for that actual partial
rotation before its own distance cap is applied. Re-imaging after each step corrects prediction error instead of
assuming command acceptance means alignment succeeded.

The loop stops on incompatible camera/plane/TCP calibration, Z mismatch, stale
state, session changes, poor scale agreement, non-convergence, a failed capture,
or 16 corrections. Move completion requires three fresh stopped feedback samples
at the commanded target, followed by a settling delay for the rolling-shutter
camera. An in-flight failure or Cancel requests Studio's software stop (which
requires reconnecting/rearming as with Studio's Stop button); a failed stop
request is reported explicitly. Closing the dialog waits for this cancellation.

先点击“4 返回初始拍照位置”，将参考 PCB 放入视野，依次点击“1 记录初始拍照位置”
和“2 拍照并保存回溯模板”。保持 PCB 不动，点动吸嘴到 PCB 上的目标表面，再点击
“记录吸嘴目标（绝对工件 XYZ）”。偏移始终等于目标绝对坐标减去模板拍照坐标。
正常运行顺序为 **4 → 3 → 5**：返回拍照位、视觉对齐、应用吸嘴偏移。第 5 步保持当前
拍照高度，不下降到已记录的表面 Z，请手动下降验证。模板和目标保存在当前生产配置中；
重新采集模板后必须重新示教吸嘴目标。旧 A/B 偏移不再使用。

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

After updating coordinated XY/yaw motion, restart **both Camera Preview and
FR3/Cartesian Studio**. A running Python process keeps its old implementation
until restarted; restarting only the camera does not update Studio. Camera
backtracking checks Studio's advertised motion capabilities before capture or
motion and reports a restart requirement for an older bridge without requesting
a stop. Then reconnect, verify the TCP/plane and enable Cartesian motion.

更新 XY/偏航同步运动功能后，请同时重启相机预览和 FR3/Cartesian Studio。只重启相机
不会更新正在运行的 Studio。回溯定位在拍照或发出运动指令前检查兼容性；旧版 Studio 会
提示重启，不会因此请求停止。重启后重新连接、确认 TCP/工件平面并启用笛卡尔运动。

Coordinated motion keeps the requested workpiece Z unchanged. Because Studio
and its worker sample the stationary controller at different times, the worker
allows 0.05 mm of feedback difference (the existing capture-pose tolerance),
rather than demanding 0.001 mm agreement. Larger differences are rejected with
current Z, target Z and their difference; the separate 0.5 mm calibrated-height
interlock remains in force.

A queued camera command now carries a motion ID. Studio publishes a matching
worker rejection or completion through the local link. A definite rejection
before an SDK motion call ends backtracking promptly and preserves the connection
instead of waiting 45 seconds and requesting stop. Cartesian motion remains
disarmed after a rejected command. Unknown outcomes, changed sessions and
communication failures still use the stop path.

同步运动保持目标工件 Z 不变。Studio 与工作进程先后读取静止反馈时允许 0.05 mm 的差异，
超出后显示当前 Z、目标 Z 和差值；0.5 mm 标定拍照高度检查保持有效。工作进程明确拒绝、
尚未发送的运动会立即反馈给相机，不再等待 45 秒后请求停止；连接保留，但需重新启用
笛卡尔运动。通信异常或无法确认是否执行时仍请求停止。

### Return to the planar calibration yaw pivot / 返回平面标定偏航轴心

The backtracking page's **4 Return to initial vision position**
button returns to the first of the nine XY captures in the shared planar
calibration. The three yaw captures were taken at that same TCP XYZ, so this is
the calibrated yaw pivot. Studio uses that capture's absolute workpiece XYZ and
base TCP orientation; the return no longer depends on the separately recorded
pickup pose.

The confirmation dialog shows the target pose. This is a real robot move; check
the nozzle, PCB and path clearance before accepting. Studio requires the current
verified TCP/base workpiece and Cartesian motion to be ready. The target must be
inside the workpiece plane bounds and within the profile's **Return-to-vision
travel limit** and the 20 degree orientation limit for one move. Adjust the
control above button 4 in PCB backtracking (1–1000 mm, default 100 mm); it saves
automatically and also applies to the supervised cycle's initial return.
This permits a longer straight MoveL, without adding obstacle avoidance. Other
jog, nozzle-offset and transit-segment caps are unchanged. The GUI and worker
both recheck the chosen limit. Restart Camera Preview and Studio after updating.
The app waits for
fresh stopped feedback at the full pivot pose. It does not operate vacuum or
pick a part.

“4 返回初始拍照位置”会返回全局平面标定中九个 XY 采样的第一个 TCP 位姿。
三个偏航采样就在该 XYZ 位置完成，因此它是标定的偏航轴心。Studio 使用该采样记录的
绝对工件 XYZ 和基坐标 TCP 姿态，不再依赖单独记录的取料位姿。

确认窗口会显示目标位姿。这是真实机器人运动；执行前请检查吸嘴、PCB 和路径空间。
Studio 必须已验证 TCP/基工件坐标并启用笛卡尔运动。目标须在工件平面行程内，单次平移
不超过当前配置的“返回拍照位置行程上限”（按钮 4 上方，1–1000 mm，默认 100 mm，
自动保存），姿态变化不超过 20°。该值也用于循环的初始返回，仍为直线运动，无自动避障。
程序会等待新鲜的停止反馈
确认到达完整偏航轴心位姿，不会控制真空或执行取料。

### Controller Lua execution and vacuum I/O

The pick/place cycle window now offers **Client sequencing (debug)** and
**Controller Lua sequencing (production)**. Lua mode preloads/probes a controller
receiver and executes each reviewed motion batch without host round trips between
its instructions. Vacuum DO, confirmation DI, timeout, optional dwell and the
explicit **Ignore vacuum confirmation input** checkbox are saved in the current
production profile. Output is disabled by default; legacy profiles stay in debug
mode. See [controller setup, firmware limitations and the annotated wiring diagram](controller-lua-cycle.md).


### Persistent production Lua

After reviewing the carrying route and recording the placement checkpoint, use
**Preload production Lua + route** in the cycle window. The preload is an empty
no-motion/no-I/O test. The first production button starts one program that stays
running across primary vision, pickup, transportation, secondary vision, and
between buttons 1 and 2. Fixed carrying points are uploaded with the program;
image-dependent targets are sent together at runtime.

Use **End production → Manual mode** before jogging or final manual descent.
Vacuum stays unchanged. Closing the cycle window or Cancel stops production;
a reconnect and preload is required afterward. Editing the route, checkpoint,
route speed, transport limit or controller configuration requires a new preload.
Client sequencing remains the debug option.
