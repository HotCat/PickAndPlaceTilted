# Planar camera-to-workpiece calibration / 相机平面标定

The camera preview can fit a robust 2-D affine mapping from native image pixels
to XY coordinates in a calibrated FR3 workpiece plane. Open **Planar XY
calibration / 平面 XY 标定…** from the camera preview. FR3 Studio must be running
locally; it remains the only process that can issue robot commands.

## Collection

1. Connect the real FR3 in FR3 Studio. Apply and verify the TCP, select the
   intended calibrated workpiece plane, lock the camera/TCP orientation, and
   enable Cartesian motion after checking the axes and travel limits.
   Before switching focus to the camera preview, also check **Allow reviewed
   camera verification moves while this window is unfocused** in XYZ controls.
   Without this explicit per-session permission, FR3 Studio disarms Cartesian
   motion when it loses focus and the preview cannot request a robot move.
2. Place the fixed fiducial chessboard on that plane. Keep its pose fixed and
   keep camera focus, lens, image mode, exposure/resolution and TCP orientation
   unchanged for the entire calibration.
3. Set the editable **inner-corner columns × rows** (default **11 × 8**) and
   square spacing (default **1.5 mm**). The square spacing is recorded as board
   metadata; the affine fit uses the known chessboard center and robot poses.
4. Click **Select matching intrinsics** and choose the fitted
   `intrinsics.json` for this camera. The tool checks backend, serial, native
   image size, resolution preset and mirror state. It applies the saved OpenCV
   pinhole/Brown-5 K/D model to live preview and captured frames before
   chessboard detection. The affine map, click coordinates and image center all
   use that same undistorted pixel space. Changing camera mode or intrinsics
   clears the collected views; capture a fresh set.
5. Move the stopped robot to at least six well-spread XY positions. At every
   position keep the TCP orientation fixed and click **Capture stopped pose +
   native frame**. Every image must contain the full selected chessboard. The
   UI pairs its geometric center with the current TCP XY in the selected plane.
   Views are saved under
   `~/.local/share/pickplace-workbench/camera-calibration/planar-affine/<profile>/views/`.
6. Click **Fit affine map**. The RANSAC fit needs six inliers and useful spread
   in both image and plane X/Y. Inspect the matrix, inlier count and residuals;
   delete bad views and collect better spread if needed. Save the profile to
   JSON. Keep the JSON and its `views/` directory together when moving it.

## Verification

Click a target in the live preview. The click is converted from the scaled
preview to the native calibration-image pixel coordinate. The proposed planar
delta moves that pixel toward the image center. Review the direction and size,
then explicitly confirm the move. FR3 Studio verifies the selected plane
signature, real-robot connection, fresh safe stopped/manual state, applied TCP,
locked orientation, verified axes and Cartesian enable state. The correction
must be within the operator-selected cap and is hard-limited to 10 mm per move.
The camera preview never connects to the robot controller directly.

FR3 Studio and the preview communicate over a loopback-only HTTP bridge using a
per-run token. FR3 Studio publishes a private session descriptor under
`~/.local/share/pickplace-workbench/`; it removes the descriptor when it closes.

## Scope and limitations

This is a planar affine pixel-to-robot mapping, not a general 3-D hand-eye
calibration and not a replacement for TCP or workpiece-plane calibration. It
assumes a fixed board, fixed camera/TCP orientation, one selected workpiece
plane, unchanged camera mode/focus, and a locally planar area. The selected
intrinsic profile corrects lens distortion for its calibrated camera mode;
incorrect or stale intrinsics can still bias the mapping. Perspective, changing
height or tilt, and camera movement can invalidate the mapping. Use it for rough
aiming and small verification corrections; retain
independent physical travel limits and inspect the actual robot motion.

## 中文说明

相机预览中的 **Planar XY calibration / 平面 XY 标定…** 使用 OpenCV RANSAC 拟合
图像原生像素到 FR3 已标定工件平面 XY 的二维仿射映射。FR3 Studio 必须在本机运行，
且只有 FR3 Studio 能发送机器人运动指令。

连接真实机器人，应用并验证 TCP，选择正确的工件平面，锁定相机/TCP 姿态，并检查
轴向和行程后启用笛卡尔运动。切换到相机预览前，还需在 XYZ 控制中勾选
**Allow reviewed camera verification moves while this window is unfocused**。如果未明确启用，
FR3 Studio 会在窗口失去焦点时禁用笛卡尔运动，相机预览也就不能请求机器人移动。
点击 **Select matching intrinsics**，选择与相机后端、序列号、原始分辨率、分辨率预设和
镜像状态匹配的 `intrinsics.json`。程序会在实时预览和采集图像上应用保存的 OpenCV
针孔/Brown-5 K/D 模型，然后检测棋盘。仿射映射、点击坐标和图像中心都使用同一套
去畸变像素坐标。更改相机模式或内参后会清空已采集视图，需要重新采集。
棋盘固定在工件平面上；整个采集过程中保持棋盘不动、
TCP 姿态不变，并保持相机焦距、镜头、分辨率和成像模式不变。内角点数量可编辑，
默认 **11×8**，格距默认 **1.5 mm**。机器人停止后，在 XY 平面内移动到至少六个
分布较广的位置，每个位置采集一张包含完整棋盘的原始分辨率图像。程序将检测到的
棋盘格中心像素与当前 TCP 在工件平面中的 XY 坐标配对。点击 **Fit affine map** 拟合，
检查矩阵、内点数和残差后保存配置。图像保存在
`~/.local/share/pickplace-workbench/camera-calibration/planar-affine/<配置名>/views/`。

验证时在实时预览中点击目标像素。程序会将预览缩放坐标换算为标定图像原生像素，
计算让该像素移向图像中心所需的平面 XY 小位移，并要求用户明确确认。FR3 Studio 会
检查机器人连接、状态新鲜度、TCP、姿态、工件平面、轴向确认及笛卡尔运动许可。每次
验证移动的硬上限为 10 mm。相机预览本身不会直接连接控制器。

该功能是二维局部平面映射，并非通用三维手眼标定，也不能替代 TCP 或工件平面标定。
它要求棋盘固定、相机/TCP 姿态固定、使用同一工件平面且相机模式和焦距不变；透视、
错误或过期的内参、高度或倾角变化都可能导致映射失效。仅用于粗略瞄准和小范围验证移动。
