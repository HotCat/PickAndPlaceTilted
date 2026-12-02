# Chessboard workpiece-plane calibration / 棋盘工件平面标定

The FR3 **2 Workpiece planes → Chessboard auto-calibration…** wizard combines
the selected camera intrinsics with paired robot/camera observations. A single
image cannot determine the camera mounting rotation relative to TCP, so the
wizard first estimates `TCP←camera` and `base←chessboard` together while the
board stays fixed. It uses the real robot's reported base TCP pose and a native
resolution camera frame for each pair.

## Capture procedure

1. Leave the chessboard fixed and flat on the workpiece. The camera, lens,
   focus, aperture and mounting must stay rigid. Close the standalone camera
   preview or other program before opening this wizard's camera window.
2. Select the fitted intrinsics JSON for the same camera serial, resolution,
   crop/binning and mirror state used in the preview. The wizard starts with the
   most recent fitted profile; it still checks serial and pixel dimensions on
   every capture.
3. Connect to the **real FR3**, apply and verify the four-point TCP, select
   controller base workpiece 0, stop robot motion and any controller program,
   and use manual mode. Capture/solve are read-only robot operations.
4. Move the robot manually between captures using the main XYZ controls. Stop
   at each pose and click **Capture stopped pose + board**. Collect at least 8
   pairs; 12–20 is recommended. Include meaningful orientation changes about
   two axes, not translations or wrist spin alone. Keep the complete board sharp
   and visible. The wizard rejects robot movement during an individual capture.
5. Click **Solve camera-to-TCP**. The wizard checks rotational diversity and
   whether each pair predicts the same fixed board. It requires maximum
   consistency residuals no larger than 3 mm and 3 degrees. These are dataset
   rejection thresholds, not an accuracy claim. Inspect the reported RMS/max
   values and saved sample images before using this for production.
6. Name the plane and click **Create plane only** to save without motion, or
   **Create plane + align TCP +Z…** to review and confirm an in-place TCP
   rotation. That action uses the existing controller motion safeguards and
   retains the current TCP position. Check tool/workpiece clearance first.
7. The resulting local plane is selected in Workpiece planes and XYZ controls.
   Review +X/+Y/+Z and limits. Applying a local plane to a controller Wobj is a
   separate, explicit controller operation; this wizard does not upload a Wobj.

The plane origin is the first detected inner chessboard corner. +X and +Y follow
the detected corner grid, and +Z is their cross product. An unmarked rectangular
chessboard has a 180-degree ambiguity in its in-plane axes: the normal and
perpendicular TCP alignment remain valid, but do not use its +X/+Y signs as a
production datum unless the board has an asymmetric marker or another known
orientation convention. The resulting origin is a board-grid origin, not the
diamond contact point or the image center.

The currently fitted GE502M intrinsics use 2592 × 1944, an 11 × 8 inner-corner
grid, and 3 mm squares. That board spans only about 33 × 24 mm. Use a larger,
rigid, dimensionally verified board for production hand-eye calibration if the
camera can see it sharply across the required poses. Rolling-shutter images
must be captured with the robot stationary. Camera reprojection pixels,
hand-eye consistency residuals and TCP positioning accuracy are distinct
quantities; validate the resulting plane against a physical reference before
production.

Camera images are stored next to the selected intrinsics at
`robot-hand-eye/YYYYMMDD-HHMMSS/`. The base board pose and camera-to-TCP result,
intrinsics identity, residuals and paired robot poses are saved in the FR3
calibration session file. Deleting a plane does not automatically delete the
hand-eye record or captured images.

棋盘自动标定将选定内参与多组机器人/相机同步观测组合起来。单张图像无法确定相机与
TCP 的安装旋转，因此必须保持棋盘固定，通过不同机器人姿态同时求出 `TCP←相机` 与
`base←棋盘`。请连接真实 FR3、应用并验证四点 TCP、停止机器人及控制器程序，并在手动
模式下逐个停稳采集至少8组（建议12–20组）姿态。需要绕两个方向改变姿态。

采集和求解本身不移动机器人；只有点击并确认“创建平面并对齐 TCP +Z”才会在当前位置
执行 TCP 转向。棋盘坐标原点为检测到的第一个内角点。无标记矩形棋盘的平面内 +X/+Y
存在180°歧义；法向和垂直对齐仍有效，但生产定位需使用非对称标记或已知方向约定。
本功能只保存本地平面，上传控制器 Wobj 仍需单独确认操作。当前3毫米方格棋盘尺寸较小，
建议生产时改用更大且尺寸准确的刚性棋盘，并通过实体基准独立验证精度。
