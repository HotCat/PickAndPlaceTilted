# 12-pose camera-to-workpiece calibration / 12 点相机标定

The camera preview fits a planar mapping for **X/Y translation and yaw**. It is
not a general 3-D hand-eye solve. FR3 Studio remains the only process allowed
to command the robot.

## Before collecting

1. Connect the real FR3 in FR3 Studio. Apply and verify the TCP, select the
   intended calibrated workpiece plane, align and lock the TCP +Z normal, and
   verify plane directions and travel bounds.
2. In XYZ controls, check **Allow reviewed camera verification moves while this
   window is unfocused**, enable Cartesian motion, then return to camera preview.
3. Select **Select matching intrinsics** and choose the fitted `intrinsics.json`
   for the open camera. Backend, serial, native image size, resolution preset
   and mirror state must match. Captures and preview clicks use undistorted
   pixels from this point onward.
4. Fix the fiducial chessboard on the workpiece plane. Do not move the board,
   change camera mode/focus, or change the selected plane during calibration.
   Use editable inner-corner dimensions (default 11×8) and square spacing
   (default 1.5 mm).

## Capture exactly 12 views

**Nine XY translation views:** capture a spread of nine stopped TCP positions
across X/Y. Keep TCP workpiece Z and yaw fixed for all nine. The detector pairs
the chessboard center pixel with the current TCP workpiece XY.

**Three yaw-axis views:** return TCP X/Y/Z to the first XY capture. Keep TCP +Z
aligned with the plane normal and keep TCP position fixed. Rotate only about
workpiece +Z; spread the three yaw values across at least 25° (about −20°, 0°,
+20° or wider). These views estimate the image location of the TCP yaw axis and
its pixel orbit basis.

After collecting the nine XY views, use **Move to first XY capture (yaw pivot)**
to have FR3 Studio return to the saved first XYZ pose before taking yaw views.
Review the target and confirm the straight-line move. Studio rejects targets
outside the selected plane limits or farther than its 100 mm single-move cap;
manually jog closer and retry when needed. The locked orientation is preserved.

The application checks stage order and rejects changed plane, camera mode,
orientation, TCP pivot or calibration height during capture. Delete an XY view
to invalidate the yaw captures and collect the three yaw views again. Click
**Fit 12-pose calibration** only after all 12 views are present. Review the XY
fit residual, yaw-axis center and saved workpiece Z, then save the profile.
Saved profiles use schema 3; older planar affine profiles are deliberately not
migrated. Recapture the requested 12 views.

## Vision guidance and Z interlock

The live panel shows current workpiece Z beside the saved calibration Z. A
vision-guided XY or yaw move is refused when their difference exceeds the
editable Z tolerance (default 0.5 mm). The check is repeated by FR3 Studio when
it receives the move, so stale preview state cannot bypass the Z interlock.

**Restore workpiece Z** proposes a separate, explicitly confirmed vertical
move to the saved calibration height. It preserves workpiece XY and the locked
orientation, is capped by the operator move cap and shared Studio linear limit
(and never exceeds 10 mm per request), and still uses FR3 Studio's normal
controller readiness and plane-bound checks. For a larger correction, jog
manually in small safe steps, then use the restore control for the remainder.

Select a target pixel in the undistorted live preview. **Move selected pixel to
image center** uses the nine-point XY mapping rotated by the current workpiece
yaw. **Rotate selected point to image center** uses the three-point yaw-axis
fit and commands a bounded workpiece +Z rotation at fixed TCP position. Both
require explicit confirmation, matching plane/camera profiles, motion-ready
Studio state, and calibration-Z agreement. Position corrections are capped by
the move cap and 10 mm; yaw corrections are capped by the configured rotation
limit and 10°.

Samples and fit metadata live under
`~/.local/share/pickplace-workbench/camera-calibration/planar-affine/<profile>/`.

## 中文说明

相机预览使用 **12 个机器人位姿**标定工件平面中的 X/Y 平移和偏航角。该方法不是
通用三维手眼标定。机器人指令仍只能由 FR3 Studio 发送。

开始前，连接真实 FR3，应用并验证 TCP，选择工件平面，将 TCP +Z 对齐并锁定到平面
法线，检查轴向和行程。在 XYZ 控制中勾选 **Allow reviewed camera verification moves
while this window is unfocused**，启用笛卡尔运动后再切回相机预览。然后选择与当前相机
后端、序列号、原始分辨率、分辨率预设和镜像状态匹配的 `intrinsics.json`。之后预览和
采集都会使用去畸变像素。棋盘必须固定在工件平面上；默认内角点为 11×8，方格间距
1.5 mm，均可编辑。

先采集 **9 个 XY 平移点**：在 X/Y 范围内选择分布较广的九个静止 TCP 位置，期间保持
工件 Z 和 TCP 偏航角不变。再采集 **3 个偏航轴点**：回到第一个 XY 点，并保持 TCP
X/Y/Z 不变，只绕工件 +Z 旋转至少 25° 的总范围（建议约 −20°、0°、+20° 或更大）。
这三点用于估计 TCP 偏航旋转轴在图像中的中心及像素轨迹基向量。程序会检查采集顺序、
平面、相机模式、姿态、旋转中心位置和标定高度。删除任意 XY 点后，原三点偏航数据会
一并删除，需要重新采集。完整采集 12 点后拟合并检查残差、旋转轴中心及保存的工件 Z。
采集完九个 XY 点后，可点击 **Move to first XY capture (yaw pivot)**，由 FR3 Studio 返回
保存的首个 XYZ 点，再进行三个偏航点采集。程序会显示目标并要求确认；超出工件平面
限位或单次 100 mm 距离限制时会拒绝，请先手动点动靠近后重试，并保持锁定姿态。
旧版仿射配置不迁移，请按新流程重新采集。

实时窗口会显示当前工件 Z 和标定时保存的 Z。两者差值超过可调容差（默认 0.5 mm）时，
所有视觉引导的 XY 或偏航移动都会拒绝执行；FR3 Studio 接收指令时还会再次检查 Z。
**Restore workpiece Z** 会单独提出恢复至保存高度的垂直移动，需明确确认；它保持工件
XY 和锁定姿态，受应用移动上限和 Studio 直线行程共同限制，每条指令最多 10 mm。更大
差值请先手动分段点动，再执行剩余的小范围恢复。

在去畸变实时图像中选择目标像素后，可使用 **Move selected pixel to image center**，
它会根据当前工件偏航角应用九点 XY 映射；也可使用 **Rotate selected point to image
center**，按三点偏航轴标定结果在 TCP 位置不变时绕工件 +Z 旋转。两种操作都要求明确
确认、匹配的相机和平面、Studio 运动就绪且当前 Z 与标定 Z 一致。平移最多 10 mm，偏航
最多为 Studio 设定的旋转行程且不超过 10°。
