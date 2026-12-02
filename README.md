# PickAndPlaceTilted

Vision and robot commissioning tools for a pick-and-place project. The camera
preview remains a separate tool; the FR3 app can also open it on demand for
fixed-chessboard hand-eye and workplane calibration.

**Start from the desktop:** open **Pick & Place Workbench / 取放工作台启动器** to
configure, start/restart tools and view live logs. Install with
`./tools/install-workbench.sh`; see the [launcher guide](launcher/README.md) for
configuration, source paths and adding tools through JSON.

| Component | Entry point | Guide |
| --- | --- | --- |
| Tool launcher / 工具启动器 | `./launch-workbench.sh` or desktop shortcut | [English / 简体中文](launcher/README.md) |
| MindVision / Hikvision aiming preview / 工业相机瞄准预览 | `./preview-camera.sh` (MindVision) or `./preview-camera.sh --backend hikvision` | [Launch, SDK setup and aiming notes / 启动说明](docs/camera-preview.md) |
| Camera intrinsics / 相机内参标定 | Camera preview → **Intrinsic calibration / 相机内参标定** | [Chessboard capture and calibration / 棋盘采集与标定](docs/camera-intrinsics.md) |
| Chessboard workplane / 棋盘工件平面 | FR3 → **Workpiece planes → Chessboard auto-calibration…** | [Hand-eye capture and TCP +Z alignment / 手眼采集与 TCP +Z 对齐](docs/chessboard-workplane.md) |
| Tilted-camera rectification / 倾斜相机校正 | `python app.py` | Camera calibration and settings are available in the application. |
| PCB CAD registration / PCB CAD 配准 | `python tools/select_pcb_holes.py` | [Registration, recipes and Hikvision capture](docs/pcb_cad_localization.md) |
| FAIRINO FR3 calibration and XYZ positioning / FR3 标定与 XYZ 定位 | From `fr3-cartesian/`: `.venv/bin/python -m fr3_cartesian` | [English](fr3-cartesian/README.md) · [简体中文](fr3-cartesian/README.zh-CN.md) |

The FR3 application has its own environment, dependency pins, SDK installer and
tests under **[fr3-cartesian/](fr3-cartesian/)**. It provides TCP pivot calibration,
multiple workpiece planes, native joint/base jogs, independent TCP jog speed,
calibration persistence, and English/Simplified Chinese UI switching. It starts
disconnected and includes a simulator. The real-robot-only chessboard wizard
estimates camera-to-TCP and board-to-base transforms from stopped pose pairs,
creates a persistent plane, and can optionally align TCP +Z after explicit
confirmation. Joystick teaching is retired from its UI.

FR3 程序使用独立 Python 环境，支持 TCP 标定、多个工件平面、原生关节点动与基坐标
点动、独立 TCP 点动速度、标定保存和中英文切换。启动时不连接机器人，可先使用仿真器。
新增真实机器人棋盘手眼标定：固定棋盘，采集多组停稳的机器人姿态和相机图像，创建并保存
工件平面；只有明确确认后才会执行 TCP +Z 对齐运动。夹爪控制和产线视觉识别仍需后续开发。

See the [FR3 architecture notes](fr3-cartesian/docs/architecture.md) for coordinate
conventions, SDK compatibility, test commands and the intended vision integration
boundary, and the [production plan](fr3-cartesian/docs/production-plan.md) for
remaining recipe, gripper and line integration work.
