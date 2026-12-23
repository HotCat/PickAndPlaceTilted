# FR3 QX controller software upgrade preparation

Updated 23 December 2026: the user completed the software upgrade and restarted
the box. Direct SDK queries now report WebUI **v4.0.2**, controller
**V4.0.3-QX**, robot **FR3-V1-001(V6.0)**. The disconnect-stop API and repeated
zero-waypoint preload/handshake checks passed. See
[controller Lua verification](controller-lua-cycle.md#upgraded-controller-verified-preload-on-2026-12-23)
for the upload/parser/mode-transition fixes and the limits of that verification.

Staging directory: `/home/hotcat/Downloads/fr3robot/upgrade-staging/QX-V4.0.2-20261127/`.
Its `preflight.json` records package hashes and backup status.

## Required version and package

The official Python interface release notes explicitly add
`SetRobotStopOnComDisc` and `GetRobotStopOnComDisc` in **V3.9.4**, dated 25 March
2026. Before upgrading, the robot reported `FR3-V1-001(V6.0) / v3.8.5.1 / V3.8.25-QX`.
The correctly encoded, read-only `GetRobotStopOnComDisc([3])` request then
returned XML-RPC fault -506, method not defined. This is not cured by changing
only the PC SDK.

The official resources page currently supplies:

- **FAIRINO-CobotSoftware-QX-V4.0.2-20261127.zip** for QX controllers.
- A separate LA package, which is not the package selected for this robot.
- Python SDK release **v2.3.2_robot_v4.0.2**, explicitly matched to robot V4.0.2.

The user downloaded the QX ZIP from the vendor-linked Filez share. The archive
contains `RELEASE.md` and `software.tar.gz`. The staged tar file retains its
required exact filename. Its controller and WebUI metadata both report v4.0.2,
dated 2026-11-27; its model manifest includes `fr3`. The compressed controller
and WebUI payloads match the MD5 values included in their metadata. SHA-256
values in `preflight.json` identify the local files; they are not an independent
vendor authenticity attestation.

The official version table permits unrestricted version jumps from **V3.7.6
onward**. Therefore it does not require intermediate releases for this V3.8.x
installation. This is the general vendor upgrade rule, not a guarantee that
every custom installation, peripheral or safety setting needs no verification.
The downloaded release notes do not list additional upgrade prerequisites.

## What to upgrade

For this missing RPC method the relevant operation is **controller software
upgrade**, using `software.tar.gz`. Do not select the separate joint/control-box
slave firmware, slave configuration or encoder upgrade controls merely to obtain
this API. Those are separate procedures requiring their corresponding packages.

Observed hardware baseline:

- Robot: FR3 V6.0.
- WebUI: v3.8.5.1, build 2025-08-29 11:48.
- Controller: V3.8.25-QX.
- Control-box carrier: FR-CB-V0.5.
- Carrier firmware: FR_CTRL_FV2.010.12, Apr 29 2025 15:32:26.
- Slave chip: FAIRINO_EC_B.

The downloaded current SDK has dependency and protocol changes relative to the
installed V2.1.5 SDK. Its release notes describe communication changes from
V4.0.0, and its Python module imports `mbedtls`. It must be integrated and tested
with Studio's feedback parser and worker rather than blindly overwriting the
running SDK. The archive is staged but is not installed.

The new SDK's low-level XML-RPC call signatures are:

```python
proxy.GetRobotStopOnComDisc([3])
proxy.SetRobotStopOnComDisc([3, 1, 500])
```

They use one array argument. Port ID 3 means port 20004. The Workbench direct
calls were corrected to this wire format and regression tested; no setter was
called against the physical controller during upgrade preparation.

## Backups and installation sequence

1. Export the controller user-data backup through **辅助应用 → 工具应用 → 数据备份
   → 下载备份包**. Verify a completed local download and readable archive before
   proceeding. A “packaging succeeded” notice alone is insufficient. Do not
   substitute an unfinished `.crdownload` file for a verified backup.
2. PC configuration, production profiles (including H89A), calibration data and
   the current vendor SDK are already backed up under
   `backup-20261223-023800/pc-profiles-calibration-sdk.tar.gz` in staging. The
   controller About screenshot is saved alongside it. These data backups are
   not a complete old controller software image or a guaranteed downgrade path.
3. Stop app-driven robot activity, leave the robot unloaded and stationary, and
   close its application control connections. Preserve stable controller power
   and the wired network during installation. Confirm the reviewed upgrade
   before performing the upload that starts installation.
4. On the **installed v3.8.5.1 WebUI**, the actual path is **辅助应用 → 工具应用 →
   系统升级 → 软件升级**. The current online manual instead describes System
   Settings → About → Upgrade; the installed UI was inspected directly.
5. Select the staged `software.tar.gz` in the **top 软件升级** file picker.
   **上传升级包 starts installation**; this is not a harmless file-staging action.
   Do not use the lower 固件升级 / 进入Boot section.
6. Wait for 100% and the explicit upgrade-success/restart message. Then restart
   the control box as instructed by the vendor. Do not interrupt installation
   or restart early. Clear browser cache and inspect About after reconnecting.
7. Verify model, tool/TCP calibration, workpiece frames, payload, installation
   orientation, limits, safety configuration, IO polarity and Socket0 settings
   against the pre-upgrade data before enabling motion. Do not indiscriminately
   restore a full old backup or overwrite safety settings if data migrated
   normally. Keep vacuum disabled and confirmation bypassed as requested.
8. Integrate the matched SDK, validate live feedback, then test the disconnect
   API/readback and the zero-waypoint Lua protocol. Validate controller-enforced
   connection-loss stopping separately before commissioning production motion.
   An API returning success is not proof of physical stop latency.

The SDK also offers `SoftwareUpgrade(filePath, block)` and
`GetSoftwareUpgradeState()`. Its implementation uploads a type-1 file and then
invokes the upgrade. The installed SDK's file transfer already returned -1 for
Lua upload, so the inspected WebUI software-upgrade procedure is preferable for
this first upgrade. No SDK upgrade method has been called.

## Official references

- [Python release notes: V3.9.4 adds both disconnect-stop APIs](https://fairino-doc-en.readthedocs.io/latest/SDKManual/PythonVersionIntro.html)
- [Controller software downloads: QX and LA packages](https://fairino-doc-en.readthedocs.io/latest/download.html)
- [QX V4.0.2 vendor download](https://console.box.lenovo.com/l/31LhGm)
- [Software-upgrade procedure and version restrictions](https://fairino-doc-en.readthedocs.io/latest/CobotsManual/system.html)
- [Controller backup contents and restore behavior](https://fairino-doc-en.readthedocs.io/latest/CobotsManual/application.html)
- [SoftwareUpgrade and disconnect-stop API reference](https://fairino-doc-en.readthedocs.io/latest/SDKManual/PythonRobotOthers.html)
- [Matched Python SDK release](https://github.com/FAIR-INNOVATION/fairino-python-sdk/releases/tag/v2.3.2_robot_v4.0.2)
- [Matched SDK implementation](https://github.com/FAIR-INNOVATION/fairino-python-sdk/blob/v2.3.2_robot_v4.0.2/linux/fairino/Robot.py)
