# Controller Lua cycles and vacuum wiring

Camera Preview → PCB pick/place cycle now has an **Execution mode** selector.
Existing profiles default to **Client sequencing (debug)**. The three existing
pickup, transport and continuous-cycle buttons use the selected mode. No fallback
from Lua to client execution occurs after a failure.

## Persistent production program and preloaded route

**Preload production Lua + route** uploads one bounded receiver containing the
fixed carrying waypoints, placement checkpoint, route speed, and verified IK.
It tests the exact receiver using a zero-point batch, exits, and restores Manual.
No motion or output action is performed by preload. Any change to the fixed route,
checkpoint, route speed, transport travel limit, plane, TCP, or I/O/network
configuration requires a new preload. This is session-local verification; restart
or disconnect invalidates it. The profile files remain the durable source.

The first production action loads/starts this program once. It remains running
in Auto through later phases, vision calculations and operator button waits:

* **1 Start pickup stage**: plane alignment/return, primary vision, combined
  nozzle alignment, relative descent and configured vacuum action. Lua waits at
  the verified stopped pickup endpoint for the operator's next action.
* **2 PCB held: ascend, transport and correct**: relative ascent, preloaded
  carrying route, exact-stop fixture checkpoint, secondary vision and correction.
* **1+2**: the same pickup and carrying instructions in a single batch, followed
  by secondary vision/correction within that same running Lua invocation.
* **End production → Manual mode**: ends the idle program and verifies stopped
  feedback and Manual mode before ordinary jogging is enabled. It does not
  release vacuum. Use this before the final manual descent.
* **Cancel / close / lost Preview lease**: terminate the program and motion;
  require reconnect/preload. Never automatically turn vacuum off.

Only the fixed route can be preloaded. The approach, touch and ascent poses
change with each primary image, and the secondary correction is also dynamic.
Studio resolves continuous IK and validates every full path before sending GO.
A cached waypoint is referenced by index only when its current IK agrees with
the cached solution; an alternative valid branch is sent explicitly, never
silently replaced by cached joints. All dynamic points and cached references are
sent together, followed by one READY/GO exchange, removing per-point network
acknowledgments. Lua buffers and validates the whole bounded batch before moving.

Every run has a unique program token and session nonce; every phase uses a
monotonic step number and single-use GO. Duplicate, stale, partial or mismatched
commands do not execute. An idle heartbeat keeps the socket receive alive, but
cannot initiate a move or repeat a phase. A separate Preview ownership lease is
checked by Studio even between button presses. A different camera window cannot
continue or renew this session. Ordinary camera/Studio jog APIs remain blocked
while the program is active; only its owner can submit a reviewed phase or end
production. Auto-mode vision readiness is exposed separately from ordinary
manual motion readiness.

At phase boundaries the robot must be stopped, the production program must still
be running, and fresh post-DONE feedback must meet 0.10 mm / 0.15 degree endpoint
tolerances. Exposure stability checks remain. Camera or controller faults abort;
no automatic motion retry occurs. The controller 20004 disconnect-stop and
independent ProgramStop/StopMotion paths remain enabled. Profile I/O values and
client sequencing/debug behavior are unchanged.

The earlier batch implementation and timing history below describe the migration
and its measurements, not the resident program's measured production speed.
A new supervised cycle is needed to quantify its latency improvement.

### Resident implementation verification (23 December)

The final Studio/controller zero-waypoint preload completed in 2.109 s,
verified protocol 3 and restored stopped Manual mode. No motion or output action
was sent. H89A's three carrying waypoints and placement checkpoint were included
in the uploaded program; the other approach/touch/ascent targets remain dependent
on each primary image. This measures preload, not production-cycle time.

Offline validation passed 492 Studio tests and 208 relevant Preview tests. These
cover the generated Lua interpreter, multiple phases under one ProgramRun,
cached/dynamic plan transfer, session ownership, idle heartbeat expiry, worker
loss, ambiguous BEGIN acknowledgement, recipe invalidation and Manual exit.
Test storage is isolated from running applications, and Qt test windows are
destroyed between cases. An earlier real-controller idle probe was interrupted
when a test overwrote the live link descriptor; the heartbeat watchdog stopped
the empty program. After isolating test storage and reconnecting Studio, the
repeat passed: `/fruser/production_ee70216db1c4.lua` stayed running for five
seconds at step 0, accepted its owning heartbeat, and ended normally. Fresh
feedback confirmed stopped Manual mode, ordinary motion readiness restored,
and TCP position change below 0.003 mm. No phase/movement or output command was
sent. The preload retained H89A's four fixed route points and verified status.
Receipts are saved under the user's data directory in
`pickplace-workbench/lua-uploads/qx-resident-production-preload.json` and
`qx-resident-idle-verification.json`. Physical cycle latency remains unmeasured.

Launcher logs now report the one-time production startup and each phase's
duration including preflight and endpoint feedback. Continuous-cycle totals
include startup when a new resident program must be started. Later cycles reuse
the active program until the operator selects End production.

## Compatibility and setup

### Manual exit after a long resident wait

The 19:38 and 19:40 Manual exits failed after approximately a minute without an
XML-RPC call. Lua END had stopped the program; the subsequent Manual-mode RPC
used an HTTP keep-alive connection that the controller had already closed.
Lua heartbeat and port-20004 feedback do not keep port-20003 HTTP alive.

A read-only comparison on V4.0.3-QX reproduced this: two transports queried
GetSoftwareVersion, waited 65 seconds, then queried again. The previous transport
raised `RemoteDisconnected: Remote end closed connection without response`;
the corrected transport succeeded. No motion, mode change, output or additional
SDK feedback connection was used for this comparison. The earlier five-second
resident test was too short to expose the expiry.

NoRetryTransport now closes its cached HTTP connection before the next request
when it has been idle for at least two seconds. Active request bursts retain
connection reuse. Each RPC is still sent only once: no retry follows an uncertain
response, including Mode, motion or output calls. Lua and the monitored feedback
channel stay connected. 173 targeted worker, SDK serialization, resident Lua,
UI and client tests passed, including idle refresh and no-replay regressions.
The operator subsequently confirmed that End production works with the fix.
This complements the read-only controller reproduction and the earlier
zero-waypoint resident lifecycle test; it is not a measurement of stop latency.

### Cycle latency diagnostics

The 23 December launcher logs show primary and secondary registration finishing
within the same second or next second after each snapshot. For example, the
12:08 cycle measured secondary vision at 12:08:58 and completed its correction
batch at 12:09:00. This does not isolate physical correction time from controller
handoff. A real **empty** preload probe through the running Studio took 2.323 s:
Auto appeared at 0.314 s, program running at 0.411 s, program stopped at 2.132 s,
and Manual/completion at 2.323 s. Read-only RPCs and reloading the already selected
stopped program measured roughly 1–3 ms each; CAD/SIFT asset loading took about
12–17 ms. These observations do not support attributing the long secondary
pause to image processing alone.

A follow-up empty probe measured 2.054 s inside the worker: 1.129 s from
ProgramRun to HELLO and 0.523 s from DONE to program stopped. Closing the PC
socket immediately after DONE did **not** improve those values. Socket-only
programs then isolated the cause: opening a fresh Socket0 connection took
1.133 s; sending through an already-open connection took 0.124 s. Without
CloseSocketConnect at the end, the foreground program stopped about 0.01 s
after sending its message. These are controller measurements, not estimates
of a complete production cycle.

Studio now keeps the Lua socket open between separately started batches.
Preload verifies a cold entry and a warm entry, both with **zero waypoints and
vacuum output disabled**. Each production batch still needs a matching HELLO,
a newly generated nonce, the full validated plan, READY, and a single-use GO.
The warm entry never reconnects or retries; loss of the connection invalidates
the runtime and requires preload again. Repreload, failure, and worker exit
close the retained socket. No Lua program remains running between batches.
The SDK state channel, disconnect-stop protection, endpoint checks, Manual
restoration, and exposure stability checks remain in place.

The complete generated receiver was then uploaded successfully and exercised
with empty plans, using the existing Studio bridge for fresh feedback (no second
SDK state connection). The cold batch took 2.011 s; three warm batches took
1.005, 1.002 and 0.994 s. Their ProgramRun-to-HELLO times were 0.128–0.131 s.
This confirms reuse across complete handshakes; bridge polling adds latency to
these measurements. No waypoint or vacuum action was sent. The receipt is
`~/.local/share/pickplace-workbench/lua-uploads/qx-warm-receiver-timing.json`.

QX's upload validator can report SocketSend success while returning no initial
SocketReceive data. The receiver therefore exits safely when its *first* header
read has no data, before plan acceptance or any output/motion. Subsequent missing
data remains an error. A real disconnected invocation still cannot report
HEADER/READY/DONE, so Studio never accepts this early exit as successful execution.
Both import behavior and real empty cold/warm runs are checked before deployment.

The final application-level preload passed through the restarted Studio worker
on 23 December at 12:39. Its cold batch took **1.557 s** and warm batch took
**0.564 s**. Compared with the previous 2.054 s empty batch, warm execution
removes 1.490 s (about 73%) of fixed handoff overhead. DONE-to-stopped dropped
from 0.523 s to 0.031 s; ProgramRun-to-HELLO dropped from 1.129 s to 0.132 s.
These timings retain the production feedback and Manual-restoration checks.
Preload as a whole took 2.626 s because it uploads two entry programs and
verifies both cold and warm paths. That one-time preload duration is not the
per-batch overhead.

The application published a verified warm runtime and retained its connection.
Both probes used zero waypoints and disabled vacuum output; profile I/O settings
were preserved. The receipt is
`~/.local/share/pickplace-workbench/lua-uploads/qx-warm-channel-timing.json`.
No physical production cycle was run during this validation. The total cycle
saving still depends on motion time, plan length, camera processing and settling;
use the primary/secondary timing logs to measure it on a supervised cycle.


Launcher output now distinguishes:

* Camera exposure stability, capture/feedback, registration, and final feedback.
* Studio geometry/IK/feedback preflight.
* Lua prepare, Auto transition, start-to-HELLO, plan transfer, GO-to-DONE,
  DONE-to-stopped, Manual transition, and total time.

`GO-to-DONE` includes physical motion when the batch has waypoints. These are
elapsed measurements, not inserted waits. Use a zero-point preload for measuring
fixed overhead without moving the robot, then compare supervised cycles.

### Upgraded controller: verified preload on 2026-12-23

The upgraded controller reports **FR3-V1-001(V6.0) / v4.0.2 / V4.0.3-QX**.
Preload has completed on this hardware with zero waypoints, output disabled,
confirmation ignored, and Manual mode restored. This verifies upload, program
selection, socket protocol and fresh stationary completion; it is not a physical
motion or measured emergency/link-loss stopping-distance test.

Three independent integration defects were corrected:

* `FileUpload` acknowledges its request before the controller opens port 20010.
  The vendor SDK's immediate connect was refused; a connection 200 ms later
  succeeded. `lua_transfer.py` uses the same file framing/checksum, retries only
  connection refusal for up to 3 seconds, uses `sendall`, handles fragmented
  `SUCCESS` replies, closes sockets, and reports the failing stage. It never
  replays the file request, partial upload, finalization or program execution.
* `LuaUpLoadUpdate` evaluates the receiver's socket-open expression during its
  validation pass. Throwing on its non-success return rejected the import. The
  receiver now exits safely on failed open, before any plan, motion or I/O.
  A real failed connection still fails the PC's mandatory HELLO/READY/DONE
  handshake. We retain the standard SDK finalization; merely transferring a
  `RAW_` file was insufficient on this SDK path.
* `Mode(0)` can return before feedback reports Auto. Sending `ProgramRun`
  immediately could acknowledge without starting the receiver. Execution now
  confirms Auto feedback first, then sends `ProgramRun` exactly once. Manual
  restoration and fresh stopped endpoint checks remain mandatory.

Connection startup also waits for the first validated feedback sample instead
of rejecting the SDK's temporary ctypes placeholder. Upload/load failures before
program execution are reported as recoverable rejected commands, so Preview
does not unnecessarily stop/disconnect Studio. Errors after starting Lua retain
the stop path and invalidate the runtime.

Restart **both Studio and Camera Preview**, reconnect/verify the saved TCP, then
click **Preload Lua + check compatibility**. A diagnostic run in another process
cannot arm an existing Studio session. H89A's output remains disabled and its
confirmation bypass remains checked. That explicit combination permits
supervised testing without SetDO/SetToolDO/WaitDI/WaitToolDI; it does not establish
that a PCB is held. The operator must secure it. Production vacuum operation
still requires wiring commissioning and explicit output enablement.

The hardware verification receipt is
`~/.local/share/pickplace-workbench/lua-uploads/qx-402-preload-verification.json`.
It records the actual firmware, final mode/feedback, output states, and repeated
zero-point checks. Client sequencing remains available for debugging.

The existing SDK remains installed. This QX controller sends checksum-valid
1236-byte legacy state packets; the current SDK's expanded in-memory structure
is 2673 bytes and is not a drop-in wire layout for the existing receiver.
Compatibility here was tested using Studio's existing framed receiver and the
actual controller APIs, rather than replacing that structure by version number.

### Historical pre-upgrade inspection (V3.8.25-QX)

The findings below describe the earlier firmware and are superseded by the
successful upgraded-controller preload above where noted.

Read-only SDK queries returned `FR3-V1-001(V6.0) / v3.8.5.1 / V3.8.25-QX`.
The installed WebUI command generator emits **OpenSocketConnect(id)** and
**CloseSocketConnect(id)**. The online manual instead spells these
`OpenSockeConnect` and `CloseSockeConnect`; using that spelling in the receiver
was incorrect for the installed editor. The generator also confirmed
`SocketReceive(0,3000,0)` and `SocketSend(0,"HELLO",1)`. Receiver generation now
matches the installed editor. This establishes the intended API spelling, not
successful runtime execution of those functions.

A later socket-only test on the actual controller measured numeric **1** from
both `OpenSocketConnect` and `SocketSend`. `SocketReceive` returned a timestamp
string and the received string as two results. The online manual's zero-success
claim was wrong for this firmware: the first receiver connected successfully,
then failed its own `~= 0` check on line 47 before sending HELLO. The corrected
receiver is `pp_qx_f2a03877b537_r2.lua`; it requires numeric 1 for both commands.
It was uploaded as a new file, preserving the first revision. Offline tests
cover successful handshakes and rejection of 0, -1 and nil return values.
The seven-line `pp_qx_socket_diag.lua` contains only socket commands. It reports
results to the PC, not to the WebUI console. Its one-shot PC listener closes on
completion, so a second manual run needs a fresh listener.

`pp_qx_f2a03877b537.lua` was uploaded through **WebUI Import** and independently
confirmed in `GetLuaList`. The official local SDK's `LuaUpload` returned `-1`;
the WebUI upload succeeded. The generated source and upload receipt are in
`~/.local/share/pickplace-workbench/lua-uploads/`. The source contains a hard
vacuum-disable guard, in addition to the profile setting. H89A still has vacuum
output disabled and ignore-confirmation enabled. No program was run, no mode
was changed, and no vacuum command was sent. The original selected program
`/fruser/my.lua` was restored after inspecting the existing Socket example;
final SDK feedback reported program stopped. No existing program was overwritten.

The background editor on this same firmware generates `MainLuaOP(4);` for
**Stop foreground program**, and `GetSysVarValue(s_var_1)` for a shared variable.
It exposes Modbus for background communication, but not the newer manual's
background Socket panel. An unsaved empty background draft was used to inspect
these commands; it was not registered, started or set to auto-start. The stop
command alone is not a commissioned watchdog: freshness, arming, loss timeout,
stop latency and prevention of stale-session restart still require validation.
Do not replace the missing SDK protection with an untested background script.

**Upload is complete; automatic-cycle commissioning is not.** The existing
preload/execution guard remains in effect. Revision `pp_qx_f2a03877b537_r2.lua`
passed a real-controller zero-waypoint HELLO/HEADER/READY/DONE exchange on
2026-12-23, with vacuum disabled and confirmation ignored. It has not passed a
physical motion or controller-local connection-loss watchdog test. Restarting the apps
loads the corrected generator but does not by itself enable Lua cycles.

An upload-only CLI is available for controllers supporting SDK file transfer:

```bash
PYTHONPATH=fr3-cartesian .venv-camera/bin/python -m fr3_cartesian.lua_upload \
  --sdk /home/hotcat/Downloads/fr3robot/vendor/fairino/Robot.py \
  --output /home/hotcat/.local/share/pickplace-workbench/lua-uploads
```

It uses the SDK's file-transfer methods without constructing another realtime
state connection, checks that the foreground program is stopped, uses a unique
filename, and never calls ProgramLoad, ProgramRun, Mode or output setters.
On this QX build, use WebUI Import for the generated file if SDK upload returns
`-1`. Successful file transfer is explicitly recorded separately from runtime
verification. No automatic fallback runs a program after an upload failure.

### Manual WebUI run: start the PC listener first

The uploaded receiver is a TCP **client**, not a standalone pick/place recipe.
It connects to Socket0's configured PC address, `192.168.58.10:20880`. A manual
WebUI Run with no PC listener produces a socket connection error. Merely opening
Studio or Camera Preview does not open this port: the production listener is
created inside `execute()`, after the compatibility guard. On the current QX
build, that guard rejects the missing disconnect-stop API before any listener
starts. A successful file upload therefore does not make a manual run ready.

For an independent communication-only check, run this from the repository root
**before** pressing Run on that exact uploaded file in WebUI:

```bash
PYTHONPATH=fr3-cartesian .venv-camera/bin/python -u -m fr3_cartesian.lua_probe \
  --program /home/hotcat/.local/share/pickplace-workbench/lua-uploads/pp_qx_f2a03877b537_r2.lua
```

Wait for `LISTENING`, then manually run the named Lua file. The one-shot listener
waits up to five minutes and accepts only the robot IP and matching receiver
identity. It sends a plan with **zero points**, vacuum disabled, confirmation
ignored and zero dwell. Its only subsequent instruction is the empty plan's GO.
It cannot accept arbitrary waypoints or I/O settings, never calls robot RPC,
and never marks Studio production motion ready. A `PASS` message means the
HELLO/HEADER/READY/DONE exchange succeeded, not that robot motion or the watchdog
was validated. The listener closes after one success/error or the timeout;
restart the command for another attempt. Do not run a production cycle while
this diagnostic owns the port.

Observed on 2026-12-23: the user's **V3.8.25-QX** controller rejected
`SetRobotStopOnComDisc` with XML-RPC fault **-506 (method not defined)**.
The current Lua backend therefore cannot be commissioned on this build as-is.
The supported-methods requirement is retained: socket keepalive only documents
connection detection and does not establish immediate motion stopping during an
already-running batch. Obtain FAIRINO confirmation of a compatible QX firmware
or a documented controller-local watchdog equivalent before enabling this backend.

This exact pre-upload missing-method refusal now leaves Studio connected and
publishes a matching rejected command outcome. Camera Preview does not issue a
redundant stop/disconnect for that outcome. Studio publishes the preload failure in its local status, including when the camera window is reopened. The cycle UI displays the reason beside the execution-mode selector and disables all three Lua start buttons until the session/configuration is verified and the required output is configured. It does not automatically switch modes or change vacuum settings. Timeouts, unknown outcomes and faults
after execution starts retain conservative stop handling. Restart both apps to
load this fix; a previously disconnected session still needs reconnect/verification.

User-reported versions: WebUI **v3.8.5.1**, controller **V3.8.25-QX**. Public manuals
do not certify this exact QX build. The vendor SDK's `GetSDKVersion()` contains a
hard-coded robot version; it is not a firmware compatibility test. Preload uses
`GetSoftwareVersion()` and displays the actual returned versions.

In WebUI: **Teach Program → Program Editing → Socket Network Debugging**.
Create a configured Socket (ID 0–3): **TCP client**, **ASCII**, **custom protocol
framing OFF**, connecting to the PC's robot-facing LAN IPv4 address and the
configured listen port (default 20880). Use the PC's actual address, not the
example default. Permit the controller source IP through the PC firewall.

In the cycle window expand **Lua network / vacuum configuration**. Match the IP,
port and Socket ID. Set the I/O configuration before preloading. Connect Studio,
verify the saved TCP and selected base-referenced plane, enable Cartesian motion
and authorize camera-window moves. Click **Preload Lua + check compatibility**.
This explicitly:

- Enables and reads back controller `SetRobotStopOnComDisc(3, 1, 500)`; port ID 3
  is the state connection 20004. This persistent stop-on-disconnect setting is
  deliberately not disabled on exit. Unsupported/readback-failing firmware is
  rejected before the receiver is run.
- Uploads with `LuaUpload`, loads `/fruser/pickplace_<id>.lua` with `ProgramLoad`,
  and checks the loaded program identity.
- Switches to Auto, runs a **zero-point, no-I/O** probe, authenticates the TCP
  session, checks required Lua globals, and restores Manual.

The installed-controller Lua socket names are `OpenSocketConnect`,
`CloseSocketConnect`, `SocketSend`, and `SocketReceive`. If they are absent, the
probe fails. There is no guessing/fallback to older SocketOpen examples. The
probe verifies API presence and protocol exchange, **not physical MoveL trajectory
behavior or relay wiring**. Start hardware commissioning at low reviewed speeds.
The QX receiver was uploaded as recorded above. Subsequent physical-controller
execution was limited to a socket-only diagnostic and the zero-waypoint receiver
probe; no robot motion or vacuum output was commanded.

Motion batches have a bounded point count, single-use nonce and GO, source-IP and
session-token checks, and no automatic replay/reconnection. Camera sends an owned
command heartbeat; loss for 2 seconds makes Studio request ProgramStop and
StopMotion through an independent connection. Controller state-link loss stopping
must also be verified, since a controller Lua program can outlive the host.
No application stop mechanism replaces the robot's physical safety system.

## Your control box and proposed terminals

The supplied label reads **FRC100-AC-2000-AL4**, input **176–264 VAC**, identifying
narrow-voltage AC. The manual specifies **NPN inputs and outputs** for this
category. Its numbered compact I/O layout matches the supplied label.

![Annotated official compact-controller layout](assets/fr3-vacuum-wiring-npn.png)

Printable drawing: [PDF](assets/fr3-vacuum-wiring-npn.pdf).

These are positions in the **lower numbered I/O bank** on the label, not the
upper supply/safety/communications bank:

| Function | Terminal location | App setting |
| --- | --- | --- |
| Vacuum relay coil negative | Column 1, upper terminal **DO0** | Output bank Control box, channel 0 |
| Vacuum sensor signal | Column 1, lower terminal **DI0** | Input bank Control box, channel 0 |
| I/O positive supply | Column 5, upper **E-24V** | 24 V DC relay/sensor supply |
| I/O return | Column 5, lower **E-0V** | Sensor 0 V/common |

For a 24 V DC NPN interface, connect relay A1/+ to E-24V and A2/- to DO0. Use an
appropriately suppressed relay; a plain DC coil's flyback diode cathode goes to
A1/+ and anode to A2/-. Relay contacts switch a separately fused valve supply
with suitable voltage/current ratings and valve suppression. Do not drive an
unknown coil directly from DO0. For a three-wire **NPN** vacuum sensor: supply to
E-24V/E-0V and switching output to DI0. Brown/blue/black are conventions only;
the sensor's model-specific pinout, voltage, NO/NC state and output type remain
unconfirmed. A PNP sensor requires a suitable interface, not this NPN wiring.

FAIRINO Table 3.5-3 gives model/supply/channel-dependent load limits. For DC/AC
narrow-voltage boxes it lists channel groups 1–4 / 5–8 / 9–16 as respectively
300/190/90 mA on internal power, or 400/250/125 mA on external power. Confirm the
applicable hardware/channel grouping with the supplier before selecting a load;
the older generic 1 A I/O table is not sufficient. Preserve existing supply links
unless the engineer intentionally changes to an external I/O supply per the
manual. Do not connect separate powered supplies together blindly.

`SetDO(0, 1, 0, 0)` uses a **logical** output value; it does not necessarily mean
24 V at DO0. WebUI's general-output/input valid-state settings affect polarity.
Verify idle/energized relay behavior and the DI indicator with vacuum absent and
present, then choose the app's ON and held values accordingly. Defaults are
logical 1, but outputs remain **disabled** until explicitly configured.

**Ignore vacuum confirmation input** skips WaitDI/WaitToolDI only. It does not
skip vacuum output, create a dwell, or prove retention. With it unchecked, timeout
stops the Lua program; it never silently continues. Only the separate Full cycle action programs vacuum release at the seated
endpoint. The app does not change controller reset-on-stop/power-on I/O behavior. The
engineer must verify retention during normal stop, fault, emergency stop and
power loss. Power off before wiring; leave safety terminals/jumpers untouched.

## References

- [FAIRINO installation manual: I/O electrical types, pin layouts and ratings](https://fairino-doc-en.readthedocs.io/latest/CobotsManual/installation.html)
  Figures 3.3-2, 3.3-6, 3.5-3; Table 3.5-3.
- [Socket configuration and Lua APIs](https://fairino-doc-en.readthedocs.io/latest/CobotsManual/coding.html#socket-communication-interface-function)
- [Python WebAPP program upload/load/run](https://fairino-doc-en.readthedocs.io/latest/SDKManual/PythonRobotWebAPPProgramUse.html)
- [Python communication-disconnection stop configuration](https://fairino-doc-en.readthedocs.io/latest/SDKManual/PythonRobotOthers.html)
- Local *FRLua programming script user manual*, printed pages 37–38 (WaitDI),
  45–47 (MoveL), 77–78 (SetDO/SetToolDO). Generated MoveL uses its documented
  33-argument signature, no welding/external-axis/offset options.

### Endpoint rejection and axis-6 warning investigation (23 December)

The 12:41 and 12:44 cycles failed the carrying batch's endpoint check **before**
secondary image capture. Preview then reported a session/TCP/plane change because
Studio disconnected without publishing the matching command failure. The WebUI
showed axis-6 maximum-speed and port-20004 disconnection warnings. A later
read-only RPC measurement placed the TCP within 0.004 mm / 0.001 degree of the
saved placement checkpoint, with current RPC error codes zero. This establishes
arrival at the time of inspection, not the alarm sequence during the failed run.

The earlier Lua completion code immediately rejected the first stopped packet
outside tolerance, even when that packet preceded DONE. Removing socket-close
latency exposed this race. Completion now requires a packet received after DONE,
a stopped robot and stopped program, and the same 0.10 mm / 0.15 degree endpoint
limits. It returns as soon as these conditions hold; the three-second deadline
is a failure bound, not a dwell. Controller safety/fault checks still abort
immediately. No waypoint is retried and no tolerance or speed limit is raised.

Studio now publishes a matching `failed` outcome before clearing connection and
TCP readiness; Preview reports that error before testing readiness fields that
shutdown clears. The command no longer stays pending after failure/stop.
Launcher diagnostics include planned TCP/joint poses and speed/blend settings,
sampled peak joint speeds, and the last feedback packet **before** abort.
Sampled peaks are not a controller-rate speed trace and can miss short peaks.
These records distinguish a route fault from an application rejection followed
by shutdown. Closing the SDK worker also closes port 20004, which has a configured
controller-side disconnect stop; its warning can therefore be consequential.
The axis-6 warning is not dismissed or proven to be a firmware bug. Its cause
requires time-correlated controller telemetry from a supervised run. No motion
or output command was issued during this investigation; profile speeds, vacuum
settings and controller limits were preserved.


### 25 December: J6 alarm on approach to the placement checkpoint

Read-only RPC inspection of this controller returned configured J6 soft limits
**−175° / +175°**. The reported 114.159° position has 60.841° of positive margin;
this is not evidence of an angular-position-limit event. The user reports
`轴6关节空间内指令速度超限` (axis 6 commanded joint-space speed exceeded).
The 01:12:08, 01:14:21, 01:20:49 and 01:26:44 Studio logs record controller
fault `(1, 28)` before application shutdown. No independent code-to-alarm table
was used to interpret that pair; the axis/speed wording comes from the WebUI.
The later application disconnect is therefore not evidence that a camera or
RPC delay initiated these controller faults.

The fixed route inspected before the later waypoint reteaching, at 60% MoveL speed, had J6 solutions
128.573°, 120.476°, 113.151°, and 117.172° (placement checkpoint). A read-only
21-point IK sampling of each straight segment with shortest-orientation
interpolation found no branch jump: J5 remains approximately 90.013–90.019°.
This does not indicate the usual J5≈0°/180° wrist singularity. It does **not**
validate the controller's blended path or its dynamic speed/acceleration plan.
J6 reverses direction at the last blended waypoint. The remaining segment is
38.210 mm with 3.827° TCP orientation change. RX crosses +179.994° to −179.989°;
that numerical seam is not a physical 360° rotation. Sampling correct rotation
interpolation produced a continuous J6 path, but does not establish what the
controller's blending implementation did during a fault.

J6 is the final wrist axis, not an independent base/workpiece TCP yaw actuator.
Even on the preceding 60.155 mm segment with only 0.0056° TCP orientation
change, J6 changes −7.325° to compensate for arm/base motion. MoveL's percentage
controls Cartesian motion, not a per-joint percentage cap. The generated Lua
currently uses the manual's percentage mode and acceleration override `oacc=100`;
changing the speed slider does not independently lower that override. No
speed, acceleration, blend, pose, firmware or joint-limit setting was changed
as part of this diagnosis. The exact cause of the instantaneous commanded-speed
peak remains unproven; blending/orientation handling needs controller evidence.

Persistent production previously omitted the older batch path's detailed speed
logging. It now logs each resolved TCP/joint target, joint deltas, geometric
orientation change, blend radius, and segment distance before GO. The existing
host feedback monitor retains the last twelve distinct packets and per-phase
peak **actual** joint speeds, and dumps them before abort commands. It uses
already received feedback, makes no extra RPC calls, adds no motion waits, and
never retries motion. These are host-sampled actual speeds; a controller's
commanded-speed spike can be shorter than the sampling interval and absent in
these records. Restart Studio to load this diagnostic change. A further
supervised test should start at reduced speed; exact-stop versus blend and
constant-orientation comparisons should be reviewed separately, not silently
substituted in the production route.

### 25 December follow-up: first carrying corner and orientation blend guard

The newly taught route and detailed traces narrow the location down: the
01:46:21 and 01:51:02 faults occurred at TCP positions approximately
`[321.633,311.116,174.893]` and `[321.779,311.281,174.883]` mm, respectively,
at the **first carrying blend**, before the placement checkpoint. Controller
errors `(1,28)` were already present before application abort. Both runs were
leaving a 7.65–10.13° orientation-changing segment for a nearly constant
orientation segment. J6 reversed direction there: in the latter run its planned
deltas were +4.858° then −4.754°. J5 remained near 90°, and the new route had no
RX ±180° target seam. The sampled peak actual J6 speeds were 21.45°/s and
16.12°/s; approximately 100 ms host sampling cannot exclude a brief commanded
speed spike. These observations implicate the blend but do not establish a
controller firmware defect or a complete dynamics diagnosis.

Lua preflight now applies a conservative compatibility policy: at a requested
blended corner, if **either adjacent segment** changes physical TCP orientation
by more than 0.15°, that corner becomes an exact stop (`blend=-1`). The 0.15°
threshold uses the existing endpoint angular tolerance to ignore small teaching
noise; it is not a calculated joint-speed bound. Rotation matrices handle Euler
wrapping correctly. Translation-only corners retain their distance-clamped
blend. Existing exact stops, taught poses, speeds and vacuum actions are retained.
On the newly taught route, the first and third carrying corners become exact
stops and the middle corner remains blended. Expect brief deliberate stops at
the affected corners; this workaround sacrifices some continuity to isolate the
observed failure. It does not guarantee that every unblended MoveL is dynamically
feasible, and translation-only blends can still require wrist compensation.

The same policy applies to batch and resident Lua preflight. Preloading cannot
override an orientation-based exact stop, and each phase checks the actual
image-dependent incoming pose again. A cached route entry may be reduced to an
exact stop over the existing `C|index|blend` protocol. Launcher logs identify
each change with `Lua blend guard: point ... uses exact stop` and the two segment
angles. No additional RPC, delay, automatic retry, or controller-limit change
is introduced. The client sequencing debug path is unchanged.

Restart Studio and Camera Preview, reconnect/verify TCP, then preload the Lua
program again before a supervised reduced-speed test. Offline regressions replay
the failing taught poses, check Euler wrapping and unchanged I/O actions, and
execute the generated Lua with mocked MoveL to verify that a cached blend really
becomes `-1`. No hardware motion or vacuum output was commanded while developing
this workaround; hardware success remains to be verified.


### Explicit full-cycle placement action

Newly uploaded receivers publish `vacuum_release=true`. Point action 3 means
release **after** its blocking exact-stop MoveL, using the inverse configured
vacuum ON level on the same control-box/tool output. Host preflight and Lua both
reject release with output disabled or a blended contact point. The next
vertical retract uses action 0, so vacuum-held DI is not checked after release.
Normal pickup action 1 and held-check action 2 are unchanged. Both batch and
resident implementations support action 3, but the camera Full cycle UI uses
the resident program and rejects old preloads before beginning pickup. No
release is added to the old 1+2 action or to abort/Manual cleanup.

### Recoverable vision planning refusals

The resident phase API distinguishes stopped TCP drift **before BATCH/GO** from
an accepted or uncertain motion failure. It publishes a `rejected` outcome with
`rejection_code=production_plan_stale` and the matching command ID only after
rechecking stationary, safe feedback. The production owner, phase counter and
idle state remain unchanged; Studio retains Cartesian authorization. Both the
initial expected-pose check and the post-IK pose check use this path.

The profile's `planning_position_tolerance_mm` (default 0.10) and
`planning_angle_tolerance_deg` (default 0.15) control this check in both Preview
and the Studio worker. Each is finite and bounded to 0.05–0.50; preload pins the
reviewed settings. Both worker checks compare to the **original image/planning
pose**, so drift before and during IK cannot each consume a separate allowance.
Orientation difference uses rotation matrices and a physical angle, including
Euler wraparound. Logs report measured drift and configured limits at each
check. These fields do not change acquisition-stationarity, endpoint, travel,
speed, collision or controller-safety checks.

Camera Preview permits one secondary-vision retry only for that typed refusal
or its equivalent local pre-dispatch pose check. The whole capture and planning
operation runs again. Identity, permissions, image-stationarity checks, correction
bounds and endpoint tolerances still apply. Text resembling the error does not
authorize a retry, and neither a failed GO nor a timeout is replayed.

Primary vision errors, an exhausted secondary retry, or failed retry acquisition
at an owned safe idle boundary use the existing END/ENDED handshake and verified
Manual transition. Session, tool, plane, fresh stopped feedback and removal of
production ownership must all match before reporting recovery. Vacuum is left
unchanged and no later placement/release phase runs. If any of those checks fail,
the normal STOP fallback remains. Offline tests cover fresh-target recomputation,
retry exhaustion, primary detection failure, refusal metadata, failed/uncertain
dispatch, identity changes and failed Manual confirmation; no hardware motion or
vacuum output is used by these tests.
