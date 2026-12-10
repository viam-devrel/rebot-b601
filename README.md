# rebot-b601

A [Viam](https://www.viam.com) module for the [Seeed Studio reBot Arm B601](https://github.com/Seeed-Projects/reBot-DevArm), a 6 DoF robotic arm plus a parallel gripper, using Seeed's [motorbridge](https://motorbridge.seeedstudio.com) SDK. It drives both variants: the **B601-DM** (Damiao motors behind a USB-CAN serial bridge, the default) and the **B601-RS** (RobStride motors on plain CAN, `variant: "rs"`).

## Models

| Model | API | Description |
|---|---|---|
| `devrel:rebot-b601:arm` | `rdk:component:arm` | The 6 arm joints (CAN IDs `0x01`–`0x06`) |
| `devrel:rebot-b601:gripper` | `rdk:component:gripper` | The parallel gripper (CAN ID `0x07`) |

On the DM arm both components share one serial connection; the module multiplexes them onto the same bus.

## Prerequisites

- **B601-DM:** the arm's USB-CAN board plugged into the machine. It enumerates as an `HDSC CDC Device`
  (USB `2e88:4603`) and is found by that identity, never by guessing a `/dev/ttyACM*` number.
- **B601-DM:** serial-port access for the viam-server user: `sudo usermod -aG dialout $USER` (then re-login),
  or a udev rule.
- The arm **zeroed** (see Calibration below). Joint angles are relative to the motors' stored zero position.
- Python 3.10–3.13 on the machine; `run.sh` bootstraps a virtualenv on first start. It uses `uv` when
  installed; otherwise it downloads `uv` into the module's own `.uv/` folder (needs `curl` or `wget` and
  internet access, as installing the Python packages already does). If that fails it falls back to
  `python3 -m venv`, which on Debian/Ubuntu needs the `python3.X-venv` package.
- **B601-RS:** plain CAN at 1 Mbps instead of serial. `port` is the CAN channel and is required; `baud` is
  ignored and `can_timeout_ms` is rejected. Bringing the interface up: see B601-RS below.

## Example configuration

```json
{
  "components": [
    {
      "name": "arm",
      "model": "devrel:rebot-b601:arm",
      "type": "arm",
      "attributes": {
        "port": "/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00",
        "speed_deg_s": 60,
        "motion": "builtin"
      },
      "frame": { "parent": "world" }
    },
    {
      "name": "gripper",
      "model": "devrel:rebot-b601:gripper",
      "type": "gripper",
      "attributes": { "arm": "arm" },
      "frame": { "parent": "arm" }
    }
  ]
}
```

The arm's model ends at the tool mount, `link6`, where a tool bolts on. The gripper's model starts
there and carries the offset to the gripper body itself, so the gripper's frame config stays parent
`arm` with zero translation. The gripper component supplies the gripper body and finger geometry.

B601-RS arm on a CAN interface:

```json
{ "name": "arm", "model": "devrel:rebot-b601:arm", "type": "arm",
  "attributes": { "variant": "rs", "port": "can0", "control_mode": "mit" } }
```

### B601-RS

The RS arm is six RobStride motors on plain CAN at 1 Mbps (rs-06 for joints 1–3, rs-00 for joints 4–6),
addressed by the module as host id `0xFD`. Seeed run the RS arm in MIT mode, and on the bench `pos_vel` with the motors' stored gains stopped about 3° short of its targets ("move timed out" warnings). On RS each `pos_vel` setpoint
costs two parameter writes per joint, so `control_mode: "mit"` is usually the better default although
`pos_vel` remains the module's.

On Linux a CANable/candleLight adapter shows up as SocketCAN: bring it up with
`sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up`, then set `"port": "can0"`.
On macOS a PEAK PCAN-USB goes through motorbridge's PCAN backend, which dlopens the MacCAN PCBUSB runtime by
bare name; install it so `libPCBUSB.dylib` sits in `/usr/local/lib` (`run.sh` exports `DYLD_LIBRARY_PATH`
pointing there) and set `"port": "can0"` or `"PCAN_USBBUS1"`. macOS strips `DYLD_LIBRARY_PATH` when it execs
a SIP-protected binary, so the venv must come from `uv` (which `run.sh` prefers) or another non-system
Python; one built from `/usr/bin/python3` drops the export and motorbridge reports `load PCBUSB failed`.

Joint positions still work when the motors send no status frames (they are read as parameters), including
with torque off, when stopped RobStride motors stop streaming and would otherwise report a frozen frame; the health
report then shows `position_only: true` and the arm moves without fault, temperature or torque checks (see
Safety and Troubleshooting).

The module serves the RS arm's own kinematic model: a bundled RS URDF, RS collision boxes and decimated
meshes, and per-link GLB visuals. `get_end_position`, `get_kinematics`, `get_geometries`, `Get3DModels`
and motion-service `move_to_position` all describe the RS arm. The RS URDF comes from Seeed's
[`reBotArm_control_py`](https://github.com/Seeed-Projects/reBotArm_control_py) repository,
`urdf/RS/urdf/ReBot_Arm_RS.urdf` at commit `76512eab38ba54f11830e7cdfcba68e11629f902`, with Seeed's
`gripper_end`/`j_gripper_end` renamed `end_link`/`end_joint` so the mount plate is named as on DM. Both
mount plates sit ahead of the hardware: DM's at the finger plane, 155 mm from link6; RS's 166 mm from
link6, about 73 mm past the front of the RS gripper body. The served chain stops short of them, at the
tool mount, so at zero the RS arm reports x 135.5, z 217.7 mm. The RS arm rests in the same folded posture as DM, with positive joint 2/3 angles where DM
uses negative.

Not on RS yet: manual mode is damping only until gravity
compensation is checked on the bench: the RS mass model exists but is unverified, so `gravity_scale` is
forced to 0 and `{"gravity_torques": true}` reports the model's numbers with an "unverified" note rather
than applying them.

Licence: the upstream `reBotArm_control_py` repository ships no LICENSE file and no SPDX headers at the
pinned commit. `src/rebot_b601/assets/rs/ATTRIBUTION.md` redistributes the RS assets under
CERN-OHL-W-2.0 (hardware) / Apache-2.0 (code), assumed by analogy with the sibling `reBot-DevArm` package
that is licensed that way and is the DM source. Confirm this with Seeed before a registry release.

### Arm attributes

| Attribute | Type | Default | Description |
|---|---|---|---|
| `variant` | string | `"dm"` | `"dm"` for the B601-DM (Damiao motors, USB serial bridge) or `"rs"` for the B601-RS (RobStride motors, CAN). `"rs"` requires `port` |
| `port` | string | auto-detected | Serial device of the USB-CAN bridge (dm), or the CAN channel such as `can0` or `PCAN_USBBUS1` (rs) |
| `baud` | int | `921600` | Serial baud rate (dm; ignored on rs) |
| `control_mode` | string | `"pos_vel"` | `"pos_vel"` (velocity-capped position) or `"mit"` (impedance) |
| `speed_deg_s` | number or [6] | `60` | Max joint speed, deg/s (clamped to 1–180) |
| `acceleration_deg_s2` | number or [6] | `200` | Max joint acceleration, deg/s² (clamped to 1–1000) |
| `move_hz` | number | `50` | Setpoint streaming rate for interpolated moves |
| `mit_kp` / `mit_kd` | number or [6] | Seeed defaults, per variant | MIT-mode gains |
| `joint_limits_deg` | [6][2] | conservative defaults, per variant | Soft limits. Targets outside them are **rejected**. The RS URDF mirrors DM on joints 2 and 3, which span 0–180° there (folding reads positive); the RS default lower edge is -5° because an arm whose zero is a degree off rests slightly negative |
| `clip_targets` | bool | `false` | Clip out-of-limit targets (with a warning) instead of rejecting them |
| `bad_joints` | [int] | `[]` | Joint indices (0–5) to hold at their current position; excluded from targets and limit checks |
| `tolerance_deg` | number | `2.0` | Settle tolerance for blocking moves |
| `motion` | string | unset | Name of a motion service (usually `"builtin"`) used by `move_to_position` |
| `collision_geometry` | string | `"hulls"` | Collision bodies in the served URDF: `"hulls"` (low-poly hulls that enclose the vendor meshes), `"primitives"` (one box per link: the cheapest check), `"meshes"` (decimated vendor STLs, accurate but slow to plan with), or `"none"`. One box cannot follow link3's fork, so `"primitives"` reports link3 touching link5 in most poses and the planner refuses moves that are fine; `"hulls"` plans as fast without those false collisions |
| `torque_limit_nm` | number or [6] | unset | Software collision stop: abort and hold when a joint's measured torque exceeds this for `torque_trip_polls` consecutive polls. Works on RS: a holding joint reports 1–2 Nm; torque reads 0 only while the motor is unpowered or known by position alone |
| `torque_trip_polls` | int | `3` | Consecutive over-limit polls (at 10 Hz) that count as a collision |
| `temperature_warn_c` | number | `60` | Log a warning when a motor is at or above this temperature |
| `temperature_limit_c` | number | `80` | Refuse and abort moves when a motor is at or above this temperature |
| `can_timeout_ms` | int | unset | Program the Damiao CAN watchdog so a motor disables itself if commands stop arriving (dm; rejected on rs) |
| `reconnect` | bool | `true` | Reopen the bus (serial bridge or CAN channel) and restore motor state after a link failure |
| `enable_on_start` | bool | `true` | Enable torque when the component starts |
| `disable_torque_on_close` | bool | `false` | Let the arm go limp when the component closes (it will slump under gravity!) |
| `manual_mode_kp` / `manual_mode_kd` | number | `0` / `0.5` | MIT gains used in manual mode |
| `gravity_scale` | number | `1.0` | Scale of the gravity-compensation feed-forward in manual mode (`0` disables it). Ignored on RS: forced to 0 until the RS mass model is verified on the bench |
| `payload_kg` | number | `0` | Extra mass at the end link for gravity compensation |
| `gravity_vector` | [3] | `[0, 0, -9.81]` | Gravity in the arm's base frame, for non-upright mounts |

The arm's model carries no tool geometry: a tool with no gripper component of its own is described by a
`geometry` in the arm's frame config.

### Gripper attributes

| Attribute | Type | Default | Description |
|---|---|---|---|
| `variant` | string | the arm's, else `"dm"` | `"dm"` for the B601-DM (Damiao, USB serial bridge) or `"rs"` for the B601-RS (RobStride, CAN). Taken from the arm when `arm` names a B601 arm in this module. Must match the arm's: opening a port for the other vendor's motors is refused |
| `arm` | string | unset | Name of the arm component. Declares the dependency, and inherits `variant`, `port` and `baud` from that arm when it runs in this module (as it does when both are configured from this module), so `{"arm": "arm"}` is a complete gripper config |
| `port`, `baud` | | the arm's | dm: auto-detected if neither set nor inherited. rs: the CAN channel, required only when `arm` is unset or names an arm outside this module |
| `open_position_deg` | number | dm `-270`; rs `340` | Motor angle when fully open. The RS default is bench-measured by jogging the jaw from closed to its hard stop, and is **only correct if the motor was zeroed with the jaws closed** (the procedure below). The value in use is logged at configure. Re-measure it (see below) if your zero is elsewhere. Rejected if it does not differ from `closed_position_deg`, or differs by more than 1440° |
| `closed_position_deg` | number | `0` | Motor angle when fully closed |
| `speed_deg_s` | number | dm `900`; rs `286.5` (5 rad/s, the vendor's limit) | Gripper motor speed, deg/s. dm sends it in the `FORCE_POS` frame; rs *paces the move with it* (see below), so on rs it is the spacing of the streamed setpoints rather than anything the motor is told. Clamped, with a warning, both here and in `set_speed`: dm 10–3000 (a fast leadscrew), rs 10–573 (10 rad/s, twice the vendor's reference `vlim`; 3000 deg/s is 52 rad/s, an order of magnitude past anything an rs-00 does, so it capped nothing) |
| `torque_ratio` | number | `0.07` | Max grip force, `(0, 1]`, as a fraction of the motor's rated torque in `FORCE_POS`. dm only; accepted on rs but ignored, with a warning pointing at `grip_current_a` |
| `grip_current_a` | number | `1.0` | rs only. Absolute grip current cap in amps, written to the motor's `limit_cur`. **1.0 A is bench-validated on a B601-RS** against the motor's 16 A factory limit (1, 4, 5, 10 and 16 A were tried): at 1.0 A the jaw closes on a cardboard box and holds it without crushing it. The configure log still reports the motor's own limit (`limit_cur was X A`) so it can be retuned from evidence |
| `holding_threshold_deg` | number | `15` | Stall distance from fully closed that counts as "holding something". dm only |
| `stall_polls` | int | `4` | Consecutive polls (at 20 Hz) that count as a stall: dm near-zero velocity, rs a position change under 0.5° *and* the streamed setpoints having run more than one tick's travel ahead of the jaw |
| `move_timeout_s` | number | `6` | Give up waiting for a grab/open after this long. On rs it is slack past the planned duration of the move, not the whole budget: at 10 deg/s a full-travel move legitimately takes half a minute |
| `collision_geometry` | string | `"hulls"` | `"none"` serves no collision bodies; any other value serves boxes covering each finger's full travel (the model has no moving joint for a mesh to follow) |
| `reconnect` | bool | `true` | As for the arm |

On the **B601-RS** the gripper is the same motor address, `0x07`, but a RobStride rs-00. RobStride has
no force-limited position mode, so the module runs it in profile position (`POS_VEL`) instead of DM's
`FORCE_POS`. `Mode.POS_VEL` on a RobStride *is* the native mode 2, PP, so moves are sent with the
dedicated `robstride_send_pos_vel_pp(pos, vel_max, acc_set)` frame rather than the generic
`send_pos_vel(pos, vlim)`.

**The module paces the move; the motor does not.** RS moves are not one far-away target for the
firmware to plan. The gripper interpolates the move with the same `trajectory.plan` the arm uses and
streams the result one setpoint per tick at 20 Hz, reading the jaw's position between ticks — exactly
the loop in `arm.py`, for the one joint a jaw has. `speed_deg_s` is therefore the *spacing of the
setpoints*, which works whatever the motor's internal profile generator does.

It has to be, because nothing RobStride offers moved the jaw any slower: on the bench (2026-09-19)
`speed_deg_s` at 10, 60, 100 and 200 deg/s looked identical through the generic frame's velocity
field, through the `limit_spd` parameter (`0x7017`) and through the PP frame's per-command `vel_max`.
Handed a distant target, the motor plans the move itself at a rate of its own choosing. The arm never
had this problem on the same motor family, for exactly this reason: it never asks the motor to plan.

`vel_max` is still sent, as a per-hop ceiling at twice the paced speed, so the motor can always reach
the next setpoint within a tick whether or not it honours the field; `acc_set` is `vel_max / 0.1 s`.
Neither is an attribute, and `limit_spd` is no longer written at all: it never did anything
observable, and a speed cap written at exactly the paced speed would only rob the jaw of the headroom
it needs to keep up with its setpoints.

A stall is now the setpoints running away from the jaw — the commanded point more than one tick's
travel ahead of the measured one, with the measured one not changing, for `stall_polls` ticks. The
commanded half is what "the position stopped changing" alone could never supply: it is what tells a
stalled jaw from a slow one. On a stall the stream stops and the jaw is commanded to hold at the
position it actually reached.

The grip force limit is a motor parameter, which no command frame carries, so the module writes it at
configure:

| Parameter | RID | Set from |
|---|---|---|
| `limit_cur` | `0x7018` | `grip_current_a`, in amps, written as an absolute value |

`limit_cur` caps the squeeze, so the jaws stall against a semi-stiff object instead of crushing it and
driving on until the motor faults. It is written as an absolute current and is never derived from what
the motor already holds: `limit_cur` lives in motor RAM and survives a resource restart, so a cap
computed from a read-back would be recomputed from the module's own previous cap and ratchet down on
every restart until the jaw could not close at all. DM's `torque_ratio` is a fraction of rated torque
in a mode RobStride does not have; it is a different knob, not the same one in other units, which is
why RS has its own attribute.

`limit_cur` is read back after the write and logged, with a warning if the read-back disagrees, because
its RID is inferred. The module also reads the value before writing, but only to report: the "was"
value is informational and the read-back is a check. `0x7018` itself is inferred from the standard
RobStride parameter table (Seeed's stack confirms its neighbours `0x7017` and `0x701E`-`0x7020`, and
this module already uses `0x7019`), so if the read-back does not match what was written, that is logged
as a warning saying grip force is **not** capped — the signal that the RID is wrong. A parameter the
firmware does not have is logged the same way and does not stop the gripper building.

Once a move ends short of its target the module re-commands the angle the jaws actually reached, so a
stalled jaw holds rather than grinds — unless the jaw was never seen to move at all, in which case the
reading is the suspect part and re-commanding it would turn a bad read into a physical reversal, so
the setpoints simply stop and the module says so in a warning.

Set `arm` and the gripper shares that arm's CAN channel; set `port` only for a gripper without a B601 arm
in this module. `open_position_deg` defaults to `340`, measured on the bench by jogging the jaw from
closed to its hard stop. That default holds **only if motor `0x07` was zeroed with the jaws closed**
(`{"set_zero_position": true}` with the jaws shut); a zero set anywhere else makes it wrong, and a wrong
value misreports finger travel rather than failing, so the value in use is logged at every configure:

```
gripper open_position_deg is 340.0 deg (bench-measured default), closed 0.0: correct only if motor 0x07 was zeroed with the jaws closed
```

Re-measure it with

```
tests/smoke_hardware.py --variant rs --port can0 --gripper
```

which jogs motor `0x07` by a signed step you type, unclamped, until the jaws reach their own hard stop —
that reading is `open_position_deg`. Consequences of the missing force signal: `set_force`, `get_force`
and `grab_with_force` (and their `torque` aliases) are refused with an explanation (grip force is set by
the `grip_current_a` attribute at configure and cannot be changed live), and `grab` always returns `False`,
because deciding that the jaws are holding something needs a force signal RS does not provide. Moves
still settle: RS status velocity is not a measurement (a resting motor reads -0.15 rad/s), so settling is
judged by the position not changing rather than by velocity.

If the gripper does jam hard enough to latch a fault — a HALL encoder fault is the one seen on the
bench — every move is refused with `gripper (0x07) reports HALL encoder fault; fix the cause, then send
{"clear_errors": true} to this gripper`, and `{"status": true}` carries the same hint. Clear the jam,
then send that DoCommand **to the gripper component** (not the arm); it clears the fault and
reconfigures the motor. Nothing clears it automatically: a latched fault means something physical
needs attention first.

```json
{"clear_errors": true}
```

At configure the module also reads the jaw position before enabling the motor and immediately commands
it, so a restart holds where the jaws are. Without it a RobStride in profile position resumes whatever
setpoint it last held and the jaw lurches.

## Motion

- `move_to_joint_positions` and `move_through_joint_positions` take **degrees**. The module plans a
  piecewise-linear joint-space path with a trapezoidal velocity profile bounded by `speed_deg_s` and
  `acceleration_deg_s2`, streams setpoints at `move_hz`, and blocks until the arm settles.
- Per-call overrides: the request's `MoveOptions` (`max_vel_degs_per_sec`, `max_acc_degs_per_sec2`,
  or the per-joint lists), or `extra` keys `speed_d`/`speed_r`, `acceleration_d`/`acceleration_r`,
  `move_hz`, `direct` (send the final target only), `interpolate: false`, `waitAtEnd: false`.
- `move_to_position` is delegated to the motion service named by `motion`; without it the call
  fails with an explanation. The motion service plans against the URDF and collision geometry
  from `get_kinematics` and executes through `MoveThroughJointPositions`, which this module serves
  even though the Python SDK's stock arm servicer does not.
- Streamed trajectories (`MoveThroughJointPositionsStreamed`) are paced by each point's timestamp.
- `stop()` cancels any in-flight move within one setpoint tick and holds the current position.
- A new move cancels a running one. `is_moving` is true while a move or stream is in flight. On the DM arm it
  also reports motion the module did not command (a joint moving faster than 0.05 rad/s); on RS the
  status-frame velocity is not a measurement (a motor at rest reported -0.15 rad/s on the bench), so
  `is_moving` reflects only this module's own moves.

## Safety and diagnostics

- Before every move the module reads all six motors. A transient fault (communication loss) is
  cleared automatically; a hard fault (over-current, over-/under-voltage, over-temperature,
  overload on DM; undervoltage, over-current, over-temperature, magnetic or HALL encoder fault,
  not calibrated on RS) rejects the move with the decoded reason. Fix the cause, then send
  `{"clear_errors": true}`. An RS arm that sends no status frames has nothing to check and moves
  anyway (see B601-RS).
- During a move it samples torque, status, and temperature at 10 Hz. A `torque_limit_nm` trip, a
  fault, or an over-temperature reading aborts the move and holds position.
- If the bus (serial bridge or CAN channel) disappears mid-session, the module reopens it (with
  backoff), re-enables the motors, and restores their control mode. Set `reconnect: false` to fail
  fast instead.
- On startup the arm enables torque and holds its current position; it does not move until commanded.
- Default speeds are gentle (60 deg/s). Keep the workspace clear the first time you command a move.

## DoCommand reference

Arm:

| Command | Effect |
|---|---|
| `{"status": true}` (also `get_state`, `health`) | Per-joint decoded status, position, velocity, torque, temperatures, plus manual-mode and torque flags |
| `{"raw_state": true}` | The same per-joint dict as the health report (position, velocity, torque, temperatures, `can_id`, `status_code`, `fault`, `position_only`) |
| `{"load": true}` | Per-joint torque (Nm) |
| `{"set_speed": 45}` / `{"set_acceleration": 300}` | Change the default speed / acceleration (number or list of 6) |
| `{"get_speed": true}` / `{"get_acceleration": true}` | Read them back |
| `{"torque": "disable"}` | Go limp so you can move the arm by hand (`"enable"` to re-stiffen) |
| `{"clear_errors": true}` (also `clear_error`) | Clear latched motor faults and re-enable |
| `{"set_zero_position": true}` | Store the current pose as zero (see Calibration) |
| `{"manual_mode": "enter"}` / `"exit"` (also `enter_manual_mode` / `exit_manual_mode`) | Teaching mode: MIT mode with damping and gravity compensation; servos stay on. **Experimental**, see below |
| `{"gravity_torques": true}` | The feed-forward torques manual mode would apply at the current pose. On DM, the list of scaled, clamped torques; on RS, `{"torques_nm": [...], "note": ...}` with the model's six unscaled torques, since nothing is applied until the bench check passes |

Each joint dict from `get_state` / `health` / `raw_state` carries `position_only`: true means the joint was read
through its `mechPos` parameter rather than a status frame, so its velocity, torque, temperature and fault are
unknown. `{"load": true}` returns null for such a joint.

Gripper:

| Command | Effect |
|---|---|
| `{"get": true}` | Motor degrees and open fraction (0 closed, 1 open). Deprecated: use `get_percent_open` |
| `{"set": -135}` / `{"set": {"fraction": 0.5}}` | Move to a motor angle or an open fraction and wait for stall/arrival. The `fraction` form is deprecated: use `set_percent_open` |
| `{"set_pct": 50}` | Open to a percentage, 0 (closed) to 100 (open), clamped. dm sends the move and returns without waiting, so a teleop leader's grip can drive it continuously; rs runs the streamed move. See below |
| `{"set_speed": 500}` / `{"get_speed": true}` | Gripper speed, deg/s |
| `{"set_force": 0.2}` / `{"get_force": true}` | Grip force ratio `(0, 1]` (also `set_torque`/`get_torque`). dm only; refused on rs |
| `{"grab_with_force": {"position": 0, "speed": 800, "force": 0.5}}` | One-shot grab with explicit target, speed, and force; `fraction` may replace `position`. dm only; refused on rs |
| `{"status": true}` (also `raw_state`, `health`) | Decoded status, position, temperatures, open fraction, holding flag |
| `{"torque": "disable"}` / `{"clear_errors": true}` / `{"set_zero_position": true}` | As for the arm |

The gripper also implements the API's `set_percent_open` (0.0 closed to 1.0 open; waits like `set`),
`get_percent_open` and `get_properties` (`percent_open_supported: true`). `get` and `set` with a
`fraction` still work, but log a one-time deprecation warning pointing at them.

To follow a leader's grip with `viam:teleop:leader-follower` (or `clutch`), use its `command` mode
so the jaw opens as far as the leader's grip does, rather than `open_close`, which only snaps it
open above 60 % and shut below 40 %:

```json
"follower_gripper": "b601-gripper",
"follower_gripper_mode": "command",
"follower_gripper_command": { "set_pct": "$pct" }
```

### Manual mode

Manual mode switches the joints to MIT mode with `manual_mode_kp` (default 0) and `manual_mode_kd`
damping, and streams a gravity-compensation torque computed from the variant URDF's link masses and
centres of mass at 50 Hz. It has **not been validated on hardware yet**: start with
`gravity_scale: 0.3`, keep a hand on the arm, and raise the scale until the arm floats. Set
`gravity_scale: 0` for damping only, which is all an RS arm does (see B601-RS).
`{"torque": "disable"}` remains the fallback.

## Kinematics, geometry, and 3D models

Each variant serves its own bundled URDF (`rebot_b601_dm.urdf`, `rebot_b601_rs.urdf`) with its own
collision boxes, meshes and GLBs; the arm picks the model from `variant`.

- Served joint limits differ. DM serves its URDF's own ranges (pinned by
  `tests/test_dm_baseline.py`). RS serves the module's soft
  `joint_limits_deg`: the RS arm rests about a degree below its URDF's 0 on joints 2 and 3, and
  viam-server rejects any target outside the served limits.
- `get_kinematics` serves the bundled URDF with `<collision>` bodies added per `collision_geometry`.
  In `meshes` mode the decimated STLs are shipped in the same response, so viam-server needs no files.
- `get_geometries` returns the per-link bounding boxes posed by the current joint state.
- `Get3DModels` returns per-link GLB visual meshes for the app's 3D view.
- The gripper serves a 0-DoF URDF: `tool_mount` -> `gripper_base` -> `finger_left_link`, all fixed
  joints, so it has no kinematic inputs and the motion service never plans or drives the jaw; drive
  it with open/grab. Each finger's box covers its whole travel (0.05 m on DM, 0.0715 m on RS), so
  the planner sees the jaw at any width. For the same reason the gripper serves boxes in every
  `collision_geometry` mode but `"none"`.
  Every joint in that model carries translation only, so `gripper_base` and `finger_left_link` keep
  the arm's tool-mount axes and the pose viam-server reports for the gripper component is the arm's
  frame, not an arbitrary vendor one -- `+z` is still the approach axis. The vendor rotations (the
  mount plate's, then the finger's) are not lost: each rides on its link's `<collision origin rpy>`,
  so every box sits exactly where it did.
  The model is a single chain with `finger_left_link` as its only leaf, because viam-server rejects
  a URDF model with more than one end effector. The right finger therefore is not a link of its own:
  the envelope covering its full travel is unioned into `gripper_base`'s box, which is why that box
  is bigger than the body it is named after (DM 107 x 201 x 68 mm, RS 157 x 198 x 82 mm) and why
  `gripper_base` stays a box even in `meshes` mode -- a mesh cannot also cover the right finger.
  `get_geometries` is not a frame system and still reports all three parts, each at its real size.
- DM meshes come from Seeed's `reBot-DevArm` repository (`src/rebot_b601/assets/ATTRIBUTION.md`), RS
  meshes from `reBotArm_control_py` (`src/rebot_b601/assets/rs/ATTRIBUTION.md`; see the licence note under
  B601-RS). Rebuild with `python tools/build_assets.py --variant {dm,rs}`.
- Every collision STL is decimated to a 150 KB cap. The RS source meshes are dense (164k triangles on
  link3, reduced to about 3k), which leaves roughly 2 mm feature resolution. On RS, `base_link`, `link1`
  and `link6` have no separate visual parts upstream, so their GLBs come from the shared collision mesh
  and look coarse.

## Calibration

Joint angles are relative to each motor's stored zero. To (re)zero:

1. `{"torque": "disable"}` on both components.
2. Manually move the arm to its zero pose (the folded "sit-down" pose from the Seeed manual) and fully close the gripper.
3. Send `{"set_zero_position": true}` to the arm and gripper.

If you already calibrated via Seeed's LeRobot flow, the zeros are stored in the motors and nothing more is needed.

## Discovery

Add the `devrel:rebot-b601:discovery` service (no attributes) and open its **Test** panel: it lists a
ready-to-paste arm and gripper config for every B601 it finds.

- **B601-DM:** found by USB vendor/product id from sysfs, with `port` set to the board's stable
  `/dev/serial/by-id/...` path. Discovery never opens a serial port, so it is safe to run next to other
  serial devices.
- **B601-RS:** a generic CAN adapter can't be identified from the USB side, so discovery opens each CAN
  channel this module isn't already driving, pings RobStride ids 1–7 and closes it again. The channels
  are the SocketCAN interfaces that are up on Linux, and `PCAN_USBBUS1` onwards on macOS. A ping sends
  no enable, setpoint or parameter write. Joints 1–6 answering gives `{"variant": "rs", "port": "<channel>"}`.

The gripper config is just `{"arm": ...}`: it takes the arm's variant and port.

```json
{ "name": "rebot-discovery", "api": "rdk:service:discovery", "model": "devrel:rebot-b601:discovery" }
```

`{"serial_ports": true}` via DoCommand lists every USB serial device on the machine with its USB id,
which is the quickest way to see who owns which `/dev/ttyACM*`.

Leaving `port` unset is fine on the DM arm: it resolves to the B601 the same way (an RS arm
requires it; run discovery to find the channel). If no board is
attached the component fails with `no B601 USB-CAN board found` and the list of serial devices that
are present, rather than opening something else.

## Troubleshooting

**`Unable to acquire exclusive lock on serial port`** means the USB-CAN board is present but another
open file descriptor holds it. The error names the holder when it can be seen from `/proc`:

- *held by this module process itself*: a previous controller leaked its descriptor. The module
  closes it and retries automatically; if it still fails, restart the module (`sudo systemctl
  restart viam-server`).
- *held by pid N (...)*: another program has the port (a LeRobot or motorbridge session, a stale
  hot-reloaded module, a second viam-server). Stop it, or `sudo fuser -v /dev/ttyACM*` to find it.

Both the arm and the gripper resolve `port` to the real device before opening it, so
`/dev/ttyACM0` and its `/dev/serial/by-id/...` symlink share one connection.

**`motor did not reply (... not received within 100ms)`** means the serial link is fine but a motor
stayed silent: check arm power and the CAN daisy chain. The module no longer reopens the port for this,
since another driver probing the same tty can produce exactly this symptom.

- **RS: `joint2 target -1.5 deg is outside the limits` at or near the rest pose** — the arm rests a little
  below 0° when its zero is not exact. Re-zero it at rest (Calibration), or widen `joint_limits_deg`. The
  default lower edge on joints 2 and 3 is -5°.
- **RS: `move timed out after 2.0s; position error [..., 2.9]`** in `pos_vel` — the motors' stored
  position-loop gains are soft. Use `control_mode: "mit"`.
- **RS: `joint1 (0x01) reports undervoltage`** — the rs-06 motors flag a low supply in their status frame and the
  module refuses to move until it clears. Check the supply voltage, then `{"clear_errors": true}`.
- **RS: log says `no status frames from motor(s) ...; positions read from mechPos`** — the motors are not
  streaming status; positions still work through parameter reads but velocity, torque, temperature and faults
  are unknown, and the arm moves without those checks. Power-cycle the motors if it persists after a restart.

## Development

```sh
make venv            # uv venv + runtime and dev dependencies
make test            # pytest against an in-memory motorbridge fake (no hardware)
make lint            # ruff
make module          # module.tar.gz for the registry (no bytecode)
make check-bootstrap # run.sh on a clean copy, as viam-server would
make assets          # rebuild the RS meshes, GLBs and collision boxes (= make assets-rs)
make assets-dm       # rebuild DM's, deliberately: decimation output drifts with the trimesh/numpy
                     # build, so a rebuild changes the bytes tests/test_dm_baseline.py pins and
                     # that baseline has to be recaptured. requirements-dev.txt pins trimesh==5.1.0
.venv/bin/python tests/smoke_hardware.py                                  # DM, read-only
DYLD_LIBRARY_PATH=/usr/local/lib .venv/bin/python tests/smoke_hardware.py --variant rs --port can0          # RS, read-only (macOS prefix)
DYLD_LIBRARY_PATH=/usr/local/lib .venv/bin/python tests/smoke_hardware.py --variant rs --port can0 --move   # MOVES joint 6 after an explicit Enter
DYLD_LIBRARY_PATH=/usr/local/lib .venv/bin/python tests/smoke_hardware.py --variant rs --port can0 --gravity-check   # torque on, holds; measured vs model torque per joint (stop viam-server first)
```

The smoke script prints the tool mount's FK pose for the variant it ran against
(`tool mount (FK, <variant>)`). The RS read-only
run is interactive: it pauses once for a staleness check (move a joint by hand, then press
Enter) before reading the joints again. `--move` enables torque and moves the arm; the arm refuses with its
own fault message (undervoltage, for example) if any motor reports a fault. Flag abbreviations are disabled,
so `--m` is an error, not a move.

Creating a GitHub release (tag `0.5.0` or `v0.5.0`) publishes to the registry through
`.github/workflows/deploy.yml`; the workflow can also be run by hand with a version input.

## Comparison with the uFactory xArm module

Analysis date: 2026-09-04, against `viam:ufactory` v1.1.34 (Go) and this module v0.1.0 (Python,
viam-sdk 0.80.0). The items marked *done in 0.2.0* were implemented from that analysis; the work
plan is in [PLAN.md](PLAN.md).

### The blocker that was found: motion-service execution

The RDK's builtin motion service executes planned paths by calling the arm's
`MoveThroughJointPositions` RPC (the RDK arm client's `GoToInputs` delegates to it with no
fallback). The Python SDK 0.80.0 arm servicer does not implement that RPC, nor
`MoveThroughJointPositionsStreamed` or `Get3DModels`, so any Python arm module gets UNIMPLEMENTED
when the motion service runs a plan. 0.2.0–0.5.x swapped in a patched servicer to provide them; from the next release the module
requires viam-sdk 0.85, whose stock servicer implements all three.

### Feature comparison (v0.1.0 → v0.2.0)

| Feature | uFactory (`viam:ufactory`) | B601-DM v0.1.0 | B601-DM v0.2.0 |
|---|---|---|---|
| Joint moves | Interpolated multi-waypoint, servo-streamed | Single target, blocks until settled | Interpolated, streamed at `move_hz` |
| MoveThroughJointPositions | Yes, plus streamed variant | No | Yes, plus streamed variant |
| Trajectory generator hookup | Optional external ML model service | No | No (not planned) |
| Per-call speed/accel overrides | MoveOptions and `extra` keys | No | Yes, same keys |
| MoveToPosition | Delegates to a motion service | Raises NotImplemented | Delegates to `motion` |
| Kinematics | URDF, variant auto-detected | Bundled URDF | Bundled URDF (DM only) |
| Collision geometry | Boxes, URDF meshes opt-in | None | Boxes, meshes opt-in |
| Get3DModels (GLB meshes) | Yes | No | Yes |
| Joint-limit enforcement | Rejects with an error | Clips silently | Rejects (clip opt-in) |
| Error state handling | Decoded error tables, auto-clear | `clear_errors` only | Decoded Damiao status, auto-clear of transient faults |
| Collision detection | Firmware sensitivity levels | None | Software torque threshold |
| Locked or bad joints | `bad-joints` | No | `bad_joints` |
| Manual / teaching mode | Gravity-compensated, servos on | Torque disable | Experimental gravity compensation from URDF inertials |
| Torque readout | `load` | `raw_state` | `load`, `status`, `raw_state` |
| Gripper models | Two-finger, lite, vacuum, vacuum lite, F/T sensor | One parallel gripper | One parallel gripper (hardware has no others) |
| Gripper force control | Set/get torque, grab with torque | Fixed config | `set_force`, `grab_with_force` |
| Gripper geometry / kinematics | Yes | No | Yes (0 DoF) |
| Gripper attaches to arm | `arm` dependency | Shared bus singleton | `arm` dependency + shared bus |
| Vendor UI access | UFactory Studio proxy | n/a | n/a (no vendor UI) |
| Build and release | Cloud build, deploy action, tests, lint | Hand-built tarball | Tests, lint, bootstrap check, tagged-release deploy |
| Tests | About 1250 lines of Go tests | Spatial math only | Unit suite against an in-memory motorbridge fake |

### Not applicable to this hardware

UFactory Studio proxy, force/torque sensor, vacuum grippers, G2 object-detected register,
firmware collision sensitivity, dedicated gripper bus.

### Still open after 0.2.0

- Hardware validation of streamed moves, the software collision stop, the reconnect path, and
  manual mode. Everything in 0.2.0 was tested against the in-memory fake only.
- Measuring the setpoint rate the 921600-baud bridge sustains and adjusting the `move_hz` default.
- Hardware variant detection: discovery now finds both variants (DM by USB id, RS by pinging CAN channels), but a hand-written config still sets `variant` by hand.
