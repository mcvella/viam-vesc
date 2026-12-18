# VESC Motor Controller Module

A Viam module for controlling VESC (Vedder Electronic Speed Controller) motor controllers, compatible with all VESC-based controllers. Tested with Flipsky FSESC 4.12, 75_300_R2, and other VESC hardware.

## Features

- **Serial or SocketCAN**: Choose UART/USB serial (default) or Linux SocketCAN
- **Multi-motor CAN**: Address multiple VESC controllers on one bus by controller `id`
- **Motor Control**: Full motor control including power, RPM, position, and current control
- **Telemetry**: Access to VESC telemetry data (serial `COMM_GET_VALUES` or CAN status frames)
- **Safety Features**: Proper CRC checking (serial) and error handling
- **Async Support**: Full async/await support for non-blocking operations

## Model mcvella:vesc:vesc

A motor component that interfaces with VESC motor controllers via serial or SocketCAN.

### Configuration

Use `transport` to select the I/O backend (`serial` default, or `can`).

#### Serial (default)

```json
{
  "transport": "serial",
  "port": "/dev/ttyUSB0",
  "baudrate": 115200,
  "timeout": 1.0
}
```

| Name       | Type   | Inclusion | Default        | Description                                    |
|------------|--------|-----------|----------------|------------------------------------------------|
| `transport`| string | Optional  | `"serial"`     | `"serial"` or `"can"`                          |
| `port`     | string | Optional  | "/dev/ttyACM0" | Serial port path (see port detection guide below) |
| `baudrate` | int    | Optional  | 115200         | Serial communication baudrate                  |
| `timeout`  | float  | Optional  | 1.0            | Serial communication timeout in seconds        |

#### SocketCAN

```json
{
  "transport": "can",
  "interface": "can0",
  "id": 1
}
```

| Name        | Type   | Inclusion | Default | Description                                      |
|-------------|--------|-----------|---------|--------------------------------------------------|
| `transport` | string | Required  | —       | Must be `"can"`                                  |
| `interface` | string | Required  | —       | Linux CAN device (e.g. `can0`)                   |
| `id`        | int    | Required  | —       | VESC controller ID on the bus (0–255)            |
| `ticks_per_rotation` | float | Optional | `1.0` | STATUS_5 tachometer counts per revolution for `GetPosition` / closed-loop RPM |
| `max_power_pct` | float | Optional | `1.0` | Global `|duty|` / `|power|` ceiling in `[0, 1]` — applies to **SetPower** and closed-loop RPM |
| `closed_loop_rpm` | bool | Optional | `true` on CAN | When true (and tach seen), `SetRPM`/`GoFor`/`GoTo` use **mechanical** RPM via duty map + tach position |
| `rpm_duty_ref` | float | Optional | `150` | `|duty| ≈ |rpm| / rpm_duty_ref` (e.g. 75 RPM → 0.5 duty) |
| `rpm_max_duty` | float | Optional | `1.0` | Extra cap on `|duty|` from the RPM loop only (`min` with `max_power_pct`) |
| `rpm_kp` / `rpm_ki` | float | Optional | `0` | Optional tach trim on duty; leave `0` (recommended) |
| `rpm_breakaway_duty` | float | Optional | `0` (off) | Most extra duty added while the wheel is asked to turn and the tachometer shows it is not. See [Starting a stuck wheel](#starting-a-stuck-wheel) |
| `rpm_breakaway_rate` | float | Optional | `0.3` | How fast that extra duty grows while the wheel is stuck, in duty per second |
| `rpm_breakaway_hold` | float | Optional | `0.6` | Fraction of the extra duty kept once the wheel starts moving |

CAN uses 29-bit extended frames with ID `(command << 8) | id`, matching the [VESC CAN protocol](https://github.com/vedderb/bldc/blob/master/documentation/comm_can.md) and the [erh/vesccan](https://github.com/erh/vesccan) reference module.

**Position (CAN):** `GetPosition` uses the STATUS_5 (`0x1B00 \| id`) **tachometer** (signed int32 in bytes 0–3). Revolutions = `(tachometer − zero) / ticks_per_rotation`. `attributes.id` must match the VESC id in that frame. Call `ResetZeroPosition` after startup before measuring travel. DoCommand `{"command":"get_position_debug"}` shows whether STATUS_5 was seen. Serial still uses a software counter.

**Speed (CAN):** With `closed_loop_rpm` (default on), `SetRPM`/`GoFor` command **duty** from the shaft-RPM setpoint (`duty ≈ rpm / rpm_duty_ref`) — the same smooth actuator path as `SetPower`. Tachometer is used for `GetPosition` / GoFor distance (and Spin/MoveStraight), not for torque feedback. `GoFor` applies the target immediately (no ramp) and honors Viam’s rpm/revolutions sign rule so wheeled-base `Spin` drives left/right opposite ways. **`SetRPM` (incl. wheeled-base `SetVelocity` from Nav2/MPPI `cmd_vel`) also applies immediately** and hot-updates the running keepalive — it does not use the multi-second setpoint ramp (that would lag a ~10 Hz velocity stream). Set `closed_loop_rpm: false` to send raw VESC ERPM instead. DoCommand `get_status` reports `measured_rpm`, `rpm_setpoint`, and `rpm_cmd_duty`.

**SocketCAN is Linux-only.** Bring up the interface before starting the module, for example:

```bash
sudo ip link set can0 type can bitrate 500000
sudo ip link set up can0
```

#### Two motors on one CAN bus

```json
{
  "components": [
    {
      "name": "left",
      "type": "motor",
      "model": "mcvella:vesc:vesc",
      "attributes": {
        "transport": "can",
        "interface": "can0",
        "id": 1
      }
    },
    {
      "name": "right",
      "type": "motor",
      "model": "mcvella:vesc:vesc",
      "attributes": {
        "transport": "can",
        "interface": "can0",
        "id": 2
      }
    }
  ]
}
```

Each component opens its own SocketCAN socket filtered by `id`.

#### Port Detection (serial)

To find the correct serial port for your VESC:

**Linux:**
```bash
ls /dev/ttyACM*
ls /dev/ttyUSB*
```

**macOS:**
```bash
ls /dev/tty.usbserial*
ls /dev/tty.usbmodem*
```

**Windows:**
Check Device Manager under "Ports (COM & LPT)" for devices like "USB Serial Device (COM3)"

Common port patterns:
- Linux: `/dev/ttyACM0`, `/dev/ttyUSB0`
- macOS: `/dev/tty.usbserial-0001`, `/dev/tty.usbmodem14101`
- Windows: `COM3`, `COM4`

#### Example Configuration (serial)

```json
{
  "name": "vesc_motor",
  "type": "motor",
  "model": "mcvella:vesc:vesc",
  "attributes": {
    "port": "/dev/ttyUSB0",
    "baudrate": 115200,
    "timeout": 1.0
  }
}
```

## Configuration Options

- `duty_cycle_format` (optional, serial only):
    - `int` (default): Use 32-bit integer for duty cycle (scaled by 100,000). Required for modern VESC firmware (e.g., 75_300_R2, VESC 6/7, FW 5.2+).
    - `float`: Use 32-bit float for duty cycle (range -1.0 to 1.0). For legacy VESC firmware that expects float payloads.

**Example:**
```json
{
  "attributes": {
    "port": "/dev/ttyACM0",
    "duty_cycle_format": "float"
  }
}
```

If you are unsure, leave this option out (default is `int`). CAN always uses the integer scaled duty format.

## Model mcvella:vesc:skid-steer

A `base` for a skid-steer robot whose wheels are each driven by a VESC on one CAN bus. It talks to
the controllers itself and runs one control loop for all of them, in place of a `wheeled` base on top
of separate `vesc` motors.

Use it when a wheeled base turns badly at low speed. A skid-steer base has to drag its wheels sideways
to turn, a slow turn asks each wheel for less duty than it takes to move it, and separate motors each
find that out at their own pace: some wheels start, some sit still, and the base grinds or lurches.
This model:

- measures every wheel's speed and corrects its duty from it, with `rpm_kp` and `rpm_ki`. Below
  20 RPM the speed is counted from tachometer steps over half a second, because the speed a VESC
  reports that slow is a pulse for each step of the motor. Above that it is the ERPM from the
  `STATUS` frame;
- starts stuck wheels together with the boost described under
  [Starting a stuck wheel](#starting-a-stuck-wheel), on by default here;
- takes a `traction_factor` for the turning a skid-steer base loses to wheel slip;
- stops every wheel if any controller goes quiet for `status_timeout_s`.

Do not also configure `vesc` motors on the same controller ids: both would send duty.

```json
{
  "interface": "can0",
  "left_ids": [1, 3],
  "right_ids": [2, 4],
  "wheel_circumference_mm": 798,
  "width_mm": 387
}
```

| Name | Type | Inclusion | Default | Description |
|------|------|-----------|---------|-------------|
| `interface` | string | Required | | SocketCAN interface, already up (see above) |
| `left_ids` / `right_ids` | list of int | Required | | VESC controller ids on each side |
| `wheel_circumference_mm` | float | Required | | Wheel circumference |
| `width_mm` | float | Required | | Distance between the left and right wheels, as measured |
| `traction_factor` | float | Optional | `1.0` | How many times wider than `width_mm` the base behaves when it turns. Measure it: command a spin, and divide the turn the wheels report (`angular_deg_s` in `status`) by the turn the robot really made |
| `left_inverted` / `right_inverted` | bool | Optional | `false` | Set for a side whose wheels run backwards for a forward command |
| `ticks_per_rotation` | float | Optional | `90` | Tachometer steps per wheel revolution (six times the motor's pole pairs, times any gearing) |
| `rpm_duty_ref` | float | Optional | `877` | Wheel RPM at full duty with no load; `rpm / rpm_duty_ref` is the duty a speed starts from |
| `rpm_kp` / `rpm_ki` | float | Optional | `0.002` / `0.01` | Duty per RPM of speed error, and per RPM-second |
| `rpm_correction_limit` | float | Optional | `0.15` | Most duty the speed error may add or remove |
| `rpm_breakaway_duty` / `_rate` / `_hold` | float | Optional | `0.1` / `0.3` / `0.6` | As for the motor model; `0` duty turns the boost off |
| `max_power_pct` | float | Optional | `0.5` | Ceiling on duty, for `SetVelocity` and `SetPower` |
| `calibration_voltage` | float | Optional | `0` (off) | Battery voltage `rpm_duty_ref` was measured at; duty is scaled up as the battery runs below it |
| `control_hz` | float | Optional | `100` | Control loop rate |
| `command_timeout_s` | float | Optional | `0` (off) | Stop if no command arrives for this long. Off by default because a Viam base keeps its last command |
| `status_timeout_s` | float | Optional | `0.5` | Stop if a controller sends no status for this long |
| `battery_empty_voltage` / `battery_full_voltage` | float | Optional | `34` / `42` | Ends of the straight line `status` uses for `battery_percent` |

`SetVelocity` takes forward speed in `linear.y` (mm/s) and turn rate in `angular.z` (degrees/s), as
other Viam bases do. `SetPower` sends duty with no speed feedback. `MoveStraight` and `Spin` drive at
the speed given until the tachometers show the distance or angle, and give way to any newer command.

`DoCommand` `{"command": "status"}` returns each wheel's target and measured RPM, duty and boost, the
speed and turn rate the wheels amount to, the battery voltage and percent, and the last reason the
base stopped itself. It also carries `current_in_a`, `watt_hours_used` and `max_fet_temp_c`, which
stay at zero unless the controllers are set to send `STATUS_3` and `STATUS_4`.

`DoCommand` `{"command": "trace"}` returns the last 40 seconds of driving at 20 samples a second, for
looking at a move after it is over. Each row is the time, then target RPM, measured RPM, duty, boost
and tachometer count for each wheel, in the order of `ids`.

## Model mcvella:vesc:battery

A `power_sensor` for the pack that feeds a set of VESCs. It does not open the bus itself. It reads
through a component that already owns the controllers, so set exactly one of `base` and `motors`.

```json
{
  "base": "my-skid-steer-base",
  "cells_in_series": 10
}
```

| Name | Type | Inclusion | Default | Description |
|------|------|-----------|---------|-------------|
| `base` | string | One of | | A `skid-steer` base to read the controllers through |
| `motors` | list of string | One of | | `vesc` motors on the pack to read instead |
| `cells_in_series` | int | Optional | `10` | Lithium-ion cells in series (10 for a 36 V pack) |
| `idle_current_a` | float | Optional | `1.0` | Below this motor current the pack counts as resting |
| `sample_interval_s` | float | Optional | `5` | How often the pack is sampled in the background |
| `charge_window_s` | float | Optional | `900` | How far back the resting voltage's trend is fitted, in seconds. At least 6 samples |
| `charge_min_rate_v_per_h` | float | Optional | `0.3` | The trend, in volts per hour, at which the pack counts as charging |
| `charge_hold_s` | float | Optional | `180` | How long the trend has to stay at that rate before `is_charging` turns on |
| `charge_max_cell_v` | float | Optional | `4.10` | Above this resting voltage per cell, the pack never counts as charging |

`GetVoltage`, `GetCurrent` and `GetPower` report the pack voltage and what the motors draw. Anything
else on the pack is not measured. `GetBatteryPercent` returns `percent` and `is_charging` from the
list below. `GetReadings`, or `DoCommand` `{"command": "get_battery"}`, returns:

- `voltage_v`, and `resting_voltage_v`, the last voltage seen with the motors idle;
- `percent`, from the resting voltage per cell against a typical 18650 discharge curve. It is held
  while driving, since the voltage sags under load;
- `is_charging`, a guess. Charge current does not pass through the controllers, so it comes from the
  resting voltage: a line is fitted to the last `charge_window_s` of it, and the pack is charging
  while that line climbs at `charge_min_rate_v_per_h` or more for `charge_hold_s`. See
  [Telling that the pack is charging](#telling-that-the-pack-is-charging);
- `resting_voltage_rate_v_per_h`, that line's slope, once three quarters of the window has been
  sampled at rest;
- `is_full`, `drive_current_a`, `drive_power_w`, `drive_watt_hours_used`, `max_controller_temp_c`
  and `vescs_reporting`.

With `base`, the pack counts as resting whenever the base is idle. With `motors`, only the current
tells, so controllers that do not report input current always look idle.

## Telling that the pack is charging

A charger shows up only as a slow climb in the resting voltage. The defaults come from a 10S pack on
a dock that gives it about 55 W. That pack climbed 0.7 to 0.9 V an hour while charging, and drifted
down about 0.01 V an hour while parked off the dock. Against two days of its readings the defaults
caught 88% of the charging, about 13 minutes after it began, and were wrong 0.2% of the time while
parked.

To tune them for another pack or charger, capture `GetReadings` and look at
`resting_voltage_rate_v_per_h` while the pack charges and while it sits parked, then set
`charge_min_rate_v_per_h` between the two. A faster charger climbs faster, so a higher rate and a
shorter `charge_window_s` show charging sooner.

Some things it cannot tell:

- **A pack on a charger that gives no more than the robot draws.** The voltage does not climb, so it
  does not count as charging. On a weak dock this can happen with the robot fully awake.
- **The load dropping.** The resting voltage rises when the robot draws less, for example when it
  turns most of its software off. A rise of 0.1 V can show as charging for a few minutes.
- **The last part of a charge.** Near full a charger slows, and above `charge_max_cell_v` nothing
  counts. `is_full` covers a full pack.

The sure way is to measure the charge current, which this module does not see.

## Starting a stuck wheel

Closed-loop RPM sets duty from the setpoint (`rpm / rpm_duty_ref`). A wheel on the floor needs more
duty to start than to keep turning, and a skid-steer base turning in place needs far more, because
the wheels are dragged sideways. A slow setpoint asks for less than that, so the wheel does not move.
The tach trim (`rpm_kp` / `rpm_ki`) gets there eventually, but it grows with the speed error, so a
slow setpoint takes seconds (about 4 s for a 4 RPM setpoint with `rpm_ki` 0.005), and raising the
gain makes the trim chase the coarse speed a tachometer gives at low RPM.

Set `rpm_breakaway_duty` to turn on a boost for this case:

- While the setpoint is not zero and the tachometer has not ticked for about two tick intervals
  (between 0.15 and 0.6 s), extra duty grows at `rpm_breakaway_rate` per second, up to
  `rpm_breakaway_duty`. It grows at the same rate on every motor, so the wheels of a base break free
  together.
- When the wheel moves, `rpm_breakaway_hold` of that duty is kept, and it comes off again while the
  wheel runs faster than its setpoint.
- It is dropped when the setpoint goes to zero or changes direction. A new setpoint in the same
  direction keeps it.

To choose a value, drive a slow turn with the boost off and read the duty at which the wheels start in
the `RPM loop:` log lines, then set `rpm_breakaway_duty` a little above it. On one four-wheel
skid-steer rover the wheels started at about 0.07, where the feedforward for the turn was 0.01.

```json
{
  "rpm_breakaway_duty": 0.1
}
```

## Ramp-Up / Ramp-Down Behavior

By default, the module ramps instead of jumping instantly:

| Mode | What ramps | How |
|------|------------|-----|
| `SetPower` | Duty | Absolute slew at `ramp_up_rate` duty/sec |
| `SetRPM` / wheeled-base `SetVelocity` (Nav2 `cmd_vel`) | Duty from RPM | **Immediate** setpoint; keepalive hot-updated (~10 Hz safe) |
| `GoFor` / `GoTo` / `Spin` / `MoveStraight` | Duty from RPM | **Immediate** setpoint; stop on tach position |

`SetPower` still uses `ramp_up_rate` for duty slew. Continuous velocity streams should not use a multi-second motor-side RPM ramp — Nav2/MPPI already smooths `cmd_vel`.

| Attribute | Default | Meaning |
|-----------|---------|---------|
| `max_power_pct` | `1.0` | Cap `|SetPower|` and closed-loop duty to this fraction of full scale (e.g. `0.05` = 5%). |
| `ramp_up_enabled` | `true` | When `false`, duty/RPM setpoints change immediately. |
| `ramp_up_rate` | `0.25` | `SetPower`: max duty change per second. `SetRPM`: fraction of setpoint change per second. |
| `command_interval` | `0.01` | How often the keepalive/ramp loop ticks (seconds). Does **not** set total ramp time. |

**Time to finish a ramp:**

```text
seconds ≈ |new_power − current_power| / ramp_up_rate
```

With the default `ramp_up_rate` of `0.25`:

| Power change | Approximate time |
|--------------|------------------|
| 0 → 1.0 (full) | 4 s |
| 0 → 0.5 | 2 s |
| −0.5 → 0.5 | 4 s |

Faster ramp → higher `ramp_up_rate`. Slower ramp → lower `ramp_up_rate`.

**Examples:**

```json
{
  "ramp_up_rate": 1.0
}
```
≈ 1 second for a full 0 → 1.0 change.

```json
{
  "ramp_up_rate": 0.2
}
```
≈ 5 seconds for a full 0 → 1.0 change.

```json
{
  "ramp_up_enabled": false
}
```
Disable ramping; apply the new power immediately.

## Publishing (Viam cloud build)

This repo is set up for [Viam cloud build](https://docs.viam.com/build-modules/manage-modules/) via [`.github/workflows/viam-build.yml`](.github/workflows/viam-build.yml).

**One-time setup**

1. Create an org API key: `viam organizations api-key create --org-id <org-id> --name viam-vesc-cloud-build`
2. In the GitHub repo, add Actions secrets:
   - `viam_key_id`
   - `viam_key_value`

**Publish a version**

1. Push your changes, then create a GitHub Release (tag like `0.2.0`).
2. The workflow runs cloud builds for `linux/amd64`, `linux/arm64`, and `darwin/arm64` and uploads them to the registry.

`build.sh` packages the full `python-can` (SocketCAN) backend into the PyInstaller binary. If you see `No module named 'can.interfaces.socketcan'`, publish a new release that includes that change (or point the machine at a local `./run.sh` module after `setup.sh`).

**Local build smoke test**

```sh
viam module build local
```

For local machine testing without packaging, keep using `./run.sh` in your machine config (as in `example_config.json`). Registry uploads use the PyInstaller binary `dist/main`.
