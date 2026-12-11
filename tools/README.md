# fanuc_eip_test

A standalone EtherNet/IP test tool for FANUC controllers. It reads and writes registers, position registers and the current position with CIP explicit messages (FANUC manual B-82854EN/04, chapter 7, in `doc/Ehernet_IP.pdf`). It needs neither ROS nor EIPScanner.

Units are FANUC native everywhere: joints in degrees, X/Y/Z in mm, W/P/R in degrees. Joint values are FANUC joint values (see [J2/J3 coupling](#j2j3-coupling)).

## Setup

The tool runs in a [pixi](https://pixi.sh) environment: Python 3.12 plus `pycomm3`, the only dependency.

```console
cd tools
pixi install
pixi run eip check --ip <controller-ip>
```

`pixi run eip <args>` is short for `pixi run python fanuc_eip_test.py <args>`.

Every run writes a CSV log to `tools/logs/<mode>_<timestamp>.csv` (change the folder with `--log-dir`).

### Network

- Put the PC on the controller's subnet and check that the controller answers `ping`.
- Plug into the controller's EtherNet/IP port, not the port the Kemppi welder uses.
- The tool connects to TCP port 44818.
- On an R-30iB, check under MENU > SETUP > Host Comm > TCP/IP which port has which IP address.

## Order on site

Start with the tests that don't move the robot, then `step`, then `chase`.

1. `check`: connection, Identity, reads only.
2. `write`, then check R[50] and PR[50] on the pendant.
3. `dump`: saves the pose for checking the URDF offline.
4. `step --joint 6 --joint-deg 1`: the first motion. One confirmed move at STEP_TEST's 50 mm/s.
   - A J6 step still swings the torch tip in an arc: about 2 mm per 100 mm of torch offset from the J6 axis for every degree.
5. `step --axis z --distance 5`: only after checking on the pendant that UF1's Z axis points up and away from the workpiece.
   - The step moves along the user frame's Z axis, not along world Z. If UF1 is tilted or Z points down, a +Z step can go toward the table or a fixture.
6. Before `chase`, open ROS2.TP on the pendant and check the speed and termination of its motion line. During `chase` that line, not the PC, sets how fast the robot moves.
7. `chase --amplitude 1`, then the default 3°.
8. `seam`, with welding disabled.

Why `step` comes before `chase`:

- **One move at a time.** In `step` the robot makes one move whose target has been read back from the controller, then waits for the next confirmation. `chase` streams new targets continuously, so a network hiccup or a slow PC shows up directly in the motion.
- **The speed is visible.** STEP_TEST's speed is written in the program. In `chase` it comes from ROS2.TP's motion line, which you can only read on the pendant.
- **Stopping is simple.** If the operator releases the keys during `step`, the move pauses, the tool cancels the pending step, and nothing is queued. ROS2.TP keeps following PR[5] until R[1] is cleared.

If PR[3]'s user frame and tool numbers don't match STEP_TEST's `UFRAME_NUM`/`UTOOL_NUM`, the controller raises an alarm instead of moving. Expect this on the first try if the frames haven't been checked.

## Modes

Every mode needs `--ip`, which has no default. Every register and PR index is a CLI argument, so first check on the pendant which ones are free.

Each mode that writes prints exactly what it will write, and where, and waits for you to type `yes`.

| Mode | Writes | Moves the robot | Purpose |
|------|--------|-----------------|---------|
| `check` | nothing | no | Connection, Identity, R[1] as int and real, PR[1] joint and Cartesian, CURJPOS/CURPOS |
| `write` | R[50], PR[50] | no | Static write test, checked on the pendant |
| `step` | PR[3], R[70] | yes, via STEP_TEST | Step-and-confirm baseline; the first motion test |
| `chase` | PR[5], R[1] | yes, via ROS2.TP | Streaming, the way the ROS 2 driver does it |
| `seam` | PR[10..19], R[61], R[60] | yes, via SEAM_TEST | Dry-run seam path |
| `dump` | nothing | no | Joint and Cartesian of the same pose to JSON |

Options shared by all modes:

- `--group 1`: motion group.
- `--controller auto|r30ib|plus`: PR header layout (see [Pitfalls](#pitfalls)).
- `--max-step-deg 0.5`, `--max-offset-deg 5`, `--max-offset-mm 20`: hard limits. Anything larger is refused.
- `-v`: pycomm3 debug output.

### `check`: connection test, no writes

```console
pixi run eip check --ip 192.168.1.10 [--reg 1] [--pr 1]
```

Prints the product name and revision from the Identity object, then:

- `R[n]` read through 0x6B (integer) and 0x6C (real)
- `PR[n]` read through 0x7C (joint) and 0x7B (Cartesian)
- `CURJPOS`/`CURPOS`

When a read fails, it prints the CIP general status code and a hint:

| Status | Meaning |
|--------|---------|
| 0x05 | Class or instance unknown, or index out of range (wrong motion group?) |
| 0x08 | Service not supported. Register writes need V7.20P11 or later; 0x6C (real registers) needs V7.40 or later |
| 0x14 | Attribute not supported: that register or PR does not exist |

If TCP connects but every request fails, check under MENU > STATUS > Version ID that the EtherNet/IP Adapter option is loaded.

### `write`: static write, no motion

```console
pixi run eip write --ip 192.168.1.10 [--reg 50] [--pr 50] [--real]
```

1. Writes `R[50] = 4242` through 0x6B, or `42.5` through 0x6C with `--real`.
2. Reads PR[50] first, then writes joints 10, 20, 30, 40, 50, 60 deg into it. UF/UT and axes 7–9 are kept.
3. Reads everything back.

Check on the pendant:

- **DATA > Registers**: `R[50]` shows 4242 (or 42.5).
- **DATA > Position Reg**: open `PR[50]`, press POSITION, then REPRE > Joint. J1..J6 should read 10, 20, 30, 40, 50, 60.

These joint values are made up. Never move the robot to this PR.

### `chase`: streaming through ROS2.TP

`chase` uses the same registers as the ROS 2 driver (`fanuc_control/src/fanuc_hw.cpp`). **ROS2.TP** loops: while `R[1]=1`, it moves to `PR[5]`.

```console
pixi run eip chase --ip 192.168.1.10 [--joint 6 --amplitude 3 --period 4 --cycles 2 --rate 25]
```

1. Reads CURJPOS as the start pose.
2. Writes `PR[5]` = start pose, then `R[1] = 1`. This is what the driver does on activation (`setCurrentPos()`, then `write_register(1, 1)`).
3. Waits for Enter. The operator starts ROS2.TP in **T1**, holding deadman + SHIFT+FWD.
4. Holds the start pose for `--lead-in` seconds (default 1 s).
5. Streams `PR[5]` at `--rate` Hz: `J = start + A·sin(2πt/T)` on one joint for `--cycles` periods.
6. Returns to the start pose and waits until the robot settles.
7. Writes `R[1] = 0`.

Two settings are configurable: the target PR (`--target-pr`, default 2) and the flag register (`--flag-reg`, default 1).

**Safety checks:**

- Refused before starting if the amplitude exceeds `--max-offset-deg`, or if the peak change per update (2πA/T/rate) exceeds `--max-step-deg`.
- While streaming, each step is also rate-limited to `--max-step-deg`. A late tick makes the target lag; it never jumps. The summary reports any clamps.
- The test aborts if any other joint moves more than `--other-joint-tol` (1 deg) from the start pose. That would mean the wrong PR is in use, or another program is running.

**Ctrl+C** stops streaming after the current message, so a target is never half-written: each PR is written as one complete structure. Then it clears `R[1]`. Pressing Ctrl+C a second time forces the exit, and the flag is still cleared. If even that fails, the tool tells you to clear `R[1]` on the pendant.

The summary reports:

- achieved write rate
- loop overruns
- actual travel of the moving joint
- maximum deviation of the other joints
- command-to-motion lag: the delay that best fits actual(t) = commanded(t − lag)

### `step`: step-and-confirm through STEP_TEST

```console
pixi run eip step --ip 192.168.1.10 [--axis z --distance 10]   # Cartesian, mm
pixi run eip step --ip 192.168.1.10 --joint 6 --joint-deg 2      # one joint, deg
```

Makes two moves: the offset relative to the current pose, then back to the start. For each one:

1. Writes `PR[3]` (the whole structure; UF/UT and config are taken from CURPOS).
2. Reads it back and checks it.
3. Writes `R[70] = R[71] + 1`.
4. Waits for STEP_TEST to copy it into `R[71]`.

The PR is always written before the sequence register.

- **Refused at the start** if `R[70] ≠ R[71]`, meaning a target is still pending.
- **Stall:** if `R[71]` doesn't change within `--timeout` seconds (default 30), for example because the operator released the keys, the tool writes `R[70]` back to the old ack value. This cancels the move. If the move had already started, it finishes on resume and the registers stay consistent. Nothing is queued.
- **Logged:** the time to ack, and the time until the robot starts moving.

`--max-step-deg` applies only to streaming (`chase`). A `step` move is one complete move, limited by `--max-offset-mm` and `--max-offset-deg`.

### `seam`: dry-run path through SEAM_TEST

```console
pixi run eip seam --ip 192.168.1.10 [--points 10 --spacing 5 --direction +x]
```

1. The operator stores the seam start on the pendant: `PR[1]=LPOS`.
2. The tool reads `PR[1]` as Cartesian.
3. It writes N points `PR[10..]`, spaced `--spacing` mm along user-frame `--direction`. X..R change; UF/UT, turns and config are copied from PR[1].
4. Each PR is read back and checked.
5. Then `R[61] = last PR index`, and only then `R[60] = 1`.

**Refused** if:

- `R[60]` is not 0 (SEAM_TEST may be running)
- the point range would overwrite the start PR
- the seam is longer than `--max-seam-mm` (default 50 mm)

The seam has its own limit because the default seam (9 × 5 mm = 45 mm) is longer than the 20 mm step limit.

After writing, the tool logs CURPOS until SEAM_TEST sets `R[60] = 0` (`--no-watch` skips this). Ctrl+C clears `R[60]`. That prevents a later start, but it does **not** stop a SEAM_TEST that is already running; to stop that, release the keys.

**Turn welding off on the pendant (WELD ENBL) before running SEAM_TEST**, because the program contains `Arc Start`.

### `dump`: data for checking URDF forward kinematics

```console
pixi run eip dump --ip 192.168.1.10 [--pr 1] [--out pose.json]
```

Saves CURJPOS and CURPOS of the same, stationary pose to JSON. It reads CURJPOS a second time and warns if the robot moved in between. `--pr` also saves that PR in both representations.

The JSON contains:

- the FANUC joints
- the joints converted to URDF convention the way the driver does it (`j3 + j2`)
- the UF/UT the Cartesian pose is expressed in

## TP programs

Type these on the pendant. The UFRAME_NUM/UTOOL_NUM values must match the cell's taught frames and the UF/UT the tool prints; confirm them on site.

### ROS2.TP (already in `TP_programs/`)

Loops; while `R[1]=1`, moves to `PR[5]`. The ROS 2 driver and `chase` use it.

The driver writes to the PR set by `target_pr` and runs ROS2.TP through `R[flag_register]` (CRX defaults: PR[5], R[1]; ARC Mate 100iC: PR[2], R[72]). The TP program must use the same ones. `cmd_pos_register` is still accepted as the old name of `target_pr`.

### STEP_TEST

`R[70]` = sequence from the PC, `R[71]` = ack, `PR[3]` = target.

Don't use R[1]/R[2]/PR[1]: R[1] is the ROS2.TP flag (value 2 means DPM), and PR[1] holds the operator's stored pose.

The handshake can't use TP local registers (`LR[]`), because EtherNet/IP can only reach global registers.

```
  1:  UFRAME_NUM=1 ;
  2:  UTOOL_NUM=1 ;
  3:  LBL[1] ;
  4:  WAIT    .05(sec) ;
  5:  IF R[70]=R[71],JMP LBL[1] ;
  6:L PR[3] 50mm/sec FINE ;
  7:  R[71]=R[70] ;
  8:  JMP LBL[1] ;
```

Before the first run, set `R[70]=0` and `R[71]=0`.

### SEAM_TEST

`R[60]` = start flag, `R[61]` = last PR index, `R[62]` = counter.

```
  1:  UFRAME_NUM=1 ;
  2:  UTOOL_NUM=1 ;
  3:  WAIT R[60]=1 ;
  4:L PR[10] 100mm/sec FINE ;
  5:  Arc Start[1] ;
  6:  R[62]=11 ;
  7:  LBL[1] ;
  8:L PR[R[62]] WELD_SPEED CNT100 ;
  9:  R[62]=R[62]+1 ;
 10:  IF R[62]<=R[61],JMP LBL[1] ;
 11:  Arc End[1] ;
 12:  R[60]=0 ;
```

`R[62]=11` assumes the first point is PR[10]. If you change `--first-pr`, change the program to match.

## CSV log

One row per CIP message:

| Column | Content |
|--------|---------|
| `wall_time` | Wall-clock timestamp |
| `t_s` | Monotonic seconds since start |
| `op` | `read`, `write`, `connect` or `error` |
| `target` | e.g. `R[1]`, `PR[5]`, `CURJPOS` |
| `kind` | `int`, `real`, `joint` or `cart` |
| `v1..v9` | Values: joints in deg, or X..R + EXT |
| `rtt_ms` | Request round-trip time |
| `note` | Header/config bytes, or the error text |

To measure command-to-motion latency and update rate, compare the `write PR[5]` rows (commanded) with the `read CURJPOS` rows (actual) in a `chase` log. The ros2_fanuc_interface paper reports about 25 Hz and about 0.3 s of delay on a CRX.

## Pitfalls

### J2/J3 coupling

FANUC's J3 is measured relative to the horizon, not relative to the J2 link the way a URDF J3 is. The driver converts with `j3_urdf = j3_fanuc + j2_fanuc` (`fanuc_eth_ip.cpp`).

This doesn't matter for offsets added to values read from the controller, which is all this tool does. It does matter when ROS computes joints from the URDF. Use `dump` to compare FANUC's Cartesian pose with your URDF forward kinematics offline.

### PR header layout differs between controller generations

| Controller | First 4 bytes of a PR |
|------------|-----------------------|
| R-30iA/R-30iB | UF (1 byte), UT (1 byte), 2 reserved bytes; `3f 1f 00 00` = not set (pendant shows F) |
| R-30iB Plus | UFRAME (2 bytes), UTOOL (2 bytes) |

The tool detects the layout from the Identity product code (2 or 32 = R-30iB; 4 or 40 = Plus), and `--controller` overrides it. Joint writes copy the header bytes unchanged from a read.

On an R-30iB (V8.30, checked 2026-12-08) the byte order is UF then UT: with UF0/UT1 active, CURPOS reads `00 01 00 00`. The same controller refuses a **Cartesian** PR write whose header carries explicit frame numbers (general status 0x03, "Invalid value"); it accepts only the "not set" header `3f 1f 00 00`. So on R-30iB, `step` and `seam` write Cartesian PRs with frames not set and zeroed EXT. Such a PR is executed in the UF/UT active when the TP program moves to it, so the program's `UFRAME_NUM`/`UTOOL_NUM` must be the frames the start pose was read in.

The structures are 40 bytes (joint) and 44 bytes (Cartesian: header, X..R, turns, config byte, EXT[3]).

### TP look-ahead in chase

ROS2.TP may plan its next `PR[5]` move before the newest value arrives, which adds lag on top of the network. The CSV makes this visible as the gap between the commanded and actual traces.

### Speed limits

The CRX enforced a collaborative limit of about 250 mm/s. The ARC Mate has no such limit outside T1. With no fencing, run everything that moves in **T1 only**.

### Real vs integer registers

Writing through 0x6B makes the register an integer, and writing through 0x6C makes it real. Reading an integer register through 0x6C converts the value; reading a real register through 0x6B rounds it.
