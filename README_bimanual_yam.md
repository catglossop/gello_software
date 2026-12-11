# Bimanual YAM GELLO — Setup & Changes

This document captures everything needed to bring up a **bimanual YAM** (two arms) with GELLO,
plus the code changes made to support the specific hardware in this lab. It supplements the
main [README.md](README.md); read this if you are setting up two YAM arms driven by two GELLO
leaders.

> **TL;DR launch command (real hardware, both arms):**
> ```bash
> python experiments/launch_yaml.py \
>   --left-config-path  configs/yam_left.yaml \
>   --right-config-path configs/yam_right.yaml
> ```

---

## 1. This setup's hardware facts

These were true for our GELLO leaders and worth recording, because several defaults in the
upstream code assumed otherwise:

| Property | Value | Note |
|---|---|---|
| Dynamixel motor IDs | **`0, 1, 2, 3, 4, 5, 6`** | 0-indexed (upstream assumed 1–7) |
| Dynamixel baudrate | **`1000000`** (1 Mbps) | upstream default was `57600` |
| Base joints (IDs 0–2) | XM430-W210 | 12 V servos, limits 9.5–16.0 V |
| Wrist/gripper (IDs 3–6) | XC330-T288 | 5 V-class, limits 5.5–14.0 V |
| **GELLO supply voltage** | **12 V** | must be in the 9.5–14.0 V overlap; **not 20 V** |
| Left leader | `FT8J0VAU` → `/dev/ttyUSB0` → `can_left` | |
| Right leader | `FT8J0VZU` → `/dev/ttyUSB1` → `can_right` | |
| CAN adapter serials | left `002E0065594E501820313332`, right `005C0034594E501820313332` | for udev rules |

Find your own values:
- Leader USB ports: `ls /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_*`
- Motor IDs / baud: scan with `ping` across baud rates (see `gello/dynamixel/driver.py`).
- CAN serials: `udevadm info -a -p /sys/class/net/canX | grep -i serial`

---

## 2. Code changes made

All changes preserve upstream behavior for other arms; YAM-specific values are opt-in via config.

| File | Change | Why |
|---|---|---|
| `scripts/generate_yam_config.py` | Added `--base-joint-id` (default `0`) and `--baudrate` (default `1000000`); joint IDs + gripper ID are now derived from the detected hardware rather than copied from the template. | Motors are 0-indexed and run at 1 Mbps; the generator previously hardcoded IDs `1–7` at `57600` and hung. |
| `scripts/generate_yam_config.py` | **Interactive gripper calibration** — prompts you to fully open then fully close the gripper and records the actual angles (averaged), instead of assuming `close = open − 59.5°`. | Real per-device open/close range. |
| `scripts/generate_yam_config.py` | Now writes the `--channel` value into the generated config's `robot.channel`. | Previously the flag existed but was ignored, so a right-arm config still said `can_left`. |
| `gello/agents/gello_agent.py` | `DynamixelRobotConfig` gained a `baudrate` field, threaded through `make_robot` → `DynamixelRobot` → driver. | Otherwise `launch_yaml.py` reconnected at the default `57600` and failed even with a good config. |
| `gello/robots/dynamixel.py` | (via config) leader now connects at the config's baudrate. | 1 Mbps bus. |
| `gello/dynamixel/driver.py` | `set_torque_mode` now (a) tolerates the Protocol-2.0 **`0x80` hardware-alert bit** as a warning rather than a fatal error, and (b) **retries transient `COMM_RX_TIMEOUT`s** (up to 5×). | Over-volted/flaky servos flag `0x80` (input-voltage alert) and occasionally time out; the write still succeeds. This used to crash startup at `dynamixel.py:74`. |
| `gello/robots/sim_robot.py` | Added a `gripper: bool` flag; when set, the gripper command `[0,1]` is rescaled into the model's actual `actuator_ctrlrange` (`0→closed`, `1→open`). | The YAM gripper actuator has `ctrlrange 0.0–0.041`; sending raw `[0,1]` got clamped so the sim gripper only moved in the last ~4% and never fully closed. |
| `gello/robots/sim_robot.py` | Made `stop()` / `__del__` robust to partial construction / never-started server. | A ZMQ bind failure produced a confusing `__del__` traceback that masked the real error. |
| `configs/templates/yam_template.yaml` | `joint_ids: [0,1,2,3,4,5]`, `gripper_config: [6, …]`, `baudrate: 1000000`. | Match 0-indexed motors + 1 Mbps. |
| `configs/templates/yam_sim_template.yaml` | Same as above, plus `gripper: true` on the robot block. | Enable the sim gripper rescaling. |

---

## 3. One-time system setup

### 3.1 Build tools (for the `i2rt` / `ruckig` install)

`ruckig` compiles from source and needs a C++ toolchain:

```bash
sudo apt update && sudo apt install -y build-essential cmake
uv pip install -e third_party/i2rt
```

### 3.2 Serial permissions (`dialout`)

The GELLO leaders are FTDI serial devices owned `root:dialout`. Add yourself once:

```bash
sudo usermod -aG dialout $USER   # then log out and back in (applies to new logins)
```

Until you re-login, a per-session fallback is `sudo chmod 666 /dev/ttyUSB<N>`.
Symptom if missing: `[Errno 13] Permission denied: '/dev/…ttyUSB…'`.

### 3.3 CAN bus udev rules (name each adapter `can_left` / `can_right`)

Get each adapter's serial:
```bash
udevadm info -a -p /sys/class/net/can0 | grep -i serial   # repeat for can1, etc.
```

Create `/etc/udev/rules.d/90-can.rules` (substitute your serials):
```
SUBSYSTEM=="net", ACTION=="add", ATTRS{serial}=="002E0065594E501820313332", NAME="can_left"
SUBSYSTEM=="net", ACTION=="add", ATTRS{serial}=="005C0034594E501820313332", NAME="can_right"
```

Reload — **note:** `NAME=` only fires on an `add` event, and a network interface can only be
renamed while it is **down**:
```bash
sudo udevadm control --reload-rules
sudo ip link set can0 down            # each interface that needs renaming
sudo udevadm trigger --action=add --subsystem-match=net
ip link show can_left && ip link show can_right   # verify both exist
```
If a rename still doesn't take, either **unplug/replug** that adapter, or rename it directly:
```bash
sudo ip link set can0 down && sudo ip link set can0 name can_left
```

Bring both buses up at 1 Mbps:
```bash
sh scripts/reset_all_can.sh
ip -brief link show type can          # both should read UP
```

### 3.4 GELLO power — **use 12 V**

Our GELLO mixes XM430 (12 V) and XC330 (5 V-class) servos on one rail; the safe overlap is
**9.5–14.0 V**, so power it at **12 V**. Running at ~20 V trips every servo's `InputVoltage`
protection (hardware-error `0x80`) and can drop the whole chain off the bus. If you see
`InputVoltage` alerts, fix the supply and power-cycle to clear the latched fault.

Diagnose:
```bash
# reads model, allowed voltage window, and present voltage for IDs 0–6
python - <<'EOF'
from dynamixel_sdk.port_handler import PortHandler
from dynamixel_sdk.packet_handler import PacketHandler
port="/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FT8J0VAU-if00-port0"
ph=PortHandler(port); pk=PacketHandler(2.0); ph.openPort(); ph.setBaudRate(1000000)
for i in range(7):
    m,c,_=pk.read2ByteTxRx(ph,i,0)
    if c: print(f"ID {i}: no response"); continue
    vmax=pk.read2ByteTxRx(ph,i,32)[0]/10; vmin=pk.read2ByteTxRx(ph,i,34)[0]/10
    v=pk.read2ByteTxRx(ph,i,144)[0]/10
    print(f"ID {i}: model={m} allowed={vmin}-{vmax}V present={v}V")
ph.closePort()
EOF
```

---

## 4. Generate the two configs

Identify which leader is which (e.g. unplug the right GELLO and see which
`/dev/serial/by-id/...` disappears). Then generate one config per arm. Each run is interactive:
pose the arm in the calibration pose → Enter, then fully-open gripper → Enter, fully-close → Enter.

**Left arm:**
```bash
python scripts/generate_yam_config.py \
  --port /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FT8J0VAU-if00-port0 \
  --channel can_left \
  --output-path configs/yam_left.yaml \
  --sim-output-path configs/yam_left_sim.yaml
```

**Right arm:**
```bash
python scripts/generate_yam_config.py \
  --port /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FT8J0VZU-if00-port0 \
  --channel can_right \
  --output-path configs/yam_right.yaml \
  --sim-output-path configs/yam_right_sim.yaml
```

Each hardware config should end up with `joint_ids: [0,1,2,3,4,5]`, `gripper_config: [6, …]`,
`baudrate: 1000000`, the correct leader `port`, and the correct `channel`.

---

## 5. Launch bimanual (real hardware)

Pre-flight:
- Both YAM **follower arms powered on** (a CAN interface being `UP` does **not** mean the arm is powered).
- `can_left` and `can_right` both `UP` (`ip -brief link show type can`).
- Pose each GELLO **roughly like its YAM arm** — startup aborts if any joint differs by > ~1 rad,
  then ramps the followers in over ~25 steps.

```bash
python experiments/launch_yaml.py \
  --left-config-path  configs/yam_left.yaml \
  --right-config-path configs/yam_right.yaml
```

Add `--use-save-interface` to record demos (`s` start, `q` stop → `./data`).

**Architecture note:** this works because `YAMRobot` is a plain `Robot` with no `serve()`, so both
arms compose into one `BimanualRobot` behind a single ZMQ server (port `6001`).

> ### Bimanual **sim** is not supported
> `MujocoRobotServer` binds its ZMQ port and runs the MuJoCo physics/viewer inside its own
> `serve()`. Two of them collide on port `6001`, and even with different ports the inner
> `serve()` loops never run when wrapped in `BimanualRobot`, so physics never steps. Use
> **single-arm sim** (`--left-config-path configs/yam_left_sim.yaml`, one arm at a time) to
> validate calibration, and run **bimanual on hardware**. True bimanual sim would require a
> single MuJoCo scene containing both arms.

---

## 6. Troubleshooting quick reference

| Symptom | Cause | Fix |
|---|---|---|
| Generator hangs / "Using fake Dynamixel driver" | wrong baud or motor IDs | motors are IDs `0–6` @ `1000000`; defaults are now correct |
| `[Errno 13] Permission denied: '/dev/ttyUSB*'` | not in `dialout` | `sudo usermod -aG dialout $USER` + re-login, or `sudo chmod 666 /dev/ttyUSBn` |
| `Failed to set torque mode … error=0x80` | servo input-voltage/overload alert | fixed to warn-and-continue; **also fix the supply (12 V) & power-cycle** |
| `… comm=-3001` (RX timeout), all IDs dead to `ping` | servos lost power / loose data chain | check 12 V supply, reseat U2D2 + daisy-chain, power-cycle |
| `can_left`/`can_right` missing | udev rename didn't fire | interface must be **down** + `add` event; or replug; or `ip link set … name …` |
| `ZMQError: Address already in use (…:6001)` | launched **two sim** configs (bimanual sim) | not supported — use hardware configs for bimanual |
| Sim gripper won't fully close | `[0,1]` clamped to actuator `ctrlrange` | fixed via `gripper: true` rescaling in the sim template |
| Bus wedged | CAN stuck | `sh scripts/reset_all_can.sh` |
