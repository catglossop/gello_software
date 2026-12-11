# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

GELLO is a low-cost teleoperation framework: a physical **leader** device (a kinematic replica built from daisy-chained Dynamixel servos, read over a U2D2 USB adapter) drives a **follower** robot arm (YAM, Franka, UR, xArm). The core loop reads the leader's joint angles and commands them onto the follower. The best-supported target is the **I2RT YAM** arm via the YAML config path.

ROS 2 support (Franka FR3 only) is a separate world under `ros2/` with its own [README](ros2/README.md) — not covered here.

## Environment & Commands

Python 3.11, managed with `uv`. Activate the venv (`source .venv/bin/activate`) in every new shell.

```bash
# Install (submodules matter — DynamixelSDK & mujoco_menagerie are git submodules)
uv venv --python 3.11 && source .venv/bin/activate
git submodule init && git submodule update
uv pip install -r requirements.txt && uv pip install -e .
uv pip install -e third_party/DynamixelSDK/python
uv pip install -e third_party/i2rt          # YAM only

# Tests (plain pytest; there is no test runner script)
uv pip install -r requirements_dev.txt
pytest                                        # whole suite
pytest gello/dynamixel/tests/test_driver.py   # a single file
pytest gello/dynamixel/tests/test_driver.py::TestDynamixelDriver::test_torque_enabled  # one test

# Lint / format — enforced via pre-commit (autoflake, isort, black, flake8, nbstripout)
pre-commit install        # one-time
pre-commit run --all-files
```

Formatting is black + isort, line length 88 (though `E501` is ignored in flake8). Docstring rules (D1xx) are disabled.

## Running the system

Two launch paths exist — pick by robot:

**YAML path (recommended, YAM).** One process builds robot + agent from a YAML file, spins up the ZMQ server/client in background threads, and runs the control loop:
```bash
python experiments/launch_yaml.py --left-config-path configs/yam_auto_generated_sim.yaml   # sim
python experiments/launch_yaml.py --left-config-path configs/yam_auto_generated.yaml        # hardware
python experiments/launch_yaml.py --left-config-path L.yaml --right-config-path R.yaml       # bimanual
# append --use-save-interface to record demos (keyboard: 's' start, 'q' stop -> ./data)
```

**Node path (UR / Panda / xArm).** Two terminals — robot server, then controller:
```bash
python experiments/launch_nodes.py --robot <ur|panda|xarm|sim_ur|sim_panda|sim_xarm|bimanual_ur>
python experiments/run_env.py --agent=gello [--bimanual] [--start-joints ...] [--use-save-interface]
```

## Architecture

Three protocols compose the whole system; new hardware plugs in by implementing one of them:

- **`Robot`** (`gello/robots/robot.py`) — a controllable arm: `num_dofs`, `get_joint_state`, `command_joint_state`, `get_observations`. Implemented by `yam.YAMRobot` (CAN bus), `ur.URRobot`, `panda.PandaRobot`, `xarm_robot`, `sim_robot.MujocoRobotServer` (sim), and `dynamixel.DynamixelRobot` (the leader hardware). `BimanualRobot` and `PrintRobot` (mock) also live here.
- **`Agent`** (`gello/agents/agent.py`) — produces an action from an observation via `act(obs)`. The GELLO leader itself is an agent: `gello_agent.GelloAgent` reads the Dynamixel leader's joints and returns them as the follower command. `BimanualAgent` splits/concatenates the joint vector across two sub-agents.
- **`RobotEnv`** (`gello/env.py`) — the glue. `step(joints)` commands the robot and returns the merged robot+camera observation dict at a fixed `Rate`. The control loop is simply `env.step(agent.act(env.get_obs()))`.

**ZMQ decoupling.** The follower robot never talks to the control loop directly. It is wrapped in `ZMQServerRobot` (`gello/zmq_core/robot_node.py`) running in a background thread; the loop holds a `ZMQClientRobot` that RPCs the `Robot` methods over pickle-over-ZMQ REQ/REP. This lets the hardware driver live in a separate process/machine and keeps the loop transport-agnostic. Cameras follow the same pattern in `camera_node.py`. Default ports: hardware robot `6001`, sim robot `5556`, cameras `5000/5001`.

**Config = dependency injection.** YAML files in `configs/` use a Hydra-style `_target_` key naming a class to instantiate, resolved by `instantiate_from_dict` in `gello/utils/launch_utils.py` (recursive; OmegaConf-loaded). A config's `robot:` block chooses hardware vs. sim by pointing `_target_` at the corresponding class; the `agent:` block configures the GELLO leader (`GelloAgent` + `DynamixelRobotConfig`). Same YAML runs sim or real by swapping only the robot target.

**Calibration is the crux of setup.** Each GELLO's `joint_offsets`, `joint_signs`, and gripper range must be measured per-device and baked into config. For YAM, `scripts/generate_yam_config.py` auto-generates both `configs/*_auto_generated.yaml` (hardware) and `*_auto_generated_sim.yaml`. For other arms, `scripts/gello_get_offset.py` prints offsets that you paste into the `PORT_CONFIG_MAP` dict in `gello/agents/gello_agent.py` (keyed by USB serial-by-id port).

**Control-loop safety.** Before free-running, launch code (`launch_utils.py` / `launch_yaml.py`) checks the leader↔follower joint delta and aborts if any joint is off by > ~1 rad, then ramps in over ~25 clamped steps. `move_to_start_position` interpolates the follower to `start_joints` on startup.

## Adding a robot

Implement the `Robot` protocol in a new `gello/robots/<name>.py`, then either add a YAML config with its `_target_` (YAML path) or wire it into `experiments/launch_nodes.py` + `PORT_CONFIG_MAP` (node path). Verify GELLO's kinematics match the target arm first.

## Other subsystems

- `gello/factr/` — FACTR force-feedback **gravity compensation**, self-contained; YAM sim + hardware. Requires a URDF path set in the YAML (`python gello/factr/gravity_compensation.py --config configs/yam_gello_factr_hw.yaml`).
- `gello/data_utils/` — demo recording (`SaveInterface`, `keyboard_interface.py`) and post-processing (`demo_to_gdict.py`, `format_obs.py`).
- `gello/dynamixel/driver.py` — low-level Dynamixel driver with retry logic and a fake fallback (`use_fake_fallback`) so configs can run without hardware attached.
- Other agents: `quest_agent.py` (Oculus Quest), `spacemouse_agent.py`.

## Gotchas

- **CAN arms (YAM)** need udev rules mapping the CAN serial to `can_left`/`can_right`; run `sh scripts/reset_all_can.sh` if the bus wedges (see README "CAN Configuration").
- **Dynamixel permission errors** ("failed to detect offsets") usually mean the user isn't in the `dialout` group: `sudo usermod -aG dialout $USER`, then re-login.
- If a joint moves the wrong way, invert that joint's sign in the config `joint_signs` (or physically reverse the servo) — don't patch it in code.
- ZMQ servers are started as background threads with cleanup handlers; an ungraceful kill can leave a socket bound ("address in use") — the launchers register `atexit`/signal cleanup to avoid this.
