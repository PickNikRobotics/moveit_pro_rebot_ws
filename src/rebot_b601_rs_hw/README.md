# reBot B601-RS physical backend

`rebot_b601_rs_hw` is the MoveIt Pro 10.x / ROS 2 Jazzy configuration that drives the stock Seeed reBot B601-RS arm and its native jaw over SocketCAN. It inherits the stock model, planning setup, controllers, and Objectives through `rebot_b601_rs_sim`, then selects `robstride_hardware_interface/RobstrideHardware` and wall time.

The physical configuration launches the thermal guard and stock Gemini 305 wrist-camera launch. It has no simulated sensor or simulation-only controller. JTAC owns all seven position interfaces; the standalone gravity controller owns the six arm effort interfaces.

Complete the [reBot B601-RS hardware setup guide](https://docs.picknik.ai/hardware_guides/robot_arms/rebot_b601_rs_hardware_setup_guide/) before using this package on hardware. It covers mounting, wiring, host SocketCAN, USB permissions, commissioning, and a torque-disabled inspection.

The arm has no brakes. HOME, folded on its built-in stops, is the stock configuration's only measured torque-off rest pose; that bench evidence is not certification, and elsewhere the unbraked arm can fall. Activation probes positions with Stop frames that can release torque left by an earlier deployment, so support the arm at verified HOME before activation or restart.

A software stop or Runtime exit is not power isolation. Validate and use the installation's independent power-isolation procedure before physical motion. Return to a supported HOME pose under power before normal shutdown; the arm can remain rigid after the Runtime stops until motor power is cut.

Do not use the installed RobStride vendor CLI on an enabled motor. Its controller context can disable the motor when it exits. Use the owning MoveIt Pro driver, and do not run a competing motion or gain writer while the arm is enabled.

This is a software integration, not physical acceptance. Commissioning still requires separately authorized recovery checks. Package tests, mock hardware, and MuJoCo do not certify physical safety, recovery, torque-off, or motion.

## Quick start

Start with the arm supported at verified HOME and the host CAN interface prepared as described in the setup guide. Torque-enabled steps require a commissioned arm.

1. Build from the workspace root:

   ```bash
   moveit_pro build --user-workspace "$PWD" user_workspace
   ```

2. For a new or rebuilt arm, make a torque-disabled inspection the first physical action; skip this step only for an already commissioned arm. Create a child configuration with this override, rebuild it, and launch it in place of the stock package. Inspect motor IDs, zero, joint signs, limits, and fault state before enabling torque. This selects only the startup state; do not run motion Objectives during the inspection.

   ```yaml
   based_on_package: rebot_b601_rs_hw
   hardware:
     robot_description:
       urdf_params:
       - torque_enable: "false"
   ```

   ```bash
   moveit_pro run --user-workspace "$PWD" --config-package <child_config_package> --headless
   ```

3. Only for a commissioned arm (after the step 2 inspection passes and commissioning per the setup guide is complete), stop any inspection Runtime and launch the stock physical configuration, which enables torque by default, without `--instance` so the Runtime can see host SocketCAN:

   ```bash
   moveit_pro run --user-workspace "$PWD" --config-package rebot_b601_rs_hw --headless
   ```

4. Connect the separately installed MoveIt Pro Desktop App to the Runtime. Before stopping the Runtime after physical motion, finish or cancel every trajectory, teleoperation session, and queued motion, then run **Relax at HOME**. If it fails, torque stays on; do not force torque off away from HOME.

A named instance does not expose the host CAN interface, and mounting `/dev` does not change that. `can_interface` defaults to `can0`; configure it at 1 Mbit/s with `txqueuelen 1000`, and reapply host configuration after an adapter replug. Override `can_interface` explicitly for a different bus. Motor IDs 1–7 and host/master ID 253 must match the arm.

## Configuration reference

| Source | Purpose |
| --- | --- |
| `config/config.yaml` | Selects `hardware_interface: real`, `arm_control_mode: motion`, arm effort commands, wall time, the physical driver launch, JTAC, and the gravity controller. |
| `../rebot_b601_rs_mock/description/rebot.urdf.xacro` | Defines inherited RobStride parameters including `can_interface`, `torque_enable`, motor IDs, gains, thermal thresholds, and velocity deadbands. |
| `config/relax_safe_poses.yaml` | The sole source of HOME positions, tolerances, and stillness limits used by guarded torque-off and generated HOME resources. |
| `config/wrist_camera.yaml` | Enables the optional wrist camera and defines its serial-selection and color-stream settings. |
| `description/rebot.urdf.xacro` | Adds the nominal wrist-camera frame. A child configuration overrides `wrist_camera_color_optical_xyz` and `wrist_camera_color_optical_rpy` after hand-eye calibration. |

The physical driver defaults to MIT spring mode and requires fresh measured positions before activation. Do not treat stock gains, joint allowances, or the nominal gravity model as calibration for a different arm. Keep per-unit measurements and fitted gravity gains in a child configuration.

| Event | Configured behavior |
| --- | --- |
| Clean deactivation | Reachable motors hold their measured targets. |
| Process exit | Closing the bus does not send Disable. `hold_torque_on_deactivate: true` is paired with `motor_can_timeout_ms: 0` so a motor watchdog does not release torque after the bus closes. |
| Joint loss or fault | `freeze_on_joint_loss: true` latches a freeze, holds reachable joints, and ignores later controller commands. A fault reset alone does not rejoin the motor or resume motion. |

The stock joint allowances are J2/J3 lower allowances of -0.02/-0.01 rad, a J3 upper allowance of 4.181336912266 rad, and a J7 feedback allowance of -0.15 to 6.10 rad ([J7/J3 evidence and safe nominal targets](../../README.md#jaw-feedback-allowance)). The shared arm/jaw path tolerance is `0.20 rad`, and J2 `max_feedforward_effort` is 18 Nm; the [model notice](../rebot_b601_rs_mock/description/NOTICE.md) records their provenance. Feedback allowances are not motion targets or permission to increase jaw travel. Motor status and fault telemetry remain available through the pinned driver's `~/robstride_state` topic and services.

### Controllers

| Controller | Role on hardware |
| --- | --- |
| `joint_trajectory_admittance_controller` (JTAC) | Starts active and owns all seven position interfaces. It receives trajectory, waypoint, gripper, and measured-pose anchor goals. |
| `gravity_compensation_controller` | Starts active beside JTAC and owns arm effort interfaces for `joint1`–`joint6`. It uses the nominal `base_link` → `gripper_end` model, unit gains, zero offsets, and the native-finger payload. |
| `joint_velocity_controller`, `gripper_joint_velocity_controller`, and `velocity_force_controller` | Start inactive and are selected by Teleoperate. Controller switching leaves one owner per command interface. |
| `leader_position_controller` | Declared but inactive unless a leader-enabled child configuration selects it. |

The controller manager runs at 100 Hz. The gravity controller does not supply position holding, damping, a stop policy, or a new torque limit. Hardware feedforward remains bounded by the driver's configured cap and SDK wire range; commanded effort does not prove delivered effort.

## Measured-velocity deadband

The real RobStride backend applies `velocity_deadband` per ros2_control joint. A measured joint-frame velocity below its threshold reports as exactly `0 rad/s`; a value at or above the threshold is unchanged. Position, effort, and commands are unchanged.

This removes standstill noise that can seed a new Pose Jog stream, but it also hides real motion below the threshold. Mock and MuJoCo do not receive this driver-only parameter.

| Joint | `velocity_deadband` (rad/s) |
| --- | --- |
| `joint1` | 0.26 |
| `joint2` | 0.26 |
| `joint3` | 0.28 |
| `joint4` | 0.14 |
| `joint5` | 0.14 |
| `joint6` | 0.14 |
| `joint7` | 0.13 |

Do not reuse these values for another arm or change one without measuring that installation's standstill feedback and checking every measured-velocity consumer. Change the real-only `velocity_deadband` argument in `../rebot_b601_rs_mock/description/rebot.urdf.xacro`, rebuild every affected hardware configuration, run its configuration tests, and restart the physical backend.

## Gemini 305 wrist camera

The [setup guide](https://docs.picknik.ai/hardware_guides/robot_arms/rebot_b601_rs_hardware_setup_guide/) covers Gemini 305 mounting, host udev setup, bring-up, and troubleshooting. The physical camera launch probes USB device `2bc5:0840` once per Runtime start and leaves the arm backend available when the camera or driver is absent.

`config/wrist_camera.yaml` defaults `enable_wrist_camera: true`, `wrist_camera_serial_number: ""`, and a color-only `1280×800` MJPG / 10 Hz stream under `/wrist_mounted_camera`. Set `enable_wrist_camera: false` to skip the probe and driver, then rebuild and restart. Set a serial only on a host with multiple cameras. Attach or reconnect a camera before restarting because the probe does not repeat. Mock and MuJoCo never include this launch or camera frame.

Use `orbbec_camera` 2.10.6 or newer. This workspace pins `OrbbecSDK_ROS2` to v2.10.7 because older drivers label the Gemini 305's eight-term distortion as `plumb_bob`, which stock hand-eye tools reject. Keep the published distortion coefficients; do not truncate them to five terms.

The stock `gripper_end` to camera-optical-frame transform is a nominal CAD estimate, not a calibrated mount. Override `wrist_camera_color_optical_xyz` and `wrist_camera_color_optical_rpy` in a child configuration before using this frame for measured perception or motion, then rebuild and restart. The camera frame has no body, collision, or inertial geometry.

`orbbec_camera` registers `/wrist_mounted_camera/export_config_json` and `/wrist_mounted_camera/set_bag_recording`, which can write caller-selected paths as the driver user. The driver cannot disable them, so run this configuration only on a trusted robot network and DDS domain.

## Relax-safe poses and Relax at HOME

`/robstride_hardware_interface/engage` and `/robstride_hardware_interface/relax` are `std_srvs/Trigger` services.

| Service | Contract |
| --- | --- |
| `engage` | Checks measured bounds and health, seeds the hold at the measured pose without a step, then reports the maximum step. Every top-level physical arm-motion entry uses **reBot Engage Arm**: engage, make JTAC the arm owner, and restore spring gains. A refusal fails before a controller switch or motion. |
| `relax` | **Relax at HOME** first ends a gravity-comp float, returns HOME under power, waits for stillness, checks leader idle, then requests guarded torque-off. A float sags out of the HOME box, so the Objective restores spring gains before HOME. |

Finish or cancel all trajectory, teleoperation, and queued motion before Relax at HOME. The driver checks command stillness but cannot inspect Objective or action queues. A failed HOME, idle check, or relax request fails the Objective and never falls back to `set_torque false`.

The driver admits relaxation only when all seven measured joints, including the jaw, match a named safe pose within `tolerance_rad`, have fresh fault-free communication, meet position-span and velocity stillness checks, and are within measured bounds. Success disables all motors while the driver and telemetry remain running. Relax is not a safety-rated protective stop or power isolation.

Custom motion after relaxation must engage explicitly; relaxation does not authorize it to command motion. In a leader-enabled configuration, `reBot Check Leader Idle` fails closed when the bridge is absent, following, prepared to follow, or recovering HOME.

`config/relax_safe_poses.yaml` has `version: 1` and a `relax_safe_poses` list. Each entry defines exactly `joint1`–`joint7` in motor-frame radians with `position_rad`, `tolerance_rad`, and positive stillness limits. HOME is first: zero targets, `0.08 rad` tolerances, a `0.3 s` / `0.005 rad` position-span window, and a `0.01 rad/s` velocity bound. These are admission bounds, not command targets.

The build derives `Zeroed Rest`, SRDF `zeroed_rest`, and generated HOME XML from this file. The `relax_safe_poses_file` Xacro argument can relocate the same installed snapshot; it does not make a driver-only HOME override. Rebuild affected configurations and restart after changing it. Review an existing user `waypoints.yaml` `Zeroed Rest` entry, or archive that file so Runtime recreates it. Do not redefine HOME in the waypoint editor or edit generated XML independently.

### Generated Objective library

The build generates `return_rebot_leader_home.xml` and `relax_at_home.xml` from their `.xml.in` templates. It installs them in the read-only `rebot_b601_rs_hw_generated_objectives` library at `share/rebot_b601_rs_hw_generated_objectives/objectives`, which `config/config.yaml` lists in `objective_library_paths`.

Runtime links the built files into `~/.config/moveit_pro/$MOVEIT_CONFIG_PACKAGE/objectives/`; no manual materialization is needed. Rebuild and restart after changing a template or the safe-pose file. Do not edit, clone over, or save the generated XML in the Desktop App.

### Add a relax-safe pose

1. Obtain separate authorization for a measured torque-off settle test of that exact pose. Plan and collision-check it in the twin first; a waypoint, CAD geometry, or simulation result does not show that an unbraked arm can support itself.
2. Record all seven motor-frame positions, load, tool, cable conditions, movement while torque is off and settling, communications and fault state, and supported recovery/engage results. Keep people clear, verify the independent stop and support procedure, and do not reuse HOME's result for another pose.
3. Add a unique entry after HOME with all seven measured joints and justified positive tolerances and stillness limits. Do not widen limits or weaken checks to admit a pose that drops, drifts, or cannot re-engage safely.
4. Rebuild affected packages, run strict configuration and generation tests plus mock/twin Objectives, then use the separately approved commissioning procedure before physical use. Do not add an untested placeholder pose.

The existing HOME result is not certification for another installation, payload, zero, or added pose. Fake-service and MuJoCo checks do not authorize real torque-off, engage, CAN, USB, or arm motion.

## Thermal recovery

The physical launch includes the thermal guard; mock and MuJoCo do not. The RobStride driver latches a trip at `100°C` and refuses new activation and torque-enable requests while latched. Cooling alone does not clear the latch.

All motors must report below `75°C`, and a fresh stationary-HOME recovery attestation with all motors off is required. A trip received when every motor is already off remains off; the guard does not request HOME or torque enable.

For a new trip with fresh, healthy feedback from enabled motors, the guard makes JTAC active, anchors the measured seven-joint pose, restores configured arm `kd` then `kp` through `/robstride_hardware_interface/set_data_to_robstride`, cancels active work, returns HOME, verifies stationary HOME, and turns torque off through the owning driver.

A failed anchor, reference check, gain request, cancellation, HOME, or verification leaves the latch set and never disables away from HOME. Gain acknowledgements mean the driver queued a write, not that a motor read back an atomic update; requests are not retried or rolled back. Do not run another motion or gain writer during recovery.

The guard uses the internal, non-runnable **Return reBot Leader Home Under Power** tree after its all-enabled health preflight; it does not call engage while the thermal latch is set. This sequence is integrated software, not physical recovery or no-snap certification. See [source provenance and limitations](docs/source-provenance.md).

## Objectives and operating modes

| Objective or mode | Behavior and operating rule |
| --- | --- |
| **Return reBot Leader Home** | Engages first, keeps torque on, holds the jaw during the arm legs, waits 0.5 seconds at HOME, notifies the optional leader, then attempts the configured HOME jaw target. The notification and close are best effort, so a successful HOME result alone does not prove the jaw closed. |
| **Relax at HOME** | Uses the guarded path above. Mirror requests it automatically only after successful HOME recovery. |
| **Teleoperate**, **Move to Raised**, and **Move to Rest** | Engage, assign JTAC, and restore spring gains before moving. Teleoperate uses mesh collision checking with no added padding. Validate clearance on the installed arm. |
| **Start Gravity Comp** | Engages, anchors the measured pose, makes JTAC the arm owner, and sets damped float gains for `joint1`–`joint6`. It retains torque and keeps gravity compensation active. Use only with an attended, thermally protected arm. |
| **Stop Gravity Comp** | Anchors the measured pose and restores spring gains. It retains torque; it does not move HOME or disable motors. Keep the arm supported and still while switching. |
| **Record reBot Motion** | Records hand-guided J1–J7 motion to `<recordings_folder>/<motion_name>.yaml`. The folder must already exist, be absolute and mounted into the Runtime, and cannot use `~` or `$HOME`. |
| **Replay reBot Motion** | Engages, checks the recording against the current planning scene, plans to its first point, replays its recorded timing, and holds spring gains at the final point. It never returns HOME or relaxes. |

`motion_name` is required; an existing name fails before floating unless `overwrite` is true. During recording the jaw stays spring-held. Stop recording restores spring gains and saves the recording; Discard, a refused step, or a failed save restores spring gains and saves nothing.

Use **Stop recording** or **Discard**, not the Objective Stop button. Stopping the Objective leaves float active until a later reBot motion Objective engages. An empty Runtime text field arrives as `null` and is refused for a name or folder.

See [gravity-mode details](docs/gravity-modes.md) and the [behavior reference](docs/rebot-behaviors.md) for controller ordering, gains, and limits.

## Optional Star Arm leader

The Star Arm 102 leader is off by default. A stock configuration starts no bridge, lists no leader Objectives, loads no leader Behavior, and does not spawn `leader_position_controller`. For wiring, calibration, operation, and safe shutdown, use the [Star Arm leader-follower demo](docs/leader-follower-demo.md).

A leader-enabled child of `rebot_b601_rs_hw`, `rebot_b601_rs_sim`, or `rebot_b601_rs_mock` needs this configuration, then a rebuild and Runtime restart:

```yaml
ros_global_params:
  rebot_leader_enabled: true
  # Optional: rebot_leader_port (default /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0)
  # Optional: rebot_leader_calibration_file (absolute or relative to this package share)
ros2_control:
  controllers_inactive_at_startup:  # Replaces the inherited list; retain its entries.
    - leader_position_controller
    - joint_velocity_controller
    - gripper_joint_velocity_controller
    - velocity_force_controller
objectives:
  behavior_loader_plugins:
    rebot_leader:
      - rebot_b601_rs_hw::RebotLeaderBehaviorsLoader
  objective_library_paths:
    rebot_leader_objectives:  # List after the stock library to replace no-leader subtrees.
      package_name: rebot_b601_rs_hw
      relative_path: leader_objectives
```

The physical driver launch already includes `launch/rebot_leader.launch.py`. A mock or MuJoCo child also needs `hardware.additional_driver_launch_file` with package `rebot_b601_rs_hw` and path `launch/rebot_leader.launch.py`; Mirror calls the real driver's `engage` service first, so it runs only on the physical backend.

Setting `rebot_leader_enabled` alone controls only the device launch. The leader Objective library replaces the stock no-leader subtrees. A child derived from a leader-enabled configuration that drops the leader must put the stock `objectives/` definitions of both `reBot Check Leader Idle` and `reBot Notify Leader Home` in its last Objective library.

| Setting | Default and constraint |
| --- | --- |
| `rebot_leader_enabled` | YAML `true` or `false` only; any other value fails launch. |
| `rebot_leader_publish_rate` | 100 Hz; allowed range 20–100 Hz. |
| `rebot_leader_engage_speed_rad_s` | `0.2 rad/s` for `joint1`–`joint6`. |
| `rebot_leader_engage_jaw_speed_rad_s` | `1.0 rad/s` for `joint7`. |
| `rebot_leader_engage_max_offset_rad` | `0.6 rad` arm-only gross-mismatch gate. |

`rebot_leader_tune.py --apply` writes only volatile jaw-torque and J4-speed settings from `config/rebot_leader_tuning.yaml`. Use it only at healthy HOME with every motor off, never during following, and never to override a mechanical limit.

### Mirror reBot Leader engage

Mirror requires fresh leader and follower feedback, a native collision scene, healthy controller handoff, and reBot at HOME. It engages at the measured follower pose, assigns JTAC, restores spring gains, then eases each joint toward the live leader target while every published target receives native FCL path checking.

Keep the leader near HOME and still during this transition. Do not move reBot by hand to match it. A gross arm mismatch above `rebot_leader_engage_max_offset_rad` refuses; the jaw still obeys native limits and collision checks but has no alignment gate.

After the ramp reaches `0.02 rad` on every arm joint and `0.05 rad` on the jaw, it blends the command offset for 0.5 seconds, then follows directly without an engage-speed cap. These bounded-engage values are not a direct-follow speed limit, safety rating, or physical acceptance for another installation.

A Stop, clutch, stale feedback, collision refusal, timeout, or lost Objective heartbeat stops following and starts HOME recovery. After successful HOME, the bridge requests Relax at HOME once. A failed HOME or refused relax leaves torque on; do not disable torque away from HOME. USB recovery, a cleared fault, successful HOME verification, calibration re-zero, and reader respawn never auto-start Mirror.

## Troubleshooting and validation

| Symptom | Check |
| --- | --- |
| Physical launch cannot see CAN | Use the host-network launch without `--instance`. Confirm the configured bus name, 1 Mbit/s, and `txqueuelen 1000`; reapply host CAN setup after an adapter replug. |
| Camera did not start | Confirm device `2bc5:0840`, the host udev rule, `enable_wrist_camera`, and that `orbbec_camera` is built. The probe runs only at startup, so restart after a USB change. A `2bc5:0841` device needs a workspace change before it can be the stock wrist camera. |
| Camera is detected but cannot open | Confirm `/etc/udev/rules.d/99-obsensor-libusb.rules`, then unplug and reconnect the camera so udev applies it before restarting the Runtime. |
| Relax is refused | Finish or cancel every active and queued movement, then check the named safe pose, all seven measured joints, fresh fault-free communication, stillness, and leader-idle state. A refusal intentionally leaves torque on. |
| Thermal latch remains set | Cool all motors below `75°C`, follow the supported stationary-HOME recovery with all motors off, and do not bypass the driver or run another gain writer. |
| Joint loss or fault | The driver freezes reachable joints. A fault reset alone does not restore command authority; use the supported recovery procedure with an operator. |

[Virtual CAN qualification](docs/vcan-qualification.md) tests the driver and this package's controllers against seven fake motors on `vcan`; it also records bench timing and watchdog settings. These checks do not perform or certify physical CAN, USB, activation, torque-off, or arm motion.

Before physical use, verify timestamps, all seven measured positions, mode and fault telemetry, controller claims, actual stop behavior, and reduced-scale motion with an operator present. To restore a prior deployment, use its matching workspace commit and recursively update submodules; do not substitute an older SDK pin without rechecking fault decoding and driver compatibility.
