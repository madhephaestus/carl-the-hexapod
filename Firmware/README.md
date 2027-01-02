# CaDoodle micro:bit firmware

These templates target micro:bit V2 boards. The Joystick:bit board computes robot kinematics; each WuKong board receives motor targets for one CaDoodle controller and returns its accelerometer and compass readings.

## Export from RobotLab

1. Open the doodle and finish configuring its robots, controllers, links, and calibration.
2. Open **RobotLab → Firmware**. CaDoodle copies these templates and generates the configuration from the current robot model.
3. Use **Open folder** or **Thonny** to inspect the export. There is exactly one top-level project per programmable device under the doodle's `Firmware` directory. For a robot with two WuKong boards, export produces three projects:

   ```text
   Firmware/
     Controller/
       main.py
       controller.json
       ...controller modules...
     <robot-operation>-<first-board-operation>-Robot/
       main.py
       receiver_config.json
       ...receiver modules...
     <robot-operation>-<second-board-operation>-Robot/
       main.py
       receiver_config.json
       ...receiver modules...
   ```

There is one global `Controller` project for the joystick, not one per robot. Every WuKong board has its own receiver project, including when several boards belong to one robot. No intermediate `robot_config.json` is required.

The controller configuration contains every robot in the doodle, on separate radio channels. Each receiver configuration identifies its robot and controller board. A limb can span more than one receiver: board identity and board-local channel are both preserved.

Opening the tab regenerates JSON. Unedited copied Python files matching a recorded historical template checksum are upgraded automatically; modified files are preserved. To adopt revised templates for a modified file, back up your edits and remove the corresponding copied Python file before exporting again. Re-export and redeploy all configuration files after adding or removing robots; radio channel assignments follow the sorted robot-operation names.

## Load through Thonny

1. Connect a micro:bit V2 by USB and select Thonny's **MicroPython (micro:bit)** interpreter and its serial port. Install compatible micro:bit MicroPython firmware if needed.
2. For the Joystick:bit transmitter, upload all files from the exported `Controller` folder to the micro:bit filesystem. Keep the `main.py` and `controller.json` names.
3. For each WuKong receiver, upload the files from its own `<robot-operation>-<board-operation>-Robot` folder. Keep the `main.py` and `receiver_config.json` names. Use the correct board's configuration, even when several boards belong to one robot.
4. Restart the boards. Test with the robot supported and the motors unloaded before operating it on the ground.

Each device has its own **Thonny** button in the Firmware tab. Click the button labeled with that device folder to open its standalone project in a separate Thonny profile. The two-board example has three buttons: one for the joystick controller and one for each receiver. Select the micro:bit interpreter in that window. If Thonny is unavailable, install it and make its executable available on `PATH`; a custom installation can use the application property `-Dcadoodle.thonny.executable=/path/to/thonny`.

Stock micro:bit V2 MicroPython does not enable the native `json`/`ujson` module. Each project includes `jsoncodec.py`: it uses a native decoder when available and otherwise a bundled pure-MicroPython decoder, with no dependencies or evaluation of JSON as code. Both file and inline configurations use this helper; keep it beside `config.py` when uploading.

Micro:bit MicroPython supports files. If a particular installation cannot access configuration files, put the same JSON text into `INLINE_CONFIG` in that board's `main.py` instead of `None`. Do not replace it with a Python dictionary.

## Controls

- micro:bit **A** enables the selected robot's supported walking driver.
- micro:bit **B** disables walking commands.
- Joystick:bit **C** selects the next robot while walking is disabled.
- Joystick vertical movement commands forward/backward velocity; horizontal movement commands yaw.

The default adapter uses 20 mm/s linear speed, 30 degrees/s yaw, and a normalized 0.1 deadband. These are explicit joystick settings, not an automatic translation of arbitrary desktop controller scripts. Override them with `drive.joystick` in the generated configuration when experimenting; exporting again replaces generated JSON.

The runtime initializes its model from each limb’s required `initial_joints`, exported from the SDK current joint vector in engineering degrees (revolute) or millimeters (prismatic), ordered like `links` and `dh`. Loading or selecting a robot sends no motor commands; this pose describes the exported model, not a measured physical pose. It tracks commanded positions, not measured servo feedback. Disabling walking stops new commands; it does not remove servo power. Manually issued continuous-motor speeds remain latched until replaced with zero. Button B is not an emergency stop; use the hardware power switch to disconnect actuators.

## Supported control path

The controller includes flat modules corresponding to Bowler's `TransformNR`, `DHLink`, `DHParameterKinematics`, calibrated `AbstractLink`, Carl's `scriptJavaIKModel`, and `DynamicWalking`/`WalkingDriveEngine`. The walking implementation uses a cooperative clock instead of desktop worker threads.

Automatic walking export supports the configured Carl `WalkingDriveEngine.groovy` with leg-only, three-revolute-joint chains using its supported yaw/shoulder/elbow geometry. It includes the Prolific Gyrocopter example's four three-joint legs, modified DH dimensions and mounting frames, and twelve servos split across two controllers. The solver also provides the one-axis Carl branch for explicit joint/limb commands.

Custom Groovy solvers and drive engines are not translated automatically. Wheels, arbitrary appendage control, the four/six-axis solver branches, follower mobile bases, and parallel mechanisms are outside the enabled walking configuration. Unsupported drive configurations are marked unavailable instead of silently using a different gait. Parallel and follower configurations are rejected by the exporter.

The WuKong receiver supports eight positional servo outputs and two signed motor outputs. It applies the exported hardware-unit limits. Radio commands are addressed by robot and controller identity; radio group/channel separate robots. The protocol is not authenticated or encrypted, so use it only in an appropriate local test environment.

## Sensors and hardware verification

Telemetry carries the built-in accelerometer in milligravity and the compass heading, or `-1` when the compass is uncalibrated. micro:bit V2 has no built-in gyroscope. The runtime does not invent angular-rate feedback or silently feed compass headings into Bowler's gyro-based head/tail logic.

The Python drivers implement the Joystick:bit pin assignments and WuKong I²C commands directly, based on the linked MakeCode packages:

- https://makecode.microbit.org/pkg/tinkertanker/pxt-joystickbit
- https://makecode.microbit.org/pkg/elecfreaks/pxt-wukong

MakeCode packages cannot be imported into MicroPython. This is a separate Python implementation of their hardware interfaces.

Host tests cover routing, packets, calibration, IK and the example walking lifecycle. They do not establish the maximum number of robots that fit in micro:bit RAM, real-time performance, radio reliability, or physical motor behavior. Validate those on your boards before relying on the robot's motion.

## Examples and development tests

`examples/controller.json` and the board-specific receiver configurations demonstrate the Prolific Gyrocopter geometry. They are examples; generate configurations from your own doodle for deployment.

Run the host tests from this folder with:

```sh
python3 -m unittest discover -s tests -v
```

The templates belong in this robot repository. CaDoodle's Java exporter collects them through controller firmware metadata, using this `Firmware` folder as the default for its Micro:BIT ElecFreak controller type. No Python firmware is embedded in the CaDoodle application sources.

## Source template layout and exporter contract

The firmware metadata resolves this `Firmware` directory, not an individual Python file. The exporter copies the entire `Controller/` or `Robot/` template subdirectory into the corresponding device project, excluding tests and Python caches, and writes the generated JSON beside `main.py`. The source layout is:

```text
Firmware/
  Controller/     # standalone joystick project; all DH, IK and walking code
    main.py
    controller.py
    ...
  Robot/          # standalone WuKong project; targets and sensor telemetry only
    main.py
    receiver.py
    wukong.py
    config.py
    protocol.py
    jsoncodec.py
  examples/       # sample JSON; not copied into device projects
  tests/          # host-only; not copied into device projects
  template-history.json  # historical source checksums; not copied into projects
```

Both template directories are flat, complete MicroPython projects. They have no imports from the parent directory or from each other. `protocol.py` and `jsoncodec.py` are deliberately duplicated byte-for-byte; update both copies when changing either helper. Each project has its own role-specific `config.py`, with small validation helpers duplicated locally. The controller has exactly fifteen Python modules and the receiver has exactly six (`main`, `receiver`, `wukong`, `protocol`, `config`, `jsoncodec`); its validator checks only addressing, board-local ports and hardware-unit limits. Calibration conversion, DH, IK and walking implementations exist only in `Controller/`.

Configuration filenames and top-level schema are `controller.json` (`schema_version`, `robots`) and `receiver_config.json` (`schema_version`, `robot`, `board`, `radio`, `servo_count`, `links`). Each robot includes the full supported kinematic model and each limb requires `initial_joints`: one finite, calibrated-range engineering value per link. Every robot link must occur in exactly one limb, so the complete initial state is known. Joint values remain engineering units in controller state; conversion to hardware targets occurs only when explicitly commanding movement (validation checks calibration without sending). Receiver links retain board-local channel and raw calibration limits; `robot` and `board` supply the radio addressing identities. All kinematics and walking run on the joystick; receivers only validate/apply target batches and return accelerometer/compass telemetry.

### Controller model inspection

`Controller.link_poses()` returns `{link_name: TransformNR}` for every link end in world coordinates, using the current engineering joint state. The frame composition is `robot.fiducial_to_global * robot.robot_to_fiducial * limb.base_transform * DH_product`; a limb's separately recorded global pose is not multiplied again. `DHParameterKinematics.getChainInFrame(joints, frame)` returns the ordered link-end poses in the supplied frame.

Each link also requires a finite homogeneous `fiducial_transform`. `Controller.link_fiducial_poses()` applies that marker transform after its link-end pose. Markers do not alter downstream link poses or the limb endpoint. These methods only inspect the model and send no commands. The exported initial state uses the SDK's current engineering joint vector, not a queued target vector. This reproduces the supported serial model; it does not add support for custom solvers, parallel mechanisms, follower bases, passive links, or slave actuators.

`template-history.json` records SHA-256 checksums of verified previous source templates, keyed by relative paths such as `Controller/main.py`. The exporter uses these to recognize unmodified older copies when updating projects; this metadata stays in the source firmware root and is not uploaded to a device.

Deployment tests import every module, including each `main.py`, in isolated subprocesses whose working directory is the corresponding project. Only micro:bit hardware modules and MicroPython clock functions are stubbed. A stock-like import test blocks both native JSON modules while importing the real entry points and validators and decoding the sample files and inline configurations. Decoder tests cover malformed input, trailing junk, control characters, Unicode surrogate pairs and exponent numbers. These are static/host compatibility checks, not physical-board verification. These tests also check shared-file equality, absence of kinematics on the receiver, and that the existing JSON examples validate. Host isolation is not proof of micro:bit memory capacity or hardware operation; the hardware limitations above still apply.
