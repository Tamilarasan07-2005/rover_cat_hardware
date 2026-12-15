# rover_cat_hardware: the simulation, running on the real rover

This package runs your Gazebo-tested autonomy (`rover_cat_autonomy`) on the real rover. It includes:

* **Jetson Docker stack.** All rover nodes run in two containers. They start on boot and need no `--privileged`.
* **udev rules.** The CAN adapter is always `/dev/rover_can`, the ESP32 is `/dev/rover_esp32` and the gamepad is `/dev/rover_joy`. `can0` comes up by itself whenever the CAN adapter is plugged in, so you never run `slcand` by hand again.
* **Joystick.** You drive with your existing teleop logic, and buttons start excavation automation, dump automation and full autonomy, as the rule book describes.
* **Laptop.** RViz, the virtual-map window and a Gazebo twin show the real rover. Real odometry and the marker pose move the simulated model, and the stream stays under the rule book's 4 Mbps limit.

```
rover_cat_hardware/
├── README.md                     ← this file
├── jetson/                       ← copy to the Jetson USB drive
│   ├── .env.example              laptop IP, Wi-Fi interface, ROS_DOMAIN_ID
│   ├── docker/                   Dockerfile (on top of your jetson_ros_humble:humble), compose, entrypoint
│   ├── udev/99-rover.rules       stable device names + CAN auto-start
│   ├── systemd/rover-can.service slcand + ip link up, started by udev
│   └── scripts/                  setup, build, start, stop, logs, shell, status, detect_devices, ...
├── laptop/                       ← on the laptop (native Humble, or the optional Docker)
│   ├── scripts/                  setup_laptop, start_laptop, check_link, rover_cmd, env.sh
│   ├── udev/                     /dev/rover_joy
│   └── docker/                   optional laptop container
├── firmware/esp32_bucket/        ← Arduino sketch for the ESP32 (actuator + servo)
├── ros2_ws/src/
│   ├── rover_cat_hardware/       ← NEW ROS package (nodes, launch, config, bench test)
│   └── rover_cat_autonomy/       ← your simulation package, copied UNCHANGED
└── logs/                         ROS logs from the containers
```

---

## 1. How it fits together

```
 LAPTOP (mission control)                    Wi-Fi (CycloneDDS unicast, domain 10)            JETSON (2 containers)
 ─────────────────────────                   ──────────────────────────────────              ─────────────────────────────────────────────
 gamepad ─► joy_linux ─ /joy ───────────────────────────────────────────────────────────►  rover_supervisor  (the ONLY /cmd_vel publisher)
                                                                                             ├─ MANUAL: your joystick teleop logic
 RViz  ◄── /tf /robot_description /odom /robot_pose /virtual_map /mission/path ──────────────  ├─ AUTO_DIG / AUTO_DUMP: sequences (same steps as the sim)
       ◄── /viz/camera/image/compressed  (2 Hz, 320 px JPEG) ◄─ telemetry_relay              ├─ AUTONOMY: forwards mission_controller
 map_viewer window ◄── /virtual_map /localization/status /mission/state                       └─ E-STOP latch
 Gazebo twin  ◄── twin_sync ◄── /robot_pose (/odom before the 1st fix), /joint_states       │ /cmd_vel                │ /bucket_*/cmd_pos (rad)
                                                                                              ▼                         ▼
                                                     camera container: realsense2_camera   robot_drive_node ─ can0 ─ 4x RS01   bucket_driver ─ USB ─ ESP32
                                                     /camera/camera/color, aligned depth,     │ /wheel_odom                       │ /bucket/state, /joint_states
                                                     imu ─► imu_rover_node ─ /imu/data_raw ─► rover_odom_node ─► /odom + TF odom→base_link
                                                     aruco_localizer (markers + /odom + gyro) ─► /robot_pose, TF map→odom, /localization/status
                                                     obstacle_mapper (aligned depth) ─► /virtual_map ─► mission_controller ─► /auto/cmd_vel, /auto/bucket_*
```

Points worth knowing:

* **Your code is reused unchanged.** `robot_drive_node`, `imu_rover_node`, `rover_odom_node` and the keyboard/joystick teleops are copied from det.txt as they were. The autonomy runs from your `rover_cat_autonomy` package: `mission_controller` and the planner are used unchanged, and the localiser and mapper are thin real-camera subclasses (section 7). Their topics and parameters for the robot are in `config/autonomy_hw.yaml`, and `mission_controller`'s outputs are remapped to `/auto/...` so that the supervisor decides who drives.
* **One driver at a time.** `rover_supervisor` is the only node that publishes `/cmd_vel` and the bucket commands. The joystick, the automation sequences and the mission can never fight over the motors.
* **Joystick on the laptop.** `/joy` travels over Wi-Fi, which suits the rule book's NLOS operation from the MCC. If `/joy` stops for 0.5 s in MANUAL, the rover stops. During automation and autonomy the rover keeps going, because those are hands-free and run entirely on the Jetson.
* **Loopback is always in the DDS config** (`entrypoint.sh`). If the USB Wi-Fi dongle drops in the middle of an autonomous run, the rover's own nodes keep talking to each other.

## 2. Joystick controls (Xbox / XInput layout via `joy_linux`)

| Control | Action |
|---|---|
| **RB (hold)** | Deadman. The rover only drives while you hold it. |
| Left stick up/down | Forward / reverse |
| Right stick left/right | Steer. You get an arc while driving (radius ≥ 0.8 m) or a slow spin with the drive stick centred. |
| D-pad up/down | Speed scale ±25 % |
| **LB (hold) + D-pad** | Manual bucket: up/down moves the lift, left/right moves the tilt |
| LB + A / X / Y | Bucket presets: travel / dig (lowered) / dump (raised and tipped) |
| **Y** | **AUTO-EXCAVATE** where the rover stands: lower, push 0.30 m in, curl, lift out of the sand, back out. Rule book: *Excavation automation*, 75 pts. |
| **X** | **AUTO-DUMP**: drive 0.51 m toward the berm, raise, tip, un-tip, back away, travel pose. Rule book: *Dump automation*, 50 pts. |
| **A** | **FULL AUTONOMY**: the simulation mission (find markers, survey, A* to the dig zone, dig, return, re-localise, dump, repeat). Rule book: *Travel / Full autonomy*, up to 600 pts. |
| **B** | E-STOP latch. Everything stops, in every mode. This is a software stop; the red COTS button on the robot is the real E-STOP the rules require. |
| Start | Clear the E-STOP latch |
| Back | Abort the automation or autonomy and go back to MANUAL |

Y, X and A **only work in MANUAL with RB released and the sticks centred**, so a button bumped while driving does nothing. After an automation finishes, the rover waits in MANUAL.

The same actions are available as services from a laptop terminal: `laptop/scripts/rover_cmd.sh auto_dig | auto_dump | autonomy | estop | clear_estop | abort`.

### Rule-book procedure for each automation

* **Excavation automation (Y).** Teleop into the excavation zone. Say out loud to the MCJ: *"going hands-free for excavation"*. Press Y and **don't touch anything** until `/rover/mode` shows `AUTO-EXCAVATE: complete`. The bucket is already lifted out of the sand at that point, which rule 4 requires. Then say *"going to remote control"*.
* **Dump automation (X).** Line up facing the berm **before the construction-zone line**, because control must be handed over before the robot enters the zone. Announce it, press X, hands off, and announce again when it completes.
* **Full autonomy (A).** You may teleop inside the start zone until the map window shows LOCALISED. Declare hands-free, press A, and touch nothing for the rest of the run if you're going for 600 pts. If an attempt fails, announce the failure *before* pressing Back or B.

If your pad's numbers are different, run it with `print_mapping:=true` (section 6) and edit `rover_supervisor` in `config/hardware.yaml`.

---

## 3. Setting up the Jetson (do this when you have it)

You need the Jetson from det.txt: Xavier NX, Docker data on `/mnt/usb`, and the working `jetson_ros_humble:humble` image. Nothing on the host's ROS 2 Foxy, JetPack or the old `jetson_robotics` folder is changed.

**Step 1: copy the package to the USB drive.** Do this from the laptop, or with a pendrive.
```bash
scp -r rover_cat_hardware thadam@10.160.43.242:/mnt/usb/
ssh thadam@10.160.43.242
cd /mnt/usb/rover_cat_hardware/jetson
```

**Step 2: check that the host has the CAN tools.** You already used `slcand`, so this should just print a path.
```bash
which slcand || sudo apt install can-utils
```

**Step 3: plug everything in and look at the devices.**
```bash
./scripts/detect_devices.sh
```
This prints every `ttyACM`, `ttyUSB` and `js` device with its vendor, product and serial number. Paste the output to me if you want the rules hard-coded.

**Step 4: one-time setup.** It asks before each system change.
```bash
./scripts/setup_jetson.sh
```
* It writes `.env` and asks for your laptop's IP.
* It installs the udev rules and `rover-can.service`, backs up anything it replaces, and lists `/dev/rover_*` at the end.
* It builds the image `rover_cat_hw:humble` on top of `jetson_ros_humble:humble`, then builds the ROS workspace.

**Step 5: check the device names.**
```bash
ls -l /dev/rover_*          # expect rover_can -> ttyACM0, rover_esp32 -> ttyUSB0 (or similar)
ip -br link show can0       # expect UP
```
If a symlink is missing, or one points at the wrong device (for example because the CAN adapter and the ESP32 use the same chip), write rules matched to each device's own serial number:
```bash
sudo ./scripts/detect_devices.sh --write    # asks "which one is the CAN adapter / ESP32?"
```

**Step 6: start the stack.**
```bash
./scripts/start.sh        # starts both containers; they also come back after every reboot
./scripts/logs.sh         # follow the logs (Ctrl-C to leave; the stack keeps running)
./scripts/status.sh       # devices, can0, containers, key topics and their rates
./scripts/shell.sh        # a ROS shell in the container: ros2 topic echo /rover/mode
./scripts/stop.sh         # stop it (stays off after a reboot until start.sh)
```

**Other commands you'll use:**
```bash
./scripts/set_laptop_ip.sh 192.168.1.20 && ./scripts/restart.sh   # new network (competition SSID)
./scripts/build.sh --ws        # after editing code
./scripts/restart.sh           # after editing config/*.yaml (symlink install, no rebuild needed)
./scripts/docker_cleanup.sh    # safe: dangling images + build cache only, asks first
./scripts/uninstall_udev.sh    # remove the udev rules / CAN service again
```

**IMU calibration.** At every start, keep the rover **still for about 5 s**. That is how long `imu_rover_node` takes to calibrate the gyro.

## 4. Setting up the laptop (Ubuntu 22.04 + Humble, native)

```bash
cd rover_cat_hardware/laptop
./scripts/setup_laptop.sh     # apt packages, joystick udev rule, ~/cyclonedds_laptop.xml, colcon build
./scripts/start_laptop.sh     # joystick + RViz + virtual-map window
./scripts/start_laptop.sh twin:=true    # ... + the Gazebo twin following the real rover
./scripts/check_link.sh       # ping, topics seen, bandwidth per topic
```
In any new terminal, run `source laptop/scripts/env.sh` before using `ros2` commands.

If you'd rather run the laptop side in Docker too, `laptop/docker/` has it: `xhost +local:docker && docker compose --env-file ../.env up`.

**Gazebo twin.** It is your simulation world with `rover_cat` placed at the real `/robot_pose`, which comes from the markers and odometry. Before the first marker fix, it uses `/odom` drawn from the start zone. The bucket follows the real actuator and servo. Gazebo is a viewer only here: nothing goes from Gazebo back to ROS, so its simulated camera, odometry and IMU can never reach the real robot.

**Bandwidth (rule book: ≤ 4,000 kbps on average).** RViz only shows light topics. At the defaults the camera JPEG at 2 Hz is about 0.3 Mbps, `/virtual_map` at 5 Hz about 0.7 Mbps, and TF, odometry and status are small. **Don't add raw `/camera/camera/...` images or point clouds to RViz on the laptop**; each one is 50–70 Mbps. `check_link.sh` shows what you are actually receiving.

## 5. ESP32 (bucket)

No ESP32 code existed, so `firmware/esp32_bucket/esp32_bucket.ino` is new. Flash it with the Arduino IDE (ESP32 board package plus the **ESP32Servo** library). Protocol (115200 baud, one command per line):

| Jetson → ESP32 | Meaning |
|---|---|
| `L <0-1000>` | Actuator target in permille of the stroke (0 = fully retracted) |
| `T <deg>` | Servo angle |
| `S` | Stop the actuator |
| `P` | Heartbeat (any line counts). With 1 s of silence, the actuator stops. |

| ESP32 → Jetson (10 Hz) | |
|---|---|
| `ST <pos> <servo_deg> <moving> <homed>` | Position, servo angle, whether anything is moving, whether the actuator is homed |

**Check these before powering the bucket**, because they are marked `ASSUME` in the files:
* Pins: actuator H-bridge IN1 = 25 (extend), IN2 = 26 (retract), EN = 27; servo = 13. Set `ACT_EN = -1` if your driver has no enable pin.
* `STROKE_MS = 8000` is the time for one full stroke. Measure it. The actuator has no position sensor, so the firmware **homes at power-up by fully retracting, which raises the bucket**, then estimates position from run time. If your actuator has a feedback potentiometer, set `USE_POT 1` and calibrate `POT_RETRACTED` / `POT_EXTENDED`.
* In `config/hardware.yaml` under `bucket_driver`:
  * `lift_permille_at_min/max`: the URDF says the bucket goes **up when the piston retracts**.
  * `tilt_center_deg`: the servo angle that matches the simulation's tilt = 0.
  * `tilt_sign`: flip it if "tip sand" lifts the lip instead.

To test the bucket on its own, use the joystick: hold LB and press the D-pad, or press LB+A, LB+X or LB+Y for the three presets. Watch the result with `ros2 topic echo /bucket/state`.

## 6. First drive, step by step (wheels off the ground first)

1. `./scripts/status.sh` should list `can0` UP and `/dev/rover_esp32`, and show `/odom` and `/imu/data_raw` at their rates.
2. On the laptop, run `start_laptop.sh`. `/rover/mode` should say `DEADMAN RELEASED` once `/joy` arrives.
3. **Check the joystick mapping:**
   `ros2 param set /rover_supervisor print_mapping true`, then `./scripts/logs.sh rover`. Press each control: the log prints `button[i]` and `axis[i]`. Compare them with section 2. Fix the indices in `config/hardware.yaml` if needed.
4. Hold RB and push gently. Check the wheel directions (`motor_signs`) and that the rover stops when you release RB.
5. **Measure `track_width`.** Right now it is the URDF's 0.546 m; your det.txt default was 0.40 m. Spin 360° and compare `/odom` yaw.
6. Bucket: try the presets (LB+A/X/Y), then press **Y** with the wheels still lifted and watch a full dig sequence.
7. On sand, try Y and X for real and tune the step values in `hardware.yaml → rover_supervisor` (the same names as the simulation's `autonomy.yaml`).
8. Before trying autonomy on the real arena, also see section 7:
   * Tape up the 5 markers and **measure every centre** into `config/arena_hw.yaml`.
   * Measure the camera position (`camera.mount_xyz`) from base_link to the **colour** sensor. `ros2 run tf2_ros tf2_echo camera_link camera_color_optical_frame` gives the offset inside the D455.
   * Re-measure the turning pivot with `rover_cat_autonomy/tools/estimate_rotation_center.py` and put it in `robot.rotation_center_x/_y`.
   * Then press A.

## 7. Real camera and real arena vs. the simulation

The autonomy logic is the same code as in Gazebo. What feeds it is set up for the real D455 and the rule-book arena.

**Configured for the real world**

| | Gazebo | Real rover (this package) |
|---|---|---|
| Camera driver | Gazebo sensors on `/camera/color`, `/camera/depth` | `realsense2_camera` on `/camera/camera/...`: colour plus depth **aligned to colour**, 640×480 @ 15 fps, IMU united (`camera.launch.py`) |
| Intrinsics | typed into `arena.yaml`; the sim even *rejects* camera_info because of a Fortress bug | the D455's own factory calibration from `camera_info` is **always used** (`perception_hw.py`). `arena_hw.yaml` is only a fallback. |
| Lens distortion | none (perfect pinhole) | **corrected** for marker corners and depth rays. The node tries no / forward / inverse Brown-Conrady correction on the first 15 marker frames and keeps the one with the smallest reprojection error (D455 firmware reports either model). The choice is logged and published on `/camera_model/distortion_mode`. |
| Depth noise | perfect | spatial and temporal RealSense filters on; crater threshold `h_crater −0.08` (bumpy real sand); the ground plane is fitted in every frame, so ±4° of chassis pitch and ±8 cm of height are tolerated; zero (no-return) pixels are ignored |
| Motion blur / lighting | n/a | the D455 colour sensor is global-shutter with auto exposure; fixes with reprojection error > 2.5 px are dropped; the mapper skips frames while turning faster than 0.7 rad/s |
| Odometry / yaw | DiffDrive + simulated gyro | your RS01 wheel encoders + D455 gyro (`rover_odom_node`); no compass anywhere, as the rules require |
| Arena zones | your world: **3.5 m** excavation zone (x ≥ 1.0) | **rule-book diagram: 2 m start, 5.5 m obstacle zone, 1.5 m excavation zone (x ≥ 3.0)**. In the sim layout, the robot would dig at x = 1.4, which on the real arena is inside the obstacle zone, and sand may only come from the excavation zone. `dig_x` is now 2.95: the bucket reaches into the zone, which Construction Protocol 8 allows, and the dig spots are denser in y. |
| TF | Gazebo | URDF `base_link → camera_link` (robot_state_publisher) + the RealSense driver's `camera_link → camera_*_optical_frame`; `odom → base_link` from `rover_odom_node`; `map → odom` from the localiser |

**Tested without hardware**
* `test/test_real_camera.py` renders the start-zone and pre-dump views at 640×480 and bends them with a D455-like lens (both models). Without correction the pose error is about 22 mm mean / 48 mm max. With the automatic correction it is about 10 mm / 23 mm, and the right model was picked both times.
* The same check through ROS: `aruco_localizer_hw` received a distorted image plus camera_info, picked the right model and localised to within 1 mm.
* The closed-loop mission simulator (`rover_cat_autonomy/test/sim_mission.py`) ran with `arena_hw.yaml` and the rule-book zones (`test/sim_mission_hw.sh`). From 2 start poses: **2 full cycles each, 0 collisions**, all 4 digs inside x ≥ 3.0, all 4 dumps inside the berm box (10–17 cm from target), pose error 6–8 cm mean. The first try with the sim's 5 dig spots got stuck after cycle 1 because the 1.5 m strip had no free spot left; the denser dig spots fixed that.

**Still simulation assumptions: measure these on the robot or at the arena**
1. **Berm and zone positions.** The rule-book diagram places the berm at "X m, Y m" from the corner: **the judges give it**. Before the run, set `zones.berm`, `mission.dump_x_candidates` and `dump_y` (bucket over the berm centre). Check the excavation line (`zones.excavation.x_min`, `dig_x`). The arena is only "approximately 9 × 5 m".
2. **Marker centres.** The layout was planned in the sim. Measure the real x, y, z of every marker after taping it up.
3. **Camera pose.** `camera.mount_xyz` / `mount_rpy` are URDF values. Measure base_link → the **colour** sensor (`tf2_echo camera_link camera_color_optical_frame` gives the offset inside the D455) and the real pitch. A 1° pitch error moves a marker fix by several cm.
4. **`robot.base_height`** (0.43 from the URDF). The localiser logs the height the markers imply; use that.
5. **Turning pivot** `rotation_center_x/_y`: measured in Gazebo. Re-measure with `tools/estimate_rotation_center.py`.
6. **Obstacle thresholds** `h_obstacle 0.08` / `h_crater −0.08`. If `/virtual_map` shows phantom obstacles on flat sand, raise them a little, or try `depth_preset:=3` (High Accuracy) in `camera.launch.py`.

## 8. What was tested, and what wasn't

**Tested here:** the whole Jetson node graph on a PC (Humble, x86), with no hardware. It used fake RS01 motors over a python-can bus, a fake ESP32 on a pseudo-terminal, a still fake IMU and a scripted joystick, and ran the real supervisor, drive node, odometry, bucket driver, localiser, mapper and mission. Run it yourself with `ros2_ws/src/rover_cat_hardware/test/bench/run_bench.sh`. **Result: 18/18 checks pass** (re-run after the camera changes below). These include manual drive with the deadman and speed scale, the full auto-dig (pushes 0.31 m and returns to within 1 cm), the full auto-dump, abort with Back, a button refused while driving, autonomy starting and its commands reaching the motors, and E-STOP stopping the mission. The telemetry relay produced 2 JPEGs per second. All launch files load, and the compose file validates.

**Not tested (no hardware here):**
* the Jetson image build on aarch64
* the RealSense camera and CycloneDDS over your Wi-Fi
* the udev rules and `rover-can.service` against the real devices
* the ESP32 sketch (it hasn't been compiled)
* the Gazebo twin and RViz (no display here)

## 9. Assumptions to confirm (also marked `ASSUME` in the files)

| What | Assumed | Where |
|---|---|---|
| CAN adapter USB ID | CANable 16d0:117e or STM32 VCP 0483:5740 | `jetson/udev/99-rover.rules`, or use `detect_devices.sh --write` |
| ESP32 USB chip | CP210x / CH340 / CH9102 / native 303a | same |
| ESP32 pins, stroke time, servo centre | see section 5 | `firmware/...ino`, `hardware.yaml` |
| `track_width` | 0.546 m (URDF) | `hardware.yaml` |
| `min_turn_radius` for the drive node | 0.35 m. Autonomy needs tighter arcs than your 0.8 m; manual driving keeps 0.8 m in the supervisor. | `hardware.yaml` |
| Camera | 640×480 @ 15 fps, colour + aligned depth + IMU, infra and point cloud off. IMU needs the RSUSB build in your image, which det.txt says you were doing; your topic list shows the IMU working. | `launch/camera.launch.py` |
| Network | Jetson `wlan0`, laptop `wlp0s20f3`, domain 10, laptop 10.160.43.108, Jetson 10.160.43.242 | `jetson/.env`, `laptop/.env` |
| Mission speed | `v_max 0.25`, `w_max 0.40`, `safety_stop 0.10` (a bit more careful than the sim) | `config/autonomy_hw.yaml` |
