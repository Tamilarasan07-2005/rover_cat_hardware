# rover_cat_autonomy

Autonomous **excavate → carry → dump → repeat** for `rover_cat` in the Caterpillar Autonomy Challenge
(Shaastra 2027) arena: ROS 2 Humble + Ignition Gazebo Fortress.

* **Where am I?** ArUco markers on the start-zone walls, fused with wheel odometry and the gyro.
* **What's around me?** The D455 depth camera builds a 2-D virtual map of boulders and craters as the robot drives.
* **How do I get there?** A* on that map, a footprint-aware check for the long bucket, and pure-pursuit driving.
* **What do I do there?** A state machine: dig in the excavation zone, re-localise in front of the start zone, dump on the berm.

---

## 1. Rule check: is the plan allowed?

| Part of the plan | Verdict | Rule (PS + change log, Oct 2026) |
|---|---|---|
| ArUco markers for localisation | ✅ allowed | Passive fiducials (ArUco, AprilTags) are explicitly allowed. |
| Markers "in different places" around the arena | ❌ **not allowed** | Obstacle zone, floor/ceiling, berm zone and arena walls are prohibited, **except the wall attached to the start zone**. The designated area is the start-zone perimeter frame (2 sides). |
| Markers on the start-zone walls | ✅ allowed, with limits | Top edge ≤ 60 cm, each ≤ 25 × 25 cm, one tag per marker, removable mounting (tape/clamps, no holes), placed in setup time, removed after the run. |
| How many markers | ⚠️ **use ≤ 5** | The PS says "no limit in the starting zone", but the change log keeps "only markers → max 5 across the arena". 5 satisfies both. **Confirm with the organisers before the event.** |
| Random spawn in the start zone | ✅ matches the rules | Random position, facing N/E/S/W; robot fully inside the start zone. |
| 2-D virtual map with obstacles from the camera | ✅ required for Travel Automation | Localisation + obstacle detection + path planning are exactly what the rules ask for. **Point-and-traverse is not allowed** (we re-plan on a live map). |
| Pre-loading boulder/crater positions | ❌ not allowed | "Teams are not permitted to … upload information about obstacle locations". The map starts **empty**; only the arena size and zones are known. |
| Using the walls for sensing | ❌ not allowed | Depth returns within 30 cm of a wall are dropped. The arena boundary is a virtual geofence from the known size. |
| Gyro / IMU | ✅ allowed | Only the gyro yaw rate is used. No compass / magnetometer anywhere. |
| Teleop inside the start zone to "lock" localisation | ✅ allowed | Travel Automation rule 1. Use `init_search:=false` if you prefer this. |
| Carrying sand with the bucket raised | ✅ required | No bulldozing. The bucket is lifted for every trip. |

Things to tell the judges (they ask you to explain your autonomy sensing):

1. Pose comes from the start-zone markers plus odometry and gyro (no compass).
2. Obstacles come only from the depth camera (above-ground = boulder, below-ground = crater).
3. Walls are never sensed: wall returns are discarded, and the boundary comes from the arena dimensions.

## 2. Marker placement (the "logic")

All markers are on the two start-zone wall segments: **north wall** y = +2.5, x ∈ [−4.5, −2.5] and **west wall** x = −4.5, y ∈ [0.5, 2.5].
Each is a 25 × 25 cm sheet with a 22 cm `DICT_4X4_50` marker, centre 45.5 cm high (top edge 58 cm).

| id | wall | centre (x, y) | why there |
|---|---|---|---|
| 0 | north | (−4.05, 2.50) | near the corner: seen from most start poses facing N or W |
| 1 | north | (−3.35, 2.50) | middle of the start zone, close range when facing N |
| 2 | north | (−2.65, 2.50) | east end: still in view when the robot faces NE/E-ish |
| 3 | west | (−4.50, 1.75) | close range when facing W from the start zone |
| 4 | west | (−4.50, 0.65) | as low as the segment allows: **the anchor for re-localising before each dump** |

Why this layout (`python3 tools/marker_coverage.py --compare`):

* **Start zone** (1800 legal random start poses, N/E/S/W): 56 % see a marker without turning, 99.9 % within a 90° turn, 98 % see ≥ 2 markers at some heading. Mean turn needed: 9°. All-north or all-west layouts manage only 33 % without turning and 82 % within 90°.
* **Return trip**: from the pre-dump spot north of the berm, facing the start corner, the camera sees **4–5 markers**. The rendered tests give a 9 mm mean fix error there. So every dump is done with a fresh fix, whatever drift built up in the excavation zone.
* **Excavation zone**: no fix is possible from there with any legal layout. The robot dead-reckons there (odometry + gyro) and re-locks on the way back.

![coverage](docs/marker_coverage.png)

The markers are built from plain boxes in the world file (white sheet + black cells), not a texture. That means no texture paths, no flipped or mirrored images, and the world file is self-contained.

## 3. What's in here

```
config/arena.yaml            arena, zones, YOUR marker positions, robot + camera geometry, mission spots
config/autonomy.yaml         node parameters
worlds/caterpillar_arena.sdf        your original world
worlds/caterpillar_arena_aruco.sdf  same world + the 5 markers (generated)
urdf/rover_cat.urdf          your URDF + an IMU on base_link (gyro only)
launch/sim.launch.py         Gazebo + random legal start pose (+ optional autonomy)
launch/autonomy.launch.py    bridge + 4 nodes
rover_cat_autonomy/core/     ROS-free logic (testable without Gazebo)
rover_cat_autonomy/nodes/    aruco_localizer, obstacle_mapper, mission_controller, map_viewer
tools/generate_aruco_world.py  re-generate the world after editing marker positions (checks the rules)
tools/marker_coverage.py       placement analysis / heat map
test/                          rendered-camera tests and a closed-loop mission simulator
```

```
 Gazebo (Ignition Fortress)                      ROS 2 (ros_gz_bridge)
 ─────────────────────────────────────────────────────────────────────────────────────────────
 D455 colour 15 Hz ─ /camera/color/image_raw ──┐
 IMU 50 Hz ───────── /imu (gyro z) ────────────┤►  aruco_localizer ── /localization/status (JSON) ─┬─► mission_controller
 DiffDrive 50 Hz ─── /odom (wheel speed) ──────┘   DR about the pivot point   /robot_pose          │     planner (A*, pivot-point paths)
                                                   + EKF + marker fixes        TF map→odom→base     │     pure pursuit (pivot point)
 D455 depth 15 Hz ── /camera/depth/image_raw ─────► obstacle_mapper ◄── /robot_pose, status        │     SAFETY GOVERNOR (every command)
                     (camera_info sanity-checked)   └─ /virtual_map (OccupancyGrid, 5 Hz) ──────────┘          │
                                                                                                    /cmd_vel ──► DiffDrive
 map_viewer ◄── /virtual_map, status, /mission/state, /mission/path         /bucket_lift|tilt/cmd_pos ──► JointPositionControllers

 test only:  /world/caterpillar_arena/dynamic_pose/info ─(own bridge)─► /gt/poses ─► gz_evaluator.py  (scores, never feeds back)
```

## 4. Build and run

```bash
cd ~/ros2_ws/src && unzip rover_cat_autonomy.zip        # next to your rover_cat package
cd ~/ros2_ws && colcon build --symlink-install --packages-select rover_cat_autonomy
source install/setup.bash
```

Needs `ros-humble-ros-gz` (bridge + sim), `python3-opencv` (ArUco is included in Ubuntu's build), `python3-yaml`, `python3-numpy`.
`cv_bridge` is **not** used, so a pip-installed OpenCV can't break it.

**All in one** (Gazebo, random spawn, autonomy, virtual map window):
```bash
ros2 launch rover_cat_autonomy sim.launch.py autonomy:=true
```

**Or separately** (e.g. you keep your own Gazebo launch):
```bash
ros2 launch rover_cat_autonomy sim.launch.py              # random N/E/S/W start in the start zone
ros2 launch rover_cat_autonomy autonomy.launch.py         # bridge + localiser + mapper + mission + viewer
```
* Spawn your robot from `urdf/rover_cat.urdf` (it has the IMU). Without `/imu` the yaw comes from skid-steer wheel odometry, which drifts badly when turning.
* Running your own `ros_gz_bridge`? Add `bridge:=false` and make sure it bridges everything in `BRIDGE` at the top of `autonomy.launch.py` (adds `/odom`, `/imu`, the cameras and `/clock`).
* **Close the keyboard teleop** before the mission drives: both publish `/cmd_vel`.

Options:
```bash
ros2 launch rover_cat_autonomy autonomy.launch.py init_search:=false   # hold still until you teleop-lock the pose
ros2 launch rover_cat_autonomy autonomy.launch.py autostart:=false     # wait for the start service
ros2 launch rover_cat_autonomy autonomy.launch.py max_cycles:=3
ros2 service call /mission/start std_srvs/srv/Trigger
ros2 service call /mission/stop  std_srvs/srv/Trigger
ros2 launch rover_cat_autonomy sim.launch.py x:=-3.5 y:=1.5 yaw:=3.14   # fixed start pose
ros2 launch rover_cat_autonomy sim.launch.py seed:=7 swing_safe:=true    # reproducible / wall-safe spawn
```

**Start-zone procedure (rules-friendly):**
1. Launch with `init_search:=false autostart:=true`.
2. If the viewer says *NOT LOCALISED*, teleop inside the start zone until a marker is in view and it shows **LOCALISED**.
3. Close the teleop, declare hands-free, then call `/mission/start` (or use `autostart:=true`, which starts as soon as the pose locks).

With `init_search:=true` (the default) the robot turns on the spot to find markers by itself. The chassis pivots about its front axle (section 9), so the rear sweeps a 0.79 m radius: in some legal start poses that blind turn can brush a wall before any marker is seen. `sim.launch.py` prints a note when it spawns you in such a pose, and the teleop-lock procedure avoids it entirely.

## 5. The virtual map window

* **Arena drawing**: zones in colour, the berm box in red, markers as white bars. Markers turn green while in view, with sight lines to them.
* **Robot**: footprint, heading and camera FOV, with an orange 2σ pose ellipse. The footprint is drawn orange while not localised.
* **Map layers**: dark cells are obstacles the depth camera found, red tint is where the robot centre may not go, light cells are ground seen as free.
* **Route**: yellow is the current A* path, the red cross is the goal, the orange line is the driven trail.
* **Bottom panel**: mission state, pose and σ, last fix age, IMU status.

Without a display: `show_window:=false` in `config/autonomy.yaml`, then view `/virtual_map/image` in `rqt_image_view`. `/aruco/debug_image` shows the detections.

## 6. Mission sequence (per cycle)

1. **INIT**: lock the pose from the start-zone markers, then turn to the heading that sees the most markers and refine for 1.5 s.
1. **SURVEY** (first cycle only): drive to the back of the start zone (−3.7, 1.5), face the obstacle field and map it for 1.5 s. The level camera can't see the ground within ~1.3 m, so a crater right next to the start zone would otherwise go unseen. The start zone itself is guaranteed rock- and crater-free.
2. **TO_DIG**: pick a dig spot at x = 1.40 m (y from −1.4 to +1.4) with room to turn and a clear dig stroke; A* there.
3. **DIG**: lower the bucket, push 0.30 m in, curl, lift, back out.
4. **TO_DUMP**: drive to a pre-dump spot north of the berm (x = −3.15 / −3.50 / −2.80, y = −0.50), facing the marker corner.
5. **RELOC**: wait for a fresh multi-marker fix (sweep ±25° if needed).
6. **DUMP**: turn to face south, drive 0.51 m so the bucket is over the berm, raise, tip, back out. Next cycle.

All spots are in `config/arena.yaml → mission`. Bucket angles and speeds are in `config/autonomy.yaml`.

## 7. Tests (no ROS or Gazebo needed)

The tests render camera images from `worlds/caterpillar_arena_aruco.sdf` itself with a small ray-caster. Your Gazebo renders differently, but the geometry (marker pattern, positions, camera model) is the same.

| test | what it checks | result |
|---|---|---|
| `test/test_localization.py` | detection + pose from rendered views (blur, noise, ±1 cm height and ±0.7° pitch jitter), EKF lock, late fixes | start zone: every view with a marker in it localised, max error 17 mm / 0.8°; pre-dump: 12/12, mean 9 mm; base height off by ±2 cm → < 9 mm error |
| `test/test_mapper.py` | depth → obstacles with true poses | all 11 obstacles in view found, **0 false cells, 0 wall cells** |
| `test/sim_mission.py --seed N` | whole mission, closed loop: wheel slip (robot turns 75 % of command), gyro bias + noise, rendered colour + depth | see below |
| `test/test_nodes_fake_ros.py` | the 4 ROS nodes wired through a fake rclpy | lock → map → TO_DIG → DIG, TF + services OK |

Closed-loop results, 8 random start poses (all four start headings), 2 cycles each:

| start (x, y, heading) | 2 cycles in | contacts (walls / boulders / craters) | dumps in berm, max miss | pose error mean / max |
|---|---|---|---|---|
| (−3.42, 1.05, E) | 204 s | 0 | 2/2, 4 cm | 4.0 / 11.7 cm |
| (−3.16, 1.35, W) | 207 s | 0 | 2/2, 4 cm | 3.7 / 11.8 cm |
| (−3.47, 1.36, N) | 195 s | 0 | 2/2, 4 cm | 4.9 / 15.0 cm |
| (−2.88, 1.53, W) | 201 s | 0 | 2/2, 6 cm | 6.3 / 19.3 cm |
| (−2.91, 1.44, S) | 224 s | 0 | 2/2, 5 cm | 4.0 / 15.6 cm |
| (−3.50, 1.70, E) | 204 s | 0 | 2/2, 5 cm | 2.3 / 8.1 cm |
| (−3.19, 1.38, S) | 226 s | 0 | 2/2, 3 cm | 2.7 / 8.4 cm |
| (−3.73, 1.08, N) | 194 s | 0 | 2/2, 7 cm | 4.2 / 12.2 cm |

About 100 s per cycle at 0.3 m/s, so a 10-minute prelim allows ~5 cycles if the bucket timings hold on the real robot.

![closed loop](docs/sim_closed_loop_example.png)

The largest pose errors happen in the excavation zone, where no marker can be seen. They are wiped out by the multi-marker fix before every dump.

## 8. Things to tune / know

* **Sand is rigid in Gazebo**, so digging is a choreographed bucket motion. Real pick-up needs the real robot.
* **Camera blind zone**: the D455 is mounted level in your URDF. The depth image (360 rows) only sees the ground from ~1.3 m in front of `base_link`. Craters closer than that when the robot first looks are only half visible. Tilting the camera ~12–15° down (`camera_joint` rpy pitch, and `camera.mount_rpy` in `arena.yaml`) shrinks that to ~0.9 m and helps a lot on the real robot. Markers stay in view.
* `robot.base_height` (0.43 m) is estimated from the URDF. The localiser logs the height the markers imply. Set it if it differs by more than ~1.5 cm.
* `h_crater: -0.06` suits Gazebo's flat sand. On real, bumpy sand use −0.08 if you see phantom craters.
* Clearances: `obstacle_lethal 0.45`, `wall_lethal 0.55`, plus a 3-circle footprint check for the bucket. If it refuses tight gaps, lower `obstacle_lethal` slightly. After 6 failed plans it automatically tries a tight route at low speed.
* **Changing marker positions**: edit `config/arena.yaml`, then run `python3 tools/generate_aruco_world.py`. It refuses layouts that break the rules. Then rebuild.
* **Real arena**: print `DICT_4X4_50` ids 0–4 at exactly 22 cm black square on a 25 cm sheet (matte, non-glare per the rules). Measure each centre during setup and write it into `arena.yaml`. The real D455 colour stream at 1280 × 800 roughly doubles the detection range.

## 9. Drift and collision fixes (Nov 2026)

Measured in Gazebo with ground truth used **only by the evaluator** (`test/gazebo/`), never by the robot.

### What was wrong

**Pose drift**
1. **The robot does not turn about base_link.** With the front axle carrying ~56 % of the weight, the
   front wheels grip and the rear slides: on-the-spot turns pivot about the **front axle**
   (x = 0.415 m, y = -0.035 m). base_link swings sideways by 0.4-0.7 m per turn, which the dead
   reckoning (unicycle at base_link) never saw. The gyro yaw stayed right (< 0.3 deg); the position jumped.
2. **Wheel contact model.** The wheels collided with their 95k-triangle tread meshes, and `mu1`/`mu2`
   had no `fdir1`, so Gazebo picked the "lateral" direction itself. Turns reached only 36 % of the
   commanded rate, the pivot point wandered, and wheel odometry yaw was 3x too large.
   `wheel_separation` was 0.5 m (real: 0.546 m).
3. **Gyro sampled, not integrated - and a polluted bias.** Dead reckoning held the latest gyro *rate*
   at each /odom step, with a 2-deep IMU queue. Under CPU load, samples were dropped or stale, and a
   quick left-right turn lost 15 deg. The bias learner averaged "the latest gyro value" whenever
   /odom said the wheels were still. With /imu processed later than /odom, that value was often taken
   while the robot was still turning: it learned 0.003 rad/s and the yaw drifted ~8 deg per excavation trip.
4. **The EKF was over-confident, then trusted the wrong fixes.** Process noise had no term for the
   turning slide, so after a turn good marker fixes were rejected forever (robot stuck in the start
   corner). Each rejected weak single-marker fix inflated P by 1.4x, until a biased far fix
   (sigma 36 m but with a sharp correlation) was accepted and moved the pose 0.25 m.

**Collisions / "hitting mapped obstacles"**
5. **Depth intrinsics.** Ignition Fortress publishes the depth camera's `camera_info` with *default*
   intrinsics (320x240, fx 277, cx 160, cy 120) while the image is 640x360 / 87 deg. The mapper used
   them: ground became a slope, the whole field of view turned into obstacle cells, and real obstacles
   landed in the wrong place (9 % of map cells near a real obstacle; now 92-100 %).
6. **Swing of the rear.** Turn-safety checks assumed a pivot at x = 0.12 (sweep 0.67 m). The rear
   really sweeps 0.79 m around the front axle. Goal alignment, the dump turn and the re-localisation
   sweep had no check at all, and an unsafe on-the-spot turn only halved its speed.
7. **Controller reference point.** Pure pursuit steered base_link, which slides sideways whenever the
   robot turns. Near a goal, the bearing jumped around on every turn and the robot dithered. Goals were
   base_link positions, so the final turn moved the robot up to 0.8 m off them (also off the berm).
8. **No look-ahead safety.** The only check was 4 points at the bucket tip, at 4 cm. Bucket reach is
   0.72 m (config said 0.70). The map was published at 2 Hz and replanning took 2 s.

### What changed (file by file)

| file | change |
|---|---|
| `urdf/rover_cat.urdf` | wheel collisions = cylinders (r 0.10, w 0.085, at the true tread centre); friction `mu1 0.5` (sideways) / `mu2 1.0` (rolling) with `fdir1 = axle`; `wheel_separation 0.546` |
| `config/arena.yaml` | `rotation_center_x 0.415`, `rotation_center_y -0.035` (measured); `front 0.73` |
| `config/autonomy.yaml` | map `publish_rate 5`, `replan_period 1.0`, safety governor parameters |
| `core/localizer.py` | DR integrates about the pivot point; gyro yaw integrated from every IMU sample (a lagging stream still drives the yaw, gaps < 1 s are bridged); gyro bias learned only from samples *taken* ≥ 0.8 s into a still period and < 0.02 rad/s; process noise for the turning slide; **re-lock** when ≥3 strong fixes agree with each other but not with the filter; weak fixes (σxy > 0.3 m / σyaw > 8°) ignored once locked and no longer inflate P |
| `nodes/aruco_localizer.py` | passes the pivot point, 100-deep /imu + /odom queues, sanity-checks camera_info, status has relocks / fix sigma |
| `nodes/obstacle_mapper.py`, `nodes/ros_utils.py` | `camera_info_plausible()`: ignores a camera_info whose K does not fit the image size / configured FOV (Fortress depth bug) |
| `core/controller.py` | pure pursuit tracks the pivot point (`ref_x`, `ref_y`) |
| `core/mission.py` | **safety governor** on every command: whole footprint pushed along (v, w) for 0.8 s about the real pivot → slow down inside 0.25 m, stop + move clear + replan inside 0.06 m; full-sweep turn checks (both directions) for path turns, goal alignment, dump turn, re-localisation sweep, best-view turn; "make room" move when no turn direction is clear; goals are pivot-point goals, so base_link ends on the wanted pose; planning uses the footprint as seen from the pivot; footprint-wide dig-stroke check; dig/dump drive steps stop short if blocked; a turn the governor blocks (obstacle seen only on arrival) tries the other way round, else is skipped (alignment, re-localisation sweep) or the dump moves to the next berm spot |
| `nodes/mission_controller.py` | /mission/state carries safety stops |
| `launch/sim.launch.py` | `headless:=true` (server only), `viewer`, `max_cycles` pass-through |
| `tools/estimate_rotation_center.py` | measures the pivot point from ArUco fixes (no ground truth): **run it on the real robot** |
| `test/gazebo/` | `run_trials.py` (batch runs), `gz_evaluator.py` (ground-truth scoring only), `random_world.py` (random obstacle layouts) |
| `test/sim_mission.py`, `test/test_nodes_fake_ros.py` | the offline plants now pivot about the front axle too (as Gazebo does) |

### Validation in Gazebo

```bash
source install/setup.bash
python3 src/rover_cat_autonomy/test/gazebo/run_trials.py --out /tmp/trials \
    --trials 0:-3.02,1.84,-90 1:-3.31,1.29,0 4:-3.22,0.87,90 --duration 480
#   LAYOUT:x,y,yaw_deg  (layout 0 = original world, N = random_world.py --seed N)  or LAYOUT:SEED
```
Each trial: random_world → `sim.launch.py headless:=true autonomy:=true` → a *separate* bridge
for `/world/caterpillar_arena/dynamic_pose/info` (remapped to `/gt/poses`), which only
`gz_evaluator.py` reads. It writes `summary.json` (cycles, contacts using the robot's mesh
geometry, true clearance, pose error stats), `series.json` (pose error over time) and `map.json`.

### Results (Gazebo Fortress, Nov 2026)

6 trials: the original world from 2 start poses + 4 random layouts (`random_world.py` seeds 1, 2, 4, 6),
legal random starts. The original code ran 300 s of sim per trial and the fixed code 480 s. Contacts use the
robot's mesh geometry against the true boulders, crater rims (a wheel ≥ 2 cm past the rim) and walls.

| | excavate-and-dump cycles | obstacle contacts | wall contacts | pose error mean / p95 / max |
|---|---|---|---|---|
| original code (6 × 300 s) | **0** (all stuck before the first dig) | 5 | 9 | 0.15 / 0.56 / 2.12 m |
| fixed code (6 × 480 s) | **20** (12 within the first 300 s) | **0** | **0** | 0.04 / 0.12 / 0.39 m |

Layouts 0-2 above ran an earlier build (before the IMU-gap bridging in `localizer.py`); layouts 4 and 6
ran the final code. Confirmation re-runs of layouts 1 and 2 with the final code (480 s each):
layout 1 - 1 cycle, 0 contacts, pose error mean 0.055 / max 0.24 m; layout 2 - 2 cycles, 0 contacts,
mean 0.054 / max 0.16 m, but its closest pass to a boulder was only 0.026 m (no contact). If you want
more margin, raise `safety_stop` (0.06 -> 0.10 m in `config/autonomy.yaml`); tight layouts get slower.

Smallest true clearance to any boulder with the fixed code in the 6-trial batch: 0.14 m. Map cells within 10 cm of a
real obstacle: 7-13 % before (the field of view filled with phantom obstacles), 91-97 % after.
Each dump starts from a fresh multi-marker fix (~1-2 cm). The largest errors build up in the
excavation zone, where no marker is visible, and are wiped out by the fixes on the way back.
Per-trial table: `results_table.md`; error-over-time plot: `pose_error_over_time.png` (in the
validation outputs).

Known limits: in tight layouts (layout 1: crater + boulders around the start/berm) the governor
stops and replans often, so cycles are slow (1 in 480 s) but contact-free. The pivot point
(`rotation_center_x/_y`) is a Gazebo measurement: re-measure it on the real robot with
`tools/estimate_rotation_center.py`. `test/test_localization.py` fails identically on the original
code in this environment (OpenCV 4.12 rendering), so that failure is not from these changes.
