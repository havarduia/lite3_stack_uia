# Lite3 SLAM: what was built and how it works

This is the full story of the mapping (SLAM) system on the lite3 Jetson: what it does, how each part works, what was changed along the way and why, and what is still open.

For a shorter day-to-day reference, see `~/bin/README.md`. Navigation on the robot PC is covered in `~/robot_pc/README.md`.

---

## 1. The short version

- The robot carries a **Livox MID-360s** LiDAR, which has a built-in IMU.
- A **Jetson Orin Nano Super** (`jetson-lite3`, Tailscale `100.114.74.5`) runs everything:
  - the LiDAR driver;
  - **FAST-LIO2**, the SLAM engine (LiDAR + IMU);
  - a Python wrapper that turns FAST-LIO2's output into a live map for the browser and a saved map afterwards;
  - post-processing: ghost removal, floor plans and a 3D viewer.
- You control it from a web page: **http://100.114.74.5:8000**. The browser only draws pictures; no SLAM happens on your laptop.
- A map is a cloud of 10 cm cubes, levelled so that z points up, plus the path walked. It also includes a 2D wall map for each floor, which Nav2 can use.

```
 MID-360s LiDAR ──UDP──► livox_ros_driver2 ──► /livox/lidar (10 Hz point clouds)
 (192.168.1.102)          (livox-driver.service)  /livox/imu   (200 Hz)
                                                      │
                                                      ▼
                                            fastlio_mapping  (FAST-LIO2, patched)
                                              /Odometry  /cloud_registered  /lio/gravity
                                                      │
                                                      ▼
                                            lio_live.py  (Python wrapper)
                         live: state.json, tiles/*.png, path.json, scans.bin  ──► web panel (0.2 s)
                         on Stop & save: gravity_aligned.ply, path, poses
                                                      │
                                                      ▼
                         lio_clean.py (ghosts) ─► map_walls.py (floor plans) ─► map_web.py (3D viewer)
```

---

## 2. Hardware and system

| Item | Detail |
|---|---|
| Computer | Jetson Orin Nano Super, 6 CPU cores, 7.6 GB RAM, power mode MAXN_SUPER |
| OS | Ubuntu 22.04.5, JetPack 6 (L4T R36.5) |
| ROS | ROS 2 Humble, Fast DDS, `ROS_DOMAIN_ID=42` |
| LiDAR | Livox **MID-360s** (the "S" variant) at `192.168.1.102`. The Jetson's `eno1` is fixed at `192.168.1.5` (NetworkManager profile `livox-lidar`). |
| Driver | `livox_ros_driver2` in `~/livox_ws`, started by `livox-driver.service` at boot |
| Web panel | `lidar_web.py` (Flask), started by `lidar-web.service` at boot, port 8000 |

**The MID-360s is not a plain MID360.** The two need different driver settings:
- It needs `MID360s_config.json` (key `Mid360s`; `host_net_info` is a list) and `msg_MID360s_launch.py`.
- With the plain MID360 config, the driver stalls silently and publishes nothing.
- The launch file was changed to `xfer_format = 0`, so `/livox/lidar` is a standard `sensor_msgs/PointCloud2`. All the tools here expect that.

---

## 3. How we got here (timeline)

| When | What changed | Why |
|---|---|---|
| Sept 2026 | **KISS-SLAM** used for maps from recorded bags. Static Scan and Record & map tabs on the panel. | First working maps. |
| Early Oct | **KISS-SLAM made live**: map, path and robot position on the web page, first every 1 s, then every **0.2 s**. 10 Hz kept. Runs can be **named**. Path toggle in the 3D viewer. | You asked for real-time mapping. |
| Early Oct | Drift investigated. KISS's pitch wandered up to ±12°, so a flat 12-minute walk "climbed" 16 m. A fast turn lost tracking (79 m error on a 129 m loop). A gravity correction inside KISS halved the error but couldn't stop the tracking loss. | Every run drifted. |
| **7 Oct** | **FAST-LIO2 replaced KISS-SLAM** for both Live and Record & map. | FAST-LIO2 uses the IMU, so tilt stays tied to gravity and the gyro carries it through turns. |
| 7 Oct | Fixed **"shooting away"**: FAST-LIO2 was starved of IMU data. It now runs multi-threaded, with an IMU queue of 400. | Live runs diverged 23–77 s in. |
| 7 Oct | **Storeys from the walked path** instead of a height histogram. | The last floor of a multi-floor run had no plan; ceilings were mistaken for floors. |
| 12 Oct | **Ghost removal** (people walking past), using a per-scan log (`scans.bin`). | People left trails in the map. |
| 12 Oct | **Power-cut recovery** (`lio_recover.py`). The scan log is flushed to disk every 2 s. Divergence alarm changed to "more than 4 m within 1 s". | Battery swaps killed runs before they were saved. |
| Mid Oct | **Walls**: allow 20 cm gaps in a wall column. Closed-loop drift analysed (section 9). | Corridor walls came out dashed. |
| 24 Oct | **Clean-up and simplification**: KISS tools removed; shared code moved into `maplib.py`; page HTML split out into its own files; faster path and map merging. | Easier to read and maintain. Results verified identical. |
| 28 Oct | `lio_live.py --nav`: odometry only, no map building. | For navigating on a saved map. |

---

## 4. The SLAM engine: FAST-LIO2

### What it does

FAST-LIO2 is a **LiDAR-inertial odometry** system:
- The IMU (200 Hz) predicts how the sensor moved between LiDAR scans.
- Each LiDAR scan (10 Hz) is then matched against the map built so far. The match corrects the prediction (an iterated Kalman filter).
- Because gravity is always in the IMU's measurement, the estimated "down" can't wander the way KISS's did.
- It outputs:
  - `/Odometry`: the sensor's pose, about 10 times a second;
  - `/cloud_registered`: each scan's points, already placed in the map frame;
  - `/lio/gravity`: FAST-LIO2's own estimate of the gravity direction. We added this one.

### Where it is

`~/livox_ws/src/FAST_LIO`, from `hku-mars/FAST_LIO`, branch `ROS2` (commit `a4743b0`), with the `ikd-Tree` submodule. The local changes are saved as a patch in the backup repo (`~/lite3_mapping/patches/FAST_LIO.patch`).

### Our patches, and why each was needed

1. **Correct point timing** (`preprocess.cpp/.h`).
   - Upstream guessed each point's time from its angle, as for a spinning LiDAR. That is wrong for the MID-360's flower-shaped scan pattern.
   - Now each point uses the driver's real per-point timestamp, and points are sorted by time.
   - This matters because FAST-LIO2 "unwarps" each scan using the motion during it. Wrong times mean smeared scans on a trotting robot.
2. **Publishes `/lio/gravity`** (`laserMapping.cpp`), with accelerometer bias removed. Used to level the saved map precisely.
3. **No more IMU starvation** (`laserMapping.cpp`).
   - Upstream received the IMU on the same thread that processed scans, with a queue of only 10 messages (50 ms).
   - A scan here takes about 50 ms, and up to 106 ms while walking, so IMU samples were thrown away about every other scan.
   - That caused the "shoots away" failures: jumps of up to 17.7 m per update.
   - Now the IMU and LiDAR have separate callback groups on a multi-threaded executor, with an IMU queue of 400 (2 s).
   - A `[lite3]` line in `fastlio.log` every 100 scans reports processing time and IMU gaps. **If the IMU-gap count isn't about 0, look there first.**
4. **Build fixes:** dropped `pcl_ros` (not installed, unused) and declared `tf2_ros` directly.

### Settings (`~/bin/fastlio_mid360s.yaml`)

| Setting | Value | Reason |
|---|---|---|
| `lidar_type` | 4 | Our patched MID-360 handler |
| `extrinsic_est_en` | false | The LiDAR-to-IMU offset is fixed in the sensor; estimating it on a shaking robot adds drift |
| `filter_size_surf` / `filter_size_map` | 0.3 m | Indoors, 0.5 m erased door frames |
| `blind` | 0.5 m | Ignore the robot's own body |
| `det_range` | 40 m | |
| `dense_publish_en` | true | Our map is built from `/cloud_registered` |
| `map_en`, `pcd_save_en` | off | Both grow without limit on a long walk; we keep our own map |
| `acc_cov`, `gyr_cov` | 0.1 | **Not tuned yet** (see section 10) |

### Rebuild

```bash
cd ~/livox_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && MAKEFLAGS=-j3 colcon build --packages-select fast_lio --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Use `-j3`: more parallel jobs can run the Jetson out of memory. The build takes about 2.5 minutes.

---

## 5. The wrapper: `lio_live.py`

One program serves both live runs and bag replays. It starts `fastlio_mapping`, listens to its three topics and does everything else. It runs under the system Python (`/usr/bin/python3`); the venv's numpy 2 breaks ROS message types.

### Levelling ("which way is down")

The LiDAR is mounted tilted about 20°, and FAST-LIO2's world frame is the sensor's frame at start-up. So:
- **During the run**, everything is levelled using the average IMU reading of the **first second**. That's why you should **start with the robot standing still**.
- **At save**, the map is re-levelled with FAST-LIO2's own gravity estimate (`/lio/gravity`), which is more accurate. The correction is usually under 1°; it was up to 4.7° on bags that started mid-stride. The rotation used is saved as `relevel.npy`.

### The live map (every 0.2 s)

- Each registered scan is turned into **10 cm cells** (a 3D grid). New cells are merged into a sorted list, so the cost stays low on long walks.
- The browser gets a **top-down wall map** made of 12.8 m × 12.8 m PNG tiles. Brighter means taller structure. Only tiles that changed are redrawn, so a long walk doesn't slow the page down.
- `state.json` (every 0.2 s) holds the pose, update rate and tile versions; the page polls it.
- `path.json` (every 1 s) holds the path walked, thinned to one point every 10 cm. It is extended incrementally rather than rebuilt.

### The scan log (`scans.bin`)

For every scan, the sensor position and the list of 10 cm cells it hit are appended, compressed: about 4 KB per scan, roughly 40 MB per 10 minutes.
- The file is flushed to disk every 2 s, so a power cut loses at most about 2 s.
- It is what makes **ghost removal** and **power-cut recovery** possible.
- Record format: a header (`<I3fI>`: scan number, sensor x/y/z, data length), then zlib-compressed differences of the sorted cell keys.

### Divergence detection

If the robot "moves" **more than 4 m within 1 s**, the status turns to `DIVERGED - stop and restart`. Only a runaway does that.

Single 1–3 m steps are FAST-LIO2 snapping back into line after a short slip. They are counted as `jumps` but don't raise the alarm. One long walk had 21 of them and its map was fine.

### Saving (Stop & save, or the end of a replay)

```
~/maps/<name>_<stamp>/slam_output/latest/
    gravity_aligned.ply            the map: 10 cm cells, levelled, z up
    gravity_aligned.uncleaned.ply  the same, before ghost removal
    ghosts.ply                     what ghost removal took out
    gravity_aligned_path.npy       sensor path, N x 3
    <name>_poses.npy               N x 4 x 4 poses
    imu_tilt.npy                   per scan: SLAM tilt vs gravity (deg), for checking
    scans.bin, relevel.npy         the scan log and the save-time levelling
    fastlio.log                    FAST-LIO2's log with the [lite3] health lines
    walls/floorN.{pgm,yaml,png}    2D floor plans for Nav2
~/maps/<name>_<stamp>.html         the 3D viewer (shown in the Library)
```

### Odometry-only mode

`lio_live.py --nav` reads only `/Odometry`. It builds no map, tiles or scan log and saves nothing. It is for driving on an existing map, and it costs much less CPU.

---

## 6. After the run: post-processing

Stop & save, and Record & map, both run these steps automatically, in this order.

### 6.1 Ghost removal: `lio_clean.py`

**The idea:** a wall stops the laser every time the LiDAR looks at it. A person blocks it only while they are there. Once they've moved on, later scans see **straight through** the cells they occupied.

So the scan log is replayed, and each map cell gets two counts:
- **hits:** scans that hit it;
- **free:** scans with a beam that passed *through* it, stopping 0.3 m plus 3% of the range short of where that beam hit.

A cell is a **ghost** when it was passed through at least 3 times, and its 30 cm neighbourhood was passed through more than twice as often as it was hit.

Each safeguard fixes a failure seen while building it:

| Safeguard | Failure it prevents |
|---|---|
| Real beams, not a 3° direction grid | The grid marked 34% of a map as see-through: a sloping floor spans metres within one grid direction |
| Ignore cells right next to something the same scan hit | Beams skimming along a wall would erase it |
| Judge 30 cm neighbourhoods, not single cells | The MID-360 is sparse: a 10 cm cell of wall may be hit only once in a whole run |
| Only 0.15–2.1 m above the local floor | That's where people are; floors and ceilings are seen at grazing angles and would be erased |

**Result:** on a 3.7-minute walk it removed 0.69% of the map, almost all within 2 m of the path, and the floor plans were unchanged. It takes about 45 s per 4 minutes of walking.

**Limitation:** it can't remove someone who walked beside the robot the whole way, because nothing ever saw past them.

### 6.2 Floor plans: `map_walls.py`

**Finding the storeys** uses the path the robot walked, not the cloud:
- Floor height at each moment = sensor height − 0.46 m.
- A height range is a storey where the robot spent time walking level.
- Heights are split into separate storeys wherever at least 0.4 m of height got **less than 2 s of walking per 0.2 m** (the "valleys" in time spent).
  - A real ramp collects more than 4 s per 0.2 m, so it stays one storey.
  - Stairs between floors get 1–2 s, so they split.
- Each map point goes to the storey of the **nearest robot pass**, and is kept from 0.3 m below to 2.4 m above that floor.

This replaced the old height-histogram method, which mistook ceilings for floors and cut a top floor in half. That method is kept only as a fallback for maps without a path.

**Finding walls:** a 2D cell is a wall when its column of points spans at least 1 m in height.
- FAST-LIO2's 10 cm clouds are sparse, so gaps of up to 20 cm within the column are allowed. That added about 40% more wall cells without thickening walls; demanding an unbroken 1 m left corridors dashed.
- The output is `walls/floorN.pgm` + `.yaml` (standard Nav2 map format) and a `.png` preview.
- `--one-floor` treats the whole walk as one level.

### 6.3 One-floor flattening: `kiss_flatten.py`

When the **One floor** box is ticked, any remaining height drift is removed before the floor plans are made:
- On a single level floor, the sensor height should never change, so any change in the path's height *is* drift.
- Each point is moved down by the drift of the robot pass that most likely saw it.
- The originals are kept as `*.unflattened.*`.
- **Don't use it on walks with stairs or ramps.**

### 6.4 3D viewer: `map_web.py`

This makes one standalone HTML page per map (`~/maps/<name>.html`; page template `map_viewer.html`). It has a 3D point cloud coloured by height, floors, and **Walls** and **Path** toggles in the right-hand menu.

---

## 7. Using it: the web panel

Open **http://100.114.74.5:8000**.

| Tab | What it does |
|---|---|
| **Scan** | Dense static scan with the robot still. No SLAM. |
| **Record & map** | Records `/livox/lidar` + `/livox/imu` to `~/bags/<name>_<stamp>`. On Stop, `lio_run.sh` replays the bag through FAST-LIO2 into a map; this takes as long as the walk did. |
| **Live** | FAST-LIO2 on the live sensor. Map, path and robot arrow refresh every 0.2 s. Stop & save puts the map in the Library. |
| **Library** | Saved maps and their 3D viewers. |
| **Thermal** (header toggle) | Live thermal camera stream; tap it for full screen. |

**Good habits for a live run:**
1. **Name the run** (e.g. `two-floors-stairs`). It's saved as `<name>_<date>_<time>`.
2. **Start standing still** for at least a second.
3. **Walk at about 1.5 m/s or slower.** Height drift showed up on stretches at 2–2.6 m/s (section 9).
4. Tick **One floor** before saving if you stayed on one level.
5. To be able to re-run a walk later with different settings, run **Record** at the same time. A bag can be replayed; a live run can't.
6. If you lose the connection, the run keeps going on the Jetson; reconnect to stop it.

---

## 8. Tools for checking and fixing maps

These scripts are in `~/bin`, which is on the PATH, so they run by name. A `<map>` is a folder in `~/maps`.

| Command | What it does |
|---|---|
| `lio_run.sh <bag>` | Bag → map, into `~/maps` (ROS domain 43, so it can't clash with the live driver) |
| `lio_run.sh <bag> --test <dir>` | The same into a test folder (domain 77), printing FAST-LIO2's health lines |
| `lio_check.py <map>...` | Scores maps: jumps over 0.5 m, tilt vs gravity, floor-slope test, start-to-end gap |
| `lio_loop.py <map>` | For a closed loop: matches the start and end scans (ICP) and reports the true xy / z / heading error |
| `lio_clean.py <map>` | Ghost removal by hand (also rebuilds walls and viewer). `--dry-run` only counts. |
| `lio_recover.py ~/maps/live --name <name>` | Rebuilds a map from a run killed by a power cut |
| `map_walls.py <map> [--one-floor]` | Rebuild floor plans |
| `map_web.py <map>` | Rebuild the 3D viewer |

### Recovering after a power cut

1. **Before** starting another Live run, copy `~/maps/live/scans.bin` somewhere safe. The next Live start replaces it.
2. Run `lio_recover.py ~/maps/live --name <name>`.

A recovered map:
- is levelled by the first second only (FAST-LIO2's final gravity isn't logged);
- has positions but no orientations;
- misses the last ~2 s before the cut.

First used on `long-walk-recovered_20261012_150849`: 13 minutes, 972 m, four floors.

### How drift is measured without ground truth

- **Floor-slope test:** along the path, compare how steeply the path climbs with the slope of the floor fitted under it. Real stairs and ramps agree; a SLAM pitch error climbs over a level floor.
- **Closed loop:** walk back to the start. The start-to-end mismatch (measured by `lio_loop.py`) is the real accumulated error.

Results on the same September walks (floor-slope error, 90th percentile, lower is better):

| Walk | KISS | KISS + gravity fix | FAST-LIO2 |
|---|---|---|---|
| `walk_20260924_165520` | 6.2° | 3.1° | **1.6°** |
| `walk_20260924_170638` | 7.0° | 3.2° | **1.7°** |

---

## 9. What we learned about drift

- **Height drift comes from fast walking.**
  - On `long-walk-recovered` (a closed loop), the true error was 10.1 m horizontally, −8.6 m vertically and 11.3° in heading.
  - Almost all the height error happened on two stretches at 2.0–2.6 m/s, where the trot shakes the body with peaks of about 3 g.
  - Stairs were tracked fine.
- **Horizontal slip happens in long featureless corridors.** The LiDAR has little to lock onto there, and FAST-LIO2 has no other source of forward motion.
- **FAST-LIO2 has no loop closure.** Drift is much smaller than with KISS but still accumulates; nothing snaps a loop shut when you return to the start.
- **The IMU must be complete.** One bag lost about 93% of its IMU samples while recording. KISS survived; FAST-LIO2 diverged. Check a bag with `ros2 bag info`: `/livox/imu` should be about 200 messages per second.
- **The driver delivers about 8 Hz to Python** (10 Hz configured). QoS is not the cause.
- **One unexplained divergence on the fixed build:** `fast-lio-2-multiple-floors-test_20261007_170413`, at 39–42 s. The robot had stood still about 12 s, then its body rose about 0.6 m while the tilt error climbed to 15–21°. Standing up from a sit is the suspect.

---

## 10. Still open / ideas

- **Tune `acc_cov` / `gyr_cov`.** A larger accelerometer noise value may reduce height drift at high trot speeds. This needs a recorded fast closed loop to tune against.
- **Loop closure.** Post-processing could snap loops shut using `scans.bin`.
- **Leg odometry fusion.** Feeding the robot's own leg odometry into the estimate would help in featureless corridors.
- **The stand-up divergence** (section 9) needs a recording of it happening.

---

## 11. Resource use

Measured on 24 Oct during a replay of a 3.7-minute walk. Percentages per process are of one CPU core.

| | Idle (driver, thermal, scan, relay running) | During a mapping run |
|---|---|---|
| CPU (6 cores) | 10% | **32%** |
| RAM (7.6 GB) | 1.6 GB | 1.84 GB |
| GPU | 0% | 0% |
| Temperature / power | | ~49 °C, ~5.6 W |

During a run: `lio_live.py` 63%, FAST-LIO2 45%, LiDAR driver 36%, thermal camera 17%, lidar-scan 13%, relay 5.5%, cloud_locate 5%.

---

## 12. Connection to the robot and navigation

These parts use the SLAM output but belong to the navigation project:

- **`lio_relay.py`** sends FAST-LIO2's pose and the 2D scans to the robot PC over **UDP** (port 8042). The robot PC is a Xavier NX running ROS 2 Foxy with Cyclone DDS on domain 0, and its nodes crash when they meet the Jetson's Fast DDS on domain 42, so ROS topics can't simply be shared.
- **`lidar_scan.py`** (`lidar-scan.service`) flattens the 3D LiDAR to 2D: `/scan` (low, for obstacle costmaps) and `/scan_walls` (high, for matching against floor plans).
- **`cloud_locate.py`** finds where the robot is on a saved map's 3D cloud, about once a second, by matching FAST-LIO2's registered scans against it (`cloudreg.py`). FAST-LIO2 carries the pose in between.
- The floor plans from `map_walls.py` are what Nav2 navigates on.

---

## 13. Files

All in `~/bin` unless noted.

| File | Role |
|---|---|
| `lio_live.py` | Live SLAM wrapper (section 5) |
| `lio_run.sh` | Bag → map, and test replays |
| `fastlio_mid360s.yaml` | FAST-LIO2 settings |
| `lio_clean.py` | Ghost removal |
| `lio_recover.py` | Power-cut recovery |
| `lio_check.py`, `lio_loop.py` | Map quality checks |
| `map_walls.py` | Storeys and 2D floor plans |
| `kiss_flatten.py` | One-floor height-drift removal (the name is historical; it works on FAST-LIO2 maps) |
| `map_web.py` + `map_viewer.html` | 3D viewer |
| `lidar_web.py` + `panel.html` | The web panel |
| `maplib.py` | Shared helpers: PLY files, 10 cm cell keys, `scans.bin` format, levelling |
| `bag_clean.py` | Drops broken driver fragments from a bag before replay |
| `~/livox_ws/src/FAST_LIO` | FAST-LIO2 source with our patches |
| `~/livox_ws/src/livox_ros_driver2` | LiDAR driver (MID-360s config) |

### Backup

`~/lite3_mapping` is a git repository of the whole setup: scripts, configs, systemd units, crontab, FAST-LIO2 / driver patches and a record of installed versions.
- `~/lite3_mapping/checkpoint.sh "message"` takes a snapshot (it refuses to commit anything that looks like a password).
- `restore.sh` and `SETUP.md` rebuild the Jetson from it.
- Push it to GitHub from your laptop.
