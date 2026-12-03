# Robot session for the report

Every red `\missing{...}` in `Advanced_mechatronics_project/chapters/main.tex` comes from one of these
steps. They are ordered so the robot stands up once and the walks come last.

## 0. Before (laptop, you)
- Commit and push the uncommitted change in `orin/bin/orin_nav.py`, `docs/navigation.md` and the rest. It
  adds the glass rule: no forward speed while the front sonar reads 0.35 m or less.
- Also commit and push the VOA change in both repos (`lite3_sdk_uia`: motion calls rely on the vendor obstacle
  avoider; `lite3_stack_uia`: panel drive, `env/start_nav2_map.sh` stops VOA before Nav2).
- I then pull both on perception (`~/lite3_sdk`, `~/robot`), run `orin/deploy.sh`, restart the panel, and you
  restart Nav2 from the panel.
- Fresh battery. Bring a tape measure, floor tape and a phone camera.

## 1. Lying down (no walking)
| What | Who | Fills |
|---|---|---|
| Photo: the robot with the app open on the handheld | you | fig:robot-app (Software chapter) |
| Weigh the robot on a scale (stock robot is 12.7 kg) | you | mass of added hardware (Results 7.1) |
| Count FAST-LIO2 runs since the threading fix (2026-10-07) and their lengths, from `~/maps` on the Orin | me, ssh | `N` runs of up to `T` min (Results, odometry robustness) |
| Fetch the floor map `big_walk_to_arcade` (pgm/yaml, path, 3D cloud) and draw the UiA map figure on the laptop | me, ssh | fig:uia-map |

## 2. Standing in the lab (one moment, for fig:streams)
- Me: front camera frame (`python3 -m lite3 frame`), thermal frame (`/dev/shm/thermal_color.jpg` on the Orin),
  and `ros2 topic hz` for every stream in tab:rates.
- You: screenshot of the panel (depth fan, sonar readings, 3D robot), of the Orin's map web page with the
  live lidar map and the Thermal toggle on, and of rviz (`robot/rviz.py nav`) showing the local costmap,
  camera voxels and sonar together. Nav2 has to be up with a floor loaded for this one.

## 3. Glass door (fills tab:glass and Section res-glass)
- Static: the robot stands facing the glass door at 1.0, 0.5 and 0.3 m from its nose (measured with tape).
  At each distance I log the front sonar, the depth camera's clearance and the lidar's range straight ahead.
- Walking: a Nav2 goal behind the glass door, 3 tries, recorded (`bin/run.py start glass --orin-bag`).
  Record: did it stop every time, how far from the glass, what it did next.
- You walk beside him with the handheld, in case he does not stop.

## 3b. Vendor obstacle avoider with the SDK (fills tab:voa; Nav2 OFF)
- `walk(3.0, speed=0.3)` towards a box straight ahead, 3 tries; then a box 0.3 m off the line, 3 tries.
  Record: stopped or steered round, distance left (tape), the result's `reason`.
- `walk(-1.5)` backward towards a wall, 3 tries (rear sonar: should slow, then stop at about 0.6 m).
- Camera stopped mid-walk (`python3 -m robot.protocol camera off` from a second shell): should stop with
  "lost the depth stream" or "obstacle avoider ... stopped answering".
- You hold the handheld for all of these. Watch for VOA's "GridMap timeout" warnings
  (`journalctl -u voa_ros2 -f`); they showed up on 2026-12-03 with him lying down.
- Also, you on the app: flip its obstacle-avoidance switch on and off while I record
  (`sudo tcpdump -i any -w /tmp/voa_app.pcap udp`) and watch `systemctl is-active voa_ros2`. That shows whether the
  app's switch is the same service, and what code it sends.

## 4. Station runs (fills tab:usecase and Section res-usecase)
- You choose two spots about 10 to 20 m apart, with a door between them if possible. Tape a mark at each and
  save them as places `disassembly` and `sorting`.
- 5 round trips driven by a script, recorded. Per arrival: reached or not, time, recoveries, and the distance
  from a fixed point on the robot (its nose) to the tape mark.

## 5. Optional
- A full bridge walk with the sonar fix, to count slowdowns (was 442 per walk). Fills the line in Results,
  "The Ultrasonic Sensor and the Slowdowns".
