# Rebuilding the setup on a fresh Jetson

These are the steps to get from a newly flashed Jetson to working FAST-LIO2 mapping with the web panel. The exact versions this checkpoint was taken from are in `system/versions.txt`; the original machine was a Jetson Orin Nano Super with Ubuntu 22.04 (JetPack 6.2 / Jetson Linux R36.5).

Steps 1–6 install things that live **outside** this repo. Step 7 puts this repo's files in place.

> These steps were collected from the working machine. They have not yet been run start to finish on a blank Jetson, so expect to fix small things along the way.

## 1. System packages

ROS 2 Humble comes from the ROS apt repository (see docs.ros.org, "Humble, Ubuntu install"). Once that repository is added:

```bash
sudo apt install ros-humble-desktop ros-humble-pointcloud-to-laserscan ros-humble-tf-transformations ros-humble-tf2-tools ros-humble-slam-toolbox python3-colcon-common-extensions python3-rosdep python3-scipy python3-opencv libpcl-dev libeigen3-dev git cmake
```

`system/apt-packages.txt` lists everything that was installed on purpose on the original machine.

## 2. Livox SDK2 (unmodified)

```bash
git clone https://github.com/Livox-SDK/Livox-SDK2.git ~/Livox-SDK2
cd ~/Livox-SDK2 && git checkout 08f523c
mkdir build && cd build && cmake .. && make -j4 && sudo make install
```

This installs `liblivox_lidar_sdk_*` into `/usr/local/lib`.

## 3. Livox ROS 2 driver, with the MID-360s changes

```bash
mkdir -p ~/livox_ws/src && cd ~/livox_ws/src
git clone https://github.com/Livox-SDK/livox_ros_driver2.git
cd livox_ros_driver2 && git checkout 4a1def9
git apply ~/lite3_mapping/patches/livox_ros_driver2.patch
source /opt/ros/humble/setup.bash && ./build.sh humble
```

The patch sets the LiDAR's address to 192.168.1.102 in the MID-360 and MID-360s configs. The Jetson's address, 192.168.1.5, is already the driver's default. It also sets `xfer_format = 0` in `msg_MID360s_launch.py`, so `/livox/lidar` is a standard PointCloud2, which FAST-LIO and every tool here expect.

## 4. FAST-LIO2, with the lite3 patches

```bash
cd ~/livox_ws/src
git clone --recursive -b ROS2 https://github.com/hku-mars/FAST_LIO.git
cd FAST_LIO && git checkout a4743b0 && git submodule update --init --recursive
git apply ~/lite3_mapping/patches/FAST_LIO.patch
cd ~/livox_ws && source /opt/ros/humble/setup.bash && source install/setup.bash
MAKEFLAGS=-j3 colcon build --packages-select fast_lio --cmake-args -DCMAKE_BUILD_TYPE=Release
```

`bin/README.md` describes what the patch changes: per-point timestamps, IMU threading, `/lio/gravity`, and dependency fixes.

## 5. Python environment for the web panel (`~/kiss_env`)

The panel runs in a virtualenv that can also see the system packages, so ROS's `rclpy` is visible from inside it:

```bash
python3 -m venv --system-site-packages ~/kiss_env
~/kiss_env/bin/pip install -r ~/lite3_mapping/system/kiss_env-requirements.txt
```

The requirements include KISS-SLAM and MapClosures pinned to git commits. Those are only needed for the old KISS tools; Flask and numpy are what the panel needs.

## 6. Network

```bash
sudo nmcli con add type ethernet ifname eno1 con-name livox-lidar ipv4.method manual ipv4.addresses 192.168.1.5/24
sudo nmcli con up livox-lidar
```

The LiDAR is at `192.168.1.102`, the robot's perception PC (Xavier NX) at `.103`, and the motion controller at `.120`.

Tailscale for remote access:

```bash
curl -fsSL https://tailscale.com/install.sh | sh
sudo tailscale up --ssh --hostname=jetson-lite3
```

Then log in with your own account.

## 7. This repo's files and services

```bash
cd ~/lite3_mapping && ./restore.sh --yes
sudo cp systemd/*.service /etc/systemd/system/ && sudo systemctl daemon-reload
sudo systemctl enable --now livox-driver lidar-web lidar-scan lio-send
```

`restore.sh` also prints the steps for merging the `lidar-*` / `map-*` shell commands from `home/bashrc` into `~/.bashrc`.

## 8. Check

```bash
source /opt/ros/humble/setup.bash && ROS_DOMAIN_ID=42 ros2 topic hz /livox/imu
```

This should show about 200 Hz. Then open `http://<jetson>:8000` → **Live** → Start. In `~/maps/live/fastlio.log`, the `[lite3]` lines should show `IMU gaps >15 ms: 0`.

## Not in this repo

- **Maps, bags, scans:** data; back them up separately if you need them.
- **The robot-side half of `lio_relay.py`:** its `env/` files and README live with the robot's own software, not on this Jetson.
- **Tailscale and GitHub logins:** you sign in yourself on a new machine.
