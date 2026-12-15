# Lite 3 Social Navigation (`lite3_social_nav`)

Stack navigasi sosial berbasis **ROS 1 Noetic** dan `move_base` untuk robot quadruped **DEEP Robotics Jueying Lite 3** (Jetson Orin NX + Intel RealSense + RoboSense LiDAR) dengan aturan *proxemics* Hall dan konvensi menyalip sisi kiri.

## Modul Utama

1. **Human Detection & 3D Tracking (Onboard Jetson)**
   - Deteksi manusia menggunakan YOLOv8n TensorRT FP16 + ByteTrack + proyeksi 3D depth unaligned RealSense + Kalman Filter 2D (`human_tracker_node.py`).
   - Topik utama: `/social_nav/tracked_persons` (`lite3_social_nav/TrackedPersons`) dan `/social_nav/human_markers`.
2. **Asymmetric Social Costmap (`lite3_social_nav::AsymmetricSocialLayer`)**
   - Plugin C++ `costmap_2d::Layer` dengan `dynamic_reconfigure`.
   - Zona *Intimate* (`<= 0.45 m`) bertipe `LETHAL_OBSTACLE`; zona *Personal/Social* berupa Gaussian 2D asimetris memanjang searah gerak manusia dengan *left-passing bias* (`passing_side: left`) dan *group interaction space*.
3. **Social Force Model & Safety Guard**
   - `sfm_velocity_modifier.py`: modifikasi kecepatan berbasis *Social Force Model* yang dapat di-toggle (`enable_sfm:=true/false`).
   - `cmd_vel_safety_filter.py`: clamping ketat (`|vx| <= 0.35 m/s`, `|vy| <= 0.20 m/s`, `|wz| <= 0.50 rad/s`), slew-rate limiter, watchdog `0.30 s`, monitor status sensor, dan *intimate-zone hard brake*.

## Struktur Direktori

```text
├── docker/     # Environment ROS 1 Noetic (RViz & multi-machine laptop)
├── docs/       # Audit sistem robot, backup config bawaan, protokol uji
├── maps/       # Peta 2D statis ruangan lab
├── scripts/    # Deploy Jetson, perekaman rosbag, evaluator metrik
├── src/        # ROS package lite3_social_nav (C++ plugin, node Python, config, launch)
└── tests/      # Unit tests (pytest)
```

## Quick Start

### 1. Deploy & Build ke Jetson Orin NX
```bash
./scripts/deploy_to_jetson.sh --build
```

### 2. Jalankan di Jetson Orin NX
```bash
source /opt/ros/noetic/setup.bash
source ~/social_nav_ws/devel/setup.bash

# Dry-run (aman, kaki tidak bergerak -> /cmd_vel_dryrun)
roslaunch lite3_social_nav social_nav_overlay.launch run_perception:=true enable_motion:=false enable_sfm:=true

# Mode gerak fisik (pastikan Stand & Retroid Smart Sensing -> Navigation)
roslaunch lite3_social_nav social_nav_overlay.launch run_perception:=true enable_motion:=true enable_sfm:=true
```

### 3. Visualisasi di Laptop (Docker)
```bash
./docker/start_dev.sh --live
# di dalam container:
roslaunch lite3_social_nav laptop_viz.launch reconfigure:=true
```

### 4. Evaluasi Metrik Rosbag
```bash
./scripts/record_trial_bag.sh head_on mode_c 01 40
python3 scripts/social_metrics_evaluator.py bags/trials \
  --csv docs/phase5_metrics.csv \
  --md docs/phase5_metrics_summary.md \
  --plot-dir docs/phase5_plots
```

## Pengujian (Unit Tests)

```bash
# Di dalam container Docker / workspace ROS 1 Noetic
catkin_make run_tests_lite3_social_nav && catkin_test_results build/test_results/lite3_social_nav
python3 -m pytest -v tests/
```
