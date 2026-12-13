# Phase 1.1: Audit Read-Only Perception Host & Lingkungan Jaringan

Dokumen ini merangkum hasil audit langsung (100% *read-only*) terhadap **Rockchip (`192.168.2.1`)**, **Jetson Orin NX (`192.168.1.103`)**, serta laptop developer berdasarkan [jetson_audit_dump.txt](file:///home/kresna/Documents/mobrot-FP/docs/jetson_audit_dump.txt).

---

## 1. Lingkungan Developer Laptop
* **OS:** Ubuntu 24.04.4 LTS (`noble`, kernel `7.0.0-44-generic` x86_64)
* **ROS Native:** Tidak terpasang (`/opt/ros` tidak ada)
* **Docker:** Terpasang (`Docker version 29.1.3`) — digunakan untuk container **ROS 1 Noetic** pada Sub-fase 1.2.
* **GPU Laptop:** CPU-only (tanpa GPU NVIDIA).
* **Interface Jaringan Aktif saat Audit:**
  * `wlp1s0`: `192.168.2.16/26` (terhubung ke AP Wi-Fi robot `192.168.2.1`)
  * `enx5aa430c7e19e`: `10.212.103.116/24` (default route internet)

---

## 2. Topologi Host & Jaringan Robot (Terkonfirmasi)

Robot memiliki **2 unit komputasi aplikasi/jaringan** di atas Motion Control Host (QNX):

| Host | Hostname | Interface & IP | Peran Terkonfirmasi |
| :--- | :--- | :--- | :--- |
| **Rockchip (Hop 1)** | `ysc` | `p2p0`: `192.168.2.1/26`<br>`eth1`: `192.168.1.120/24`, `192.168.137.120/24` | Wi-Fi AP & bridge ke Motion Host. **Tidak menjalankan ROS** (`rosnode: command not found`, `ROS_MASTER_URI` kosong). |
| **Jetson Orin NX (Hop 2)** | `ubuntu` | `eth0`: `192.168.1.103/24`<br>`wlan0`: `192.168.200.42/24`<br>`tailscale0`: `100.110.195.31/32` | **Satu-satunya Perception & ROS 1 Noetic Host** (`roscore`, driver sensor, bridge QNX, dan stack navigasi). |

### Spesifikasi & Resource Jetson Orin NX
* **Hardware:** NVIDIA Orin NX Developer Kit (`p3767-0000`, 16 GB RAM, `13 Gi` available, NV Power Mode `[3]: 25W`, 8-core ARMv8)
* **Storage:** `/dev/nvme0n1p1` 233 GB total, **42 GB free** (82% used)
* **Platform:** Ubuntu 20.04 Focal (`5.10.120-tegra`), **JetPack 5.1.2** (`L4T 35.4.1`)
* **Libraries Onboard:** CUDA `11.4.315`, cuDNN `8.6.0.166`, TensorRT `8.5.2.2`, VPI `2.3.9`, OpenCV `4.5.4` (CUDA: NO pada build OpenCV sistem)
* **SSH Langsung 1-Step:** `ssh -J ysc@192.168.2.1 ysc@192.168.1.103`
* **Catatan ROS Multi-Machine:** Pada Jetson, `ROS_MASTER_URI=http://localhost:11311`, `ROS_IP=unset`, dan node mengiklankan URI sebagai `http://ubuntu:<port>/`. Untuk Sub-fase 1.2, koneksi langsung laptop ke subnet `wlan0` (`192.168.200.42`) atau `tailscale0` (`100.110.195.31`) plus resolusi hostname `ubuntu` / `ROS_IP` akan menghindarkan NAT hop melalui `192.168.2.1`.

---

## 3. Graph ROS 1 Aktif & Autostart Services

### 3.1 Systemd Services Aktif saat Boot
* `robodog-lidar.service` (enabled) → `/lslidar_driver_node`
* `robodog-realsense.service` (enabled) → `/camera/realsense2_camera` & `/camera/realsense2_camera_manager`
* `robodog-rosbridge.service` (enabled) → `/rosbridge_websocket` & `/rosapi`

### 3.2 Node Aktif Default
`/camera/realsense2_camera`, `/camera/realsense2_camera_manager`, `/lslidar_driver_node`, `/nx2app`, `/qnx2ros`, `/ros2qnx`, `/ros_mcp_manager_3009_1797136232029`, `/rosapi`, `/rosbridge_websocket`, `/rosout`, `/sensor_checker`.

> **Temuan Penting:** `/move_base` **TIDAK berjalan otomatis saat boot** (`ERROR: Parameter [/move_base] is not set`). Stack navigasi pabrik (`~/lite_cog/nav`) dijalankan *on-demand* via skrip `/home/ysc/lite_cog/system/scripts/nav/start_nav*.sh`. Ini sangat menguntungkan karena kita dapat menjalankan `move_base` melalui overlay workspace `~/social_nav_ws` tanpa perlu mematikan service bawaan apa pun.

### 3.3 Wiring Topic Penting
* `/cmd_vel` (`geometry_msgs/Twist`): di-subscribe oleh `/ros2qnx` (terdapat handle publisher dari `/ros_mcp_manager_...`).
* `/cmd_vel_corrected` (`geometry_msgs/Twist`): juga di-subscribe oleh `/ros2qnx` (saat ini belum ada publisher aktif).
* `/scan` (`sensor_msgs/LaserScan`): dipublikasikan `/lslidar_driver_node` (saat ini belum ada subscriber ketika `move_base` belum dinyalakan).
* `/rslidar_points` (`sensor_msgs/PointCloud2`): dipublikasikan `/lslidar_driver_node`.
* `/leg_odom` bertipe `geometry_msgs/PoseWithCovarianceStamped`, sedangkan `/leg_odom2` bertipe `nav_msgs/Odometry` (keduanya dari `/qnx2ros`).

---

## 4. RealSense RGB-D Intrinsics, Extrinsics & Alignment

| Stream | Topic | Frame ID | Resolusi | Intrinsics ($f_x, f_y, c_x, c_y$) |
| :--- | :--- | :--- | :--- | :--- |
| **Color** | `/camera/color/image_raw` & `/compressed` | `camera_color_optical_frame` | `848 × 480` | `fx=604.02, fy=603.34, cx=433.14, cy=251.74` |
| **Depth** | `/camera/depth/image_rect_raw` | `camera_depth_optical_frame` | `424 × 240` | `fx=212.47, fy=212.47, cx=215.07, cy=123.11` |

* **Alignment Status:** `/camera/aligned_depth_to_color/image_raw` **TIDAK dipublikasikan** (`Unknown topic`), dan **FOV Color berbeda dengan Depth** (`604/2 = 302 ≠ 212.47`), sehingga koordinat piksel RGB **tidak bisa** langsung dipakai untuk lookup depth tanpa proyeksi.
* **Extrinsics Tersedia:** `/camera/extrinsics/depth_to_color` dipublikasikan (`translation ≈ [0.01511, -0.00005, 0.00020] m`, rotasi mendekati identitas).
* **TF Static:** `camera_link` → `camera_depth_frame` → `camera_depth_optical_frame` dan `camera_link` → `camera_color_frame` → `camera_color_optical_frame`.

---

## 5. Stack Navigasi Pabrik & Paket ROS / Python Terpasang

### 5.1 Konfigurasi Navigasi Pabrik (`~/lite_cog/nav`)
* Launch utama: `/home/ysc/lite_cog/nav/src/navigation/launch/navigation.launch`
* Parameter YAML:
  * `move_base_params.yaml`
  * `common_costmap_params.yaml`
  * `local_costmap_params.yaml`
  * `global_costmap_params.yaml`
  * `global_planner_params.yaml`
  * `teb_local_planner_params.yaml`
* Skrip startup navigasi: `/home/ysc/lite_cog/system/scripts/nav/start_nav.sh` (dan varian map lab lainnya).

### 5.2 Paket ROS 1 Terpasang (`rospack list`)
* **Tersedia:** `move_base`, `move_base_msgs`, `costmap_2d`, `costmap_converter`, `clear_costmap_recovery`, **`teb_local_planner`**, `realsense2_camera`, `mbf_costmap_core`.
* **Tidak tersedia default:** `dwa_local_planner`, `people_msgs`, `social_navigation_layers`.

### 5.3 Runtime Python Sistem ROS 1 (`Python 3.8.10`)
* **Sudah terpasang:** `tensorrt 8.5.2.2`, `onnxruntime 1.15.1`, `cv2 4.2.0`, `scipy 1.3.3`, `torchvision`, `rospy`, `tf2_ros`, `cv_bridge`.
* **Belum terpasang di Python sistem:** `torch`, `ultralytics`, `filterpy`, `people_msgs`.

### 5.4 Detail Konfigurasi `move_base` Pabrik (dari `docs/robot_factory_backup/`)
* **Robot Footprint:** `[[-0.3, -0.2], [-0.3, 0.2], [0.3, 0.2], [0.3, -0.2]]` ($60 \times 40\text{ cm}$, `footprint_padding: 0.01`, `resolution: 0.05 m/cell`).
* **Costmap Layers:** `static_layer` + `voxel_layer` (sumber: `rslidar_points`, `PointCloud2`, `sensor_frame: rslidar`, `obstacle_range: 2.5 m`, `raytrace_range: 3.0 m`, `min_obstacle_height: 0.1`, `max_obstacle_height: 2.0`) + `inflation_layer` (`inflation_radius: 0.35 m`, `cost_scaling_factor: 5.0`).
* **Ukuran Costmap:** `local_costmap` (`8 × 8 m`, `rolling_window: true`, `global_frame: map`, `robot_base_frame: base_link`, `update_frequency: 3 Hz`), `global_costmap` (`100 × 100 m`).
* **Static TF di `navigation.launch`:** `base_link -> rslidar` (`0.16 0 0.45 1.57 0 0`). *(Catatan: `base_link -> camera_link` belum didefinisikan di `navigation.launch` sehingga perlu diverifikasi/ditambahkan di Fase 3.2).*
* **Localization (`start_nav.sh`):** Menggunakan `hdl_localization` (`local_rslidar_imu.launch`).
* **Global & Local Planner:** `global_planner/GlobalPlanner` (`use_dijkstra: true`, `lethal_cost: 253`, `neutral_cost: 30`, `cost_factor: 3`, **`planner_frequency: 0.0`**) + `teb_local_planner/TebLocalPlannerROS` (`controller_frequency: 5`, `odom_topic: leg_odom`, `max_vel_x: 0.5`, `max_vel_y: 0.5`, `max_vel_theta: 1.0`, `include_dynamic_obstacles: true`, `weight_obstacle: 100`, `weight_viapoint: 50`).
* **Catatan Kritis Integrasi TEB + Social Costmap:** `teb_local_planner` secara langsung hanya memperlakukan sel costmap bernilai `LETHAL_OBSTACLE` (254) sebagai obstacle, sedangkan `GlobalPlanner` membaca soft cost (`1..252`). Oleh karena itu, overlay kita akan: (a) mengaktifkan replanning global periodik (`planner_frequency: 1.5–2.0 Hz`) dengan `AsymmetricSocialLayer` di `global_costmap` agar TEB mengikuti *via-points* yang melengkung secara sosial, (b) menetapkan `LETHAL_OBSTACLE` untuk Zona Intimate ($r \le 0.45\text{ m}$) di `local_costmap`, serta (c) menggabungkannya dengan modifier kecepatan **SFM** dan *safety clamping* ketat (`|vx| <= 0.35`, `|vy| <= 0.20`, `|wz| <= 0.50`).

---

## 6. Implikasi Desain Teknis (Langsung Dipakai ke Fase Berikutnya)
1. **Local Planner Resmi = `teb_local_planner`:** Modul 2 (`AsymmetricSocialLayer`) & Modul 3 diintegrasikan langsung di atas konfigurasi `teb_local_planner` pabrik.
2. **Module 1 Native Python 3.8 + TensorRT 8.5:** Tidak perlu mencampur `conda` dengan ROS 1 Noetic! Inferensi YOLO dijalankan memakai **`tensorrt 8.5.2.2` FP16 `.engine`** (dengan fallback `onnxruntime 1.15.1`), dipadukan ByteTrack + 2D Kalman Filter berbasis **NumPy/SciPy** murni (tanpa dependensi `torch`/`ultralytics`/`filterpy` saat runtime di robot).
3. **Custom Message `lite3_social_nav/TrackedPersons.msg`:** Karena `people_msgs` tidak terpasang di Jetson maupun image dasar Noetic, kita definisikan pesan `TrackedPerson.msg` & `TrackedPersons.msg` sendiri di dalam package `lite3_social_nav` (nol dependensi `apt` tambahan).
4. **Proyeksi Depth Vectorized `depth_to_color`:** Karena `aligned_depth_to_color` tidak aktif dan FOV berbeda (`848×480` vs `424×240`), Modul 1 memproyeksikan titik depth `424×240` ke frame `camera_color_optical_frame` menggunakan matriks intrinsik + ekstrinsik `/camera/extrinsics/depth_to_color` tanpa mengubah `robodog-realsense.service` bawaan.

---

## 7. Checklist Penutup Sub-fase 1.1
* [x] Audit host Rockchip (`192.168.2.1`) vs Jetson Orin NX (`192.168.1.103`)
* [x] Dokumentasi active ROS graph, RealSense intrinsics/extrinsics, dan paket terpasang
* [x] Salin konfigurasi YAML & launch bawaan pabrik dari `/home/ysc/lite_cog/nav/src/navigation/{config,launch}` dan `start_nav.sh` ke `docs/robot_factory_backup/` untuk referensi footprint & TF frame.
