# Project Handoff Context: Social Navigation on DEEP Robotics Jueying Lite 3

## 1. Project Overview & Objective
* **Platform:** DEEP Robotics Jueying Lite 3 (Perception / Pro variant dengan onboard computing unit).
* **Goal:** Mengimplementasikan sistem **Social Navigation** (navigasi otonom yang mematuhi aturan proxemics dan perilaku sosial manusia di lingkungan dinamis seperti koridor atau ruangan berpenghuni) di atas stack navigasi ROS yang sudah ada pada robot.
* **Current Status:** 
  * Hardware fisik dalam kondisi normal dan dapat dioperasikan.
  * Koneksi SSH dari laptop developer ke Perception Host robot sudah berhasil melalui Wi-Fi bawaan robot.
  * Sistem operasi robot menjalankan **ROS 1 Noetic** dengan seluruh driver sensor (Intel RealSense RGB-D, RoboSense 3D LiDAR), bridge kontrol aktuator, dan paket navigasi standar **`move_base`** sudah aktif secara otomatis (*autostart* saat booting).

---

## 2. System & Network Architecture

### 2.1 Compute Units & IP Topology
Robot menggunakan arsitektur komputasi terpisah dalam satu jaringan lokal (`192.168.1.0/24`):
1. **Motion Control Host (`192.168.1.120`):**
   * Menjalankan low-level *balance controller*, kinematika kaki, dan menerima perintah gerak via UDP port `43893`.
2. **Perception / Application Host (`192.168.1.103` / `192.168.1.105`):**
   * Menjalankan Ubuntu Linux + **ROS 1 Noetic**.
   * Menjadi tempat berjalannya `roscore`, driver kamera RealSense, driver LiDAR RoboSense, bridge UDP ke Motion Host, dan `move_base`.
   * Akses SSH: `ssh ysc@<PERCEPTION_HOST_IP>`.
3. **Developer Laptop (Ubuntu Linux):**
   * Terhubung ke jaringan robot (Wi-Fi hotspot robot atau Ethernet statis `192.168.1.50/24`).
   * Dapat difungsikan sebagai node komputasi eksternal (*ROS Multi-Machine*) untuk menjalankan inferensi model *deep learning* berat (seperti YOLOv8/YOLOv11 + ByteTrack) agar tidak membebani CPU onboard robot.

---

## 3. Active ROS 1 Environment & Topic Inventory

Berdasarkan hasil inspeksi langsung (`rostopic list`) pada Perception Host, berikut adalah inventaris topic ROS 1 yang sudah aktif secara default:

### 3.1 Perception & Sensors
* **RGB-D Camera (Intel RealSense):**
  * `/camera/color/image_raw` (`sensor_msgs/Image`) & `/camera/color/image_raw/compressed`
  * `/camera/color/camera_info` (`sensor_msgs/CameraInfo`)
  * `/camera/depth/image_rect_raw` (`sensor_msgs/Image`) & `/camera/depth/image_rect_raw/compressedDepth`
  * `/camera/depth/camera_info` (`sensor_msgs/CameraInfo`)
  * `/camera/depth/color/points` (`sensor_msgs/PointCloud2`)
  * `/camera/extrinsics/depth_to_color`
* **3D LiDAR (RoboSense):**
  * `/rslidar_points` (`sensor_msgs/PointCloud2`) — raw 3D point cloud.
  * `/scan` (`sensor_msgs/LaserScan`) — proyeksi 2D laser scan untuk costmap/SLAM.

### 3.2 Motion Control & State Estimation
* **Velocity Commands (Input ke Robot):**
  * `/cmd_vel` (`geometry_msgs/Twist`) — input kecepatan linear $(v_x, v_y)$ dan angular $(\omega_z)$.
  * `/cmd_vel_corrected` (`geometry_msgs/Twist`) — output kecepatan hasil koreksi/filter.
  * `/simple_cmd`, `/complex_cmd`, `/commands/joy_raw` — kontrol mode tingkat tinggi & input gamepad.
* **Odometry, IMU & Joint Feedback:**
  * `/leg_odom`, `/leg_odom2` (`nav_msgs/Odometry`)
  * `/imu/data` (`sensor_msgs/Imu`)
  * `/joint_states` (`sensor_msgs/JointState`)
  * `/tf` — pohon transformasi koordinat aktif.
  * `/robot_basic_state`, `/handle_state`, `/battery_level`

### 3.3 Navigation Stack (`move_base`)
* `/move_base/goal` (`move_base_msgs/MoveBaseActionGoal`)
* `/move_base/cancel` (`actionlib_msgs/GoalID`)
* `/move_base/feedback` (`move_base_msgs/MoveBaseActionFeedback`)
* `/move_base/result` (`move_base_msgs/MoveBaseActionResult`)
* `/move_base/status` (`actionlib_msgs/GoalStatusArray`)

### 3.4 System Health Diagnostics
* `/sensor_status/realsense_isalive`
* `/sensor_status/lidar_isalive`
* `/sensor_status/odom_isalive`, `/sensor_status/odom2_isalive`
* `/sensor_status/imu_isalive`
* `/sensor_status/joint_isalive`
* `/sensor_status/ultrasound_isalive`

---

## 4. Target Architecture for Social Navigation

Karena `move_base` dan seluruh driver sensor sudah berjalan, pengembangan difokuskan pada penambahan **3 modul inti** di atas arsitektur yang ada:

```text
[RealSense RGB-D] ──► [Node 1: Human Detection & 3D Tracking] ──► (/human_tracks: pos + vel)
                                                                          │
[RoboSense LiDAR] ──► (/scan) ──► [move_base Costmap2D] ◄─────────────────┘
                                    ├─ Static Map Layer (SLAM)
                                    ├─ Obstacle Layer (/scan)
                                    └─ [Node 2: Asymmetric Social Costmap Layer (Proxemics)]
                                              │
                                              ▼
                                  [Node 3: Local Planner / SFM / DWA / TEB]
                                              │
                                              ▼
                                         (/cmd_vel) ──► [Lite 3 Motion Host]
```

### Module 1: Human Detection & 3D Tracking Node
* **Input:** `/camera/color/image_raw` (atau `/compressed`), `/camera/depth/image_rect_raw`, `/camera/depth/camera_info`, dan `/tf`.
* **Processing:**
  1. Deteksi objek kelas `person` menggunakan **YOLOv8 / YOLOv11** dan pelacakan ID konsisten menggunakan **ByteTrack** atau **DeepSORT**.
  2. Ekstraksi jarak kedalaman (*depth*) dari titik tengah (atau median ROI) bounding box pada `/camera/depth/image_rect_raw`.
  3. Deproyeksi piksel $(u, v, d)$ menjadi koordinat 3D kamera $(X_c, Y_c, Z_c)$ menggunakan matriks intrinsik dari `/camera/depth/camera_info`.
  4. Transformasi koordinat ke frame global (`map` atau `odom`) menggunakan `tf2_ros`.
  5. Estimasi vektor kecepatan planar manusia $(v_x, v_y)$ dan arah hadap (*heading*) $\theta$ menggunakan Kalman Filter atau finite-difference terfilter antar-frame.
* **Output:** Custom topic atau `people_msgs/People` / `pedsim_msgs/TrackedPersons` berisi `[id, x, y, vx, vy, theta]`.

### Module 2: Social Costmap Layer (Proxemics Modeling)
* **Integration:** Plugin `costmap_2d::Layer` pada `move_base` (dapat mengadaptasi paket ROS 1 `social_navigation_layers` atau membuat custom C++ plugin).
* **Behavior:**
  * Memetakan fungsi Gaussian 2D asimetris pada `local_costmap` (dan opsional `global_costmap`) untuk setiap manusia terdeteksi.
  * **Zona Intimate ($r \approx 0.45\text{ m}$):** *Lethal / Inscribed cost* (robot dilarang masuk).
  * **Zona Personal ($r \approx 1.2\text{ m}$) & Social ($r \approx 2.0 - 3.6\text{ m}$):** *Cost* tinggi yang diperpanjang secara asimetris ke arah vektor kecepatan manusia $(v_x, v_y)$ agar robot tidak memotong jalur berjalan manusia dari depan, serta memberi preferensi menyalip dari sisi samping yang aman.

### Module 3: Socially-Aware Local Trajectory Execution
* **Integration:** Konfigurasi parameter `base_local_planner` pada `move_base` (misalnya `teb_local_planner` atau `dwa_local_planner`) yang diselaraskan dengan bobot `SocialCostmapLayer`, atau mengimplementasikan *Social Force Model (SFM)* sebagai *velocity modifier* sebelum dipublikasikan ke `/cmd_vel`.
* **Safety Constraints:**
  * Batasi kecepatan linear maksimum pada pengujian awal (`max_vel_x <= 0.4 m/s`, `max_vel_theta <= 0.6 rad/s`).
  * Implementasikan *watchdog timeout* pada `/cmd_vel` (jika data tracking atau sensor terhenti, kirim kecepatan `0.0`).

---

## 5. Immediate Action Plan & Development Roadmap

AI Agent harus membantu user mengeksekusi tahapan berikut secara berurutan:

1. **Phase 1: Workspace Inspection & Multi-Machine ROS Setup**
   * Periksa isi catkin workspace yang ada di Perception Host robot (misal `~/catkin_ws` atau `~/lite3_ws`) dan baca konfigurasi file launch `move_base` (`costmap_common_params.yaml`, `local_costmap_params.yaml`, `global_costmap_params.yaml`, `base_local_planner_params.yaml`).
   * Konfigurasikan variabel lingkungan `ROS_MASTER_URI` dan `ROS_IP` antara laptop Ubuntu dan Perception Host robot agar node di laptop dapat berkomunikasi dua arah dengan `roscore` di robot.
2. **Phase 2: Static Mapping & Baseline Navigation Verification**
   * Rekam rosbag (`/scan`, `/tf`, `/leg_odom`, `/imu/data`, `/camera/...`) atau jalankan SLAM (`gmapping` / `cartographer` / `slam_toolbox`) untuk membuat peta statis area pengujian.
   * Uji pengiriman goal navigasi standar ke `/move_base/goal` tanpa rintangan manusia untuk memverifikasi respons `/cmd_vel` dan pergerakan fisik Lite 3.
3. **Phase 3: Human 3D Tracking Pipeline Development**
   * Buat package ROS 1 baru (misalnya `lite3_social_nav`).
   * Tulis node Python/C++ untuk deteksi manusia + proyeksi 3D depth + transformasi `tf` ke frame `odom`/`map`, serta visualisasikan hasilnya menggunakan `visualization_msgs/MarkerArray` di **RViz**.
4. **Phase 4: Social Costmap Integration & Parameter Tuning**
   * Integrasikan `social_navigation_layers` (atau custom costmap plugin) ke dalam parameter YAML `move_base` robot.
   * Validasi perubahan costmap di RViz saat manusia berjalan mendekati robot.
5. **Phase 5: Scenario Testing & Evaluation**
   * Uji 3 skenario utama *Social Navigation*:
     1. **Head-on Passing:** Robot dan manusia berpapasan dari arah berlawanan di koridor.
     2. **Overtaking:** Robot menyalip manusia yang berjalan searah lebih lambat.
     3. **Crossing / Group Avoidance:** Manusia melintas tegak lurus atau berdiri berkelompok di jalur robot.
   * Catat metrik evaluasi: *minimum interpersonal distance*, *path smoothness / jerk*, *time-to-goal*, dan *collision/freeze rate*.

---

## 6. Operational Safety Rules (CRITICAL for AI Agent)
* **Physical Safety First:** Lite 3 adalah robot berkaki dengan aktuator torsi tinggi. Robot **wajib** dalam posisi berdiri stabil (*Stand* mode) di lantai datar dengan ruang bebas minimal radius $1.5\text{ m}$ sebelum node yang memublikasikan `/cmd_vel` dijalankan.
* **Preserve Existing System:** Jangan menimpa atau menghapus workspace/launch file bawaan pabrik secara langsung tanpa membuat backup atau overlay catkin workspace terpisah (`~/social_nav_ws`).
* **Velocity Clamping:** Setiap kode baru yang memublikasikan ke `/cmd_vel` harus menyertakan pembatas kecepatan (*clamp*) yang ketat (`|vx| <= 0.35 m/s`, `|vy| <= 0.2 m/s`, `|wz| <= 0.5 rad/s`) selama fase pengujian awal.