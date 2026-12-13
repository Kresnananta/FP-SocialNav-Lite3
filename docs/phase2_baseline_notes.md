# Phase 2.3: Verifikasi Baseline `move_base` (Tanpa Manusia)

Dokumen ini mencatat konfigurasi baseline `move_base` (`GlobalPlanner` + `TebLocalPlannerROS` + `AMCL`), hasil uji *offline dry-run*, dan log uji gerak fisik awal di lahan kosong tengah lab ($660 \times 300\text{ cm}$).

---

## 1. Checklist Keselamatan Operasional (Wajib Sebelum `enable_motion:=true`)
* [ ] Robot dalam mode **Stand** stabil di lantai datar.
* [ ] Lahan kosong tengah lab ($660 \times 300\text{ cm}$) bersih tanpa manusia dan ada ruang bebas minimal radius $1.5\text{ m}$ di sekitar robot.
* [ ] Satu operator memegang **remote/gamepad fisik** siap menekan E-Stop / manual override kapan saja.
* [ ] Batas kecepatan TEB baseline terkunci ketat: $|v_x| \le 0.35\text{ m/s}$, $|v_y| \le 0.20\text{ m/s}$, $|\omega_z| \le 0.50\text{ rad/s}$.
* [ ] Sudah memverifikasi posisi `AMCL` (`2D Pose Estimate`) di RViz sehingga `/scan` menempel akurat ke dinding `maps/lab_660x300.yaml` pada mode dry-run (`enable_motion:=false`).

---

## 2. Verifikasi Offline Dry-Run (`enable_motion:=false`)
Pengujian *offline dry-run* dilakukan di container ROS 1 Noetic memutar ulang `bags/04_crossing_group.bag` (`maps/lab_660x300.yaml`, `AMCL initial_pose: (-2.0, -2.0, 0.0)`, goal `(-0.5, -2.0)`):
* **GlobalPlanner:** Jalur valid terbit dengan `61` pose (`/move_base/GlobalPlanner/plan`).
* **TebLocalPlannerROS (`/cmd_vel_dryrun`):** Menghasilkan perintah gerak ter-clamp ketat:
  * Maksimum observasi: `|vx| = 0.350 m/s`, `|vy| = 0.003 m/s`, `|wz| = 0.036 rad/s` (seluruhnya di bawah batas aman `0.35 / 0.20 / 0.50`).
* **Isolasi Aktuator:** `rostopic info /cmd_vel` mengonfirmasi tidak ada publisher aktif ke `/cmd_vel` saat `enable_motion:=false`.
* **Temuan Penting yang Diperbaiki dari Konfigurasi Pabrik:**
  1. `clearing_rotation_allowed` diubah dari `true` ke **`false`** pada [baseline_move_base_params.yaml](file:///home/kresna/Documents/mobrot-FP/src/lite3_social_nav/config/baseline_move_base_params.yaml) karena `rotate_recovery` bawaan mengabaikan batas kecepatan TEB dan memancarkan `wz = 1.0 rad/s`.
  2. `GlobalPlanner` pada [baseline_global_planner.yaml](file:///home/kresna/Documents/mobrot-FP/src/lite3_social_nav/config/baseline_global_planner.yaml) diubah dari `use_quadratic: false, neutral_cost: 30, cost_factor: 3` ke **`use_quadratic: true, neutral_cost: 66, cost_factor: 0.55, default_tolerance: 0.3`** guna mencegah kegagalan *gradient-path* dan menangani goal yang menyentuh sel inflasi secara halus.
  3. `TebLocalPlannerROS` pada [baseline_teb_params.yaml](file:///home/kresna/Documents/mobrot-FP/src/lite3_social_nav/config/baseline_teb_params.yaml) diset `costmap_converter_plugin: "costmap_converter::CostmapToPolygonsDBSMCCH"`, `costmap_converter_spin_thread: false`, `shrink_horizon_backup: false`, dan `oscillation_recovery: false` untuk mencegah *race-condition SIGSEGV (`exit code -11`)* di ROS 1 Noetic. Uji regresi offline mengarahkan goal langsung ke sel terinflasi `(-3.5, -2.0)` lalu `(-0.5, -2.0)` terverifikasi aman (`Plan messages: 4`, `NO_CRASH`).

---

## 3. Log Uji Gerak Fisik Baseline (Arena Kosong, Tanpa Manusia)

| Trial | Kondisi | Pose Awal AMCL Valid? | Berhasil Sampai Goal? | Catatan Perilaku Gerak / `/cmd_vel` |
| :---: | :--- | :---: | :---: | :--- |
| 1 | Area terbuka (abu-abu), Retroid Pocket **Smart Sensing → `Navigation`** | `[x]` | `[x]` | Lite 3 berjalan mulus menuju goal hingga **`GOAL Reached!`**, respons `/cmd_vel` → `/ros2qnx` normal dan stabil. |
| 2 | Edge-case: klik goal ke dalam zona terinflasi / berwarna `(0.657, -0.968)` | `[x]` | `[-]` | Memicu TEB `-11` saat `costmap_converter_spin_thread: true` & `default_tolerance: 0.0` (sudah diperbaiki & lolos uji regresi offline `NO_CRASH`). |
