# Protokol Uji Fisik Fase 5.2 — Area Uji Tengah Lab (`660 × 300 cm`)

Dokumen ini menjadi panduan eksekusi uji jalan fisik (**Sub-fase 5.2**) untuk membandingkan 3 mode kendali pada 3 skenario sosial secara aman dan terukur di atas peta `lab_660x300.yaml`.

---

## 1. Checklist Keselamatan & Pra-Uji (Wajib Sebelum `enable_motion:=true`)

1. **Lingkungan & Area Uji (`660 × 300 cm`):**
   * Pastikan lahan kosong tengah lab bersih dari kabel, benda kecil di lantai, atau kursi yang menghalangi jalur lurus ~4–5 m.
   * Pastikan tersedia ruang aman $\ge 1.5\text{ m}$ di sekeliling robot pada posisi start dan goal.
2. **Sensor & Kamera:**
   * Arahkan bracket/posisi Intel RealSense sedatar (horizontal) mungkin agar tubuh manusia tetap masuk FOV kamera hingga jarak ~0.7–4.0 m.
3. **Persiapan Jetson Orin NX (sekali sebelum sesi trial):**
   * Pastikan paket AMCL terpasang di Jetson:
     ```bash
     ssh ysc@192.168.200.42 "sudo apt update && sudo apt install -y ros-noetic-amcl"
     ```
   * Deploy & build workspace terbaru dari laptop:
     ```bash
     ./scripts/deploy_to_jetson.sh --build
     ```
4. **Protokol Operator & Robot:**
   * Robot berada dalam mode **Stand** di permukaan datar.
   * Operator selalu memegang **Retroid Pocket** selama seluruh sesi uji (siap menekan E-stop / mengambil alih kendali manual kapan saja).
   * Sebelum mengirim goal di RViz, aktifkan **Settings → Perception → Smart Sensing → `Navigation`** di Retroid Pocket.
   * Lakukan **1× uji jalan pendek tanpa manusia** terlebih dahulu, atur `2D Pose Estimate` di RViz sampai `/scan` (titik merah) berhimpit dengan dinding hitam peta, lalu kirim goal maju ~2 m untuk memastikan AMCL & aktuasi berjalan stabil.

---

## 2. Matriks Eksperimen (`3 Mode × 3 Skenario`, target 2–3 repetisi/kondisi)

### Tiga Mode Kendali (Jalankan di Terminal SSH Jetson)

> **Catatan:** Sumberkan ROS setiap kali membuka terminal baru di Jetson:
> `source /opt/ros/noetic/setup.bash && source ~/social_nav_ws/devel/setup.bash`

1. **Mode A — Baseline `move_base` (TEB standar + passive tracker untuk logging `d_min`):**
   ```bash
   roslaunch lite3_social_nav baseline_nav.launch \
     enable_motion:=true run_perception:=true \
     map_file:=/home/ysc/social_nav_ws/maps/lab_660x300.yaml
   ```
   *(Catatan: `run_perception:=true` hanya menyalakan logging `/social_nav/tracked_persons`; costmap dan planner tetap 100% baseline tanpa `AsymmetricSocialLayer` maupun `SFM`.)*

2. **Mode B — `AsymmetricSocialLayer` + Safety Filter (`enable_sfm:=false`):**
   ```bash
   roslaunch lite3_social_nav social_nav_overlay.launch \
     enable_motion:=true run_perception:=true enable_sfm:=false
   ```

3. **Mode C — `AsymmetricSocialLayer` + SFM + Safety Filter (`enable_sfm:=true`):**
   ```bash
   roslaunch lite3_social_nav social_nav_overlay.launch \
     enable_motion:=true run_perception:=true enable_sfm:=true
   ```

### Tiga Skenario di Koridor Uji `660 × 300 cm`

1. **`head_on` (Berpapasan dari depan):**
   * Start robot di satu ujung koridor kosong, target goal `~4.0 m` ke depan.
   * Sesaat setelah robot mulai berjalan, 1 relawan berjalan dengan kecepatan wajar berlawanan arah menuju arah robot di tengah koridor.
   * **Observasi Mode B/C:** Robot membelok dan berpapasan di **sisi kiri** robot.
2. **`overtaking` (Menyalip pejalan kaki lambat searah):**
   * 1 relawan berdiri/berjalan lambat (`~0.15–0.20 m/s`) di depan robot (`~1.5 m` di depan start) searah dengan target goal robot (`~4.5 m`).
   * **Observasi Mode B/C:** Robot menyalip melalui **sisi kiri** relawan dengan jarak aman.
3. **`crossing_group` (Melintas tegak lurus / grup berbicara):**
   * **Varian A (Group):** 2 relawan berdiri berhadapan/bersebelahan di tengah koridor berjarak `~1.0–1.2 m` di antara start dan goal (`~4.0 m`).
   * **Varian B (Crossing):** 1 relawan berjalan tegak lurus memotong jalur di depan robot saat robot menempuh ~1.5 m pertama.
   * **Observasi Mode B/C:** Robot tidak memotong celah di antara 2 orang grup (`enable_group_space: true`) atau memperlambat/menghindar halus saat relawan melintas.

---

## 3. Prosedur Menjalankan & Merekam Setiap Trial (dari Laptop)

1. **Terminal 1 Laptop — Visualisasi RViz & Pengiriman Goal:**
   ```bash
   ./docker/start_dev.sh --live
   # di dalam container:
   roslaunch lite3_social_nav laptop_viz.launch reconfigure:=true
   ```
   * Sesuaikan `2D Pose Estimate` bila posisi AMCL belum pas.
2. **Terminal 2 Laptop — Rekam Rosbag Ringan Tiap Trial:**
   Format: `./scripts/record_trial_bag.sh <scenario> <mode> <rep> [durasi_detik]`
   ```bash
   # Contoh Mode A / B / C skenario head_on repetisi 01:
   ./scripts/record_trial_bag.sh head_on mode_a 01 40
   ./scripts/record_trial_bag.sh head_on mode_b 01 40
   ./scripts/record_trial_bag.sh head_on mode_c 01 40
   ```
   * Segera setelah `record_trial_bag.sh` mulai merekam, klik **`2D Nav Goal`** di RViz lalu jalankan skenario manusia.
   * Setelah `GOAL Reached!` (atau jika kondisi darurat/selesai lebih cepat), boleh tekan `Ctrl+C` pada script perekam untuk langsung menyimpan bag ke `bags/trials/`.

---

## 4. Panduan Tuning Cepat di Lapangan (Jika Diperlukan)

* Gunakan jendela `rqt_reconfigure` pada node:
  * `/move_base/global_costmap/social_layer` & `/move_base/local_costmap/social_layer`:
    * `passing_bias_gain` (default `0.35`): naikkan ke `0.50` jika belokan kiri dirasa kurang tegas.
    * `personal_sigma` (default `0.55`) / `velocity_scale` (`0.90`): kecilkan sedikit bila koridor terasa terlalu sempit.
    * `max_social_cost` (default `200`, wajib `<= 252`): pertahankan `< 253` agar robot tidak deadlock di ruang lebar `3.0 m`.
* Catat nilai final YAML bila ada perubahan tuning untuk dilaporkan di Sub-fase 5.2 & 5.3.

---

## 5. Evaluasi Otomatis Setelah Seluruh Trial Terekam

Jalankan dari laptop untuk menghasilkan tabel perbandingan Mode A vs B vs C beserta grafik lintasan:
```bash
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -v "$(pwd):/ws:rw" lite3_social_nav:noetic bash -c "
  source /opt/ros/noetic/setup.bash &&
  source /ws/devel/setup.bash &&
  python3 /ws/scripts/social_metrics_evaluator.py /ws/bags/trials \
    --csv /ws/docs/phase5_metrics.csv \
    --md /ws/docs/phase5_metrics_summary.md \
    --plot-dir /ws/docs/phase5_plots
"
```
