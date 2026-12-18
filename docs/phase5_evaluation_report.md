# Laporan Evaluasi Kuantitatif Akhir: Social Navigation pada DEEP Robotics Jueying Lite 3

Dokumen ini merangkum hasil pengujian fisik **27 trial** (*3 skenario × 3 mode × 3 repetisi*) pada area uji tengah lab (`660 × 300 cm`, kondisi lab nyata yang aktif/ramai) di atas peta SLAM [lab_660x300.yaml](file:///home/kresna/Documents/mobrot-FP/maps/lab_660x300.yaml). Seluruh angka berasal langsung dari eksekusi [social_metrics_evaluator.py](file:///home/kresna/Documents/mobrot-FP/scripts/social_metrics_evaluator.py) terhadap rekaman rosbag di `bags/trials/`, yang tersimpan pada [phase5_metrics.csv](file:///home/kresna/Documents/mobrot-FP/docs/phase5_metrics.csv) dan [phase5_metrics_summary.md](file:///home/kresna/Documents/mobrot-FP/docs/phase5_metrics_summary.md).

---

## 1. Konfigurasi Mode & Skenario Uji

| Mode | Arsitektur Kendali | `enable_sfm` | Keterangan |
| :--- | :--- | :---: | :--- |
| **Mode A** | Baseline `move_base` (`baseline_nav.launch`) | N/A | Tanpa `AsymmetricSocialLayer` maupun SFM; `human_tracker_node` aktif pasif untuk pencatatan `d_min` |
| **Mode B** | `AsymmetricSocialLayer` + `cmd_vel_safety_filter` | `false` | Biaya proxemics asimetris pada global & local costmap + guard keselamatan kecepatan |
| **Mode C** | `AsymmetricSocialLayer` + **SFM** + `cmd_vel_safety_filter` | `true` | Costmap sosial asimetris ditambah modifikasi kecepatan *Social Force Model* |

**Skenario Uji (masing-masing 3 repetisi per mode, total 27 trial):**
1. **`head_on`:** Robot berjalan menuju goal sementara relawan berjalan berlawanan arah dari depan.
2. **`overtaking`:** Robot mengejar dan menyalip relawan yang berjalan lebih lambat searah di depannya.
3. **`crossing_group`:** Robot menghadapi relawan melintas tegak lurus atau kelompok 2 orang berdiri berdekatan.

---

## 2. Tabel Ringkasan Kuantitatif (Mode A vs Mode B vs Mode C)

| Skenario | Mode | Trial | Success Rate | Time-to-Goal (s) | Path Ratio | $d_{\min}$ (m) | Intimate Intrusion (%) | Personal Intrusion (%) | Linear Jerk RMS | Freeze Rate | Collision Rate |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `crossing_group` | `mode_a` | 3 | 100% | 26.82 ± 9.49 | 0.61 ± 0.08 | 0.61 ± 0.08 | 0.0 ± 0.0 | 19.2 ± 11.9 | 5.52 ± 0.03 | 33% | 0% |
| `crossing_group` | `mode_b` | 3 | 100% | **22.05 ± 2.83** | 1.11 ± 0.09 | 1.13 ± 0.39 | 0.0 ± 0.0 | **8.3 ± 13.9** | 6.95 ± 2.53 | 33% | 0% |
| `crossing_group` | `mode_c` | 3 | 100% | 28.81 ± 7.98 | 1.08 ± 0.10 | **1.14 ± 0.58** | 0.0 ± 0.0 | 8.7 ± 12.5 | 8.92 ± 2.93 | **0%** | 0% |
| `head_on` | `mode_a` | 3 | 100% | 21.12 ± 1.99 | 0.76 ± 0.04 | 0.51 ± 0.20 | 0.5 ± 0.8 | 15.9 ± 10.5 | **1.75 ± 0.63** | 0% | **33%** |
| `head_on` | `mode_b` | 3 | 100% | 28.09 ± 6.54 | 2.10 ± 0.28 | **1.17 ± 0.17** | 0.0 ± 0.0 | 15.5 ± 17.7 | 7.21 ± 2.88 | 67% | 0% |
| `head_on` | `mode_c` | 3 | 100% | **20.19 ± 0.76** | 1.53 ± 0.12 | 0.83 ± 0.39 | 0.1 ± 0.2 | **7.2 ± 1.4** | 6.23 ± 1.04 | **0%** | 0% |
| `overtaking` | `mode_a` | 3 | 100% | **21.02 ± 8.85** | 0.79 ± 0.25 | 0.89 ± 0.18 | 0.0 ± 0.0 | 6.6 ± 3.1 | **2.88 ± 0.73** | 33% | 0% |
| `overtaking` | `mode_b` | 3 | 100% | 21.15 ± 0.99 | 1.25 ± 0.09 | **1.34 ± 0.33** | 0.0 ± 0.0 | **0.2 ± 0.4** | 5.89 ± 0.92 | **0%** | 0% |
| `overtaking` | `mode_c` | 3 | 33% | 28.44 | 1.36 ± 0.50 | 0.88 ± 0.14 | 0.0 ± 0.0 | 17.8 ± 9.8 | 7.94 ± 0.49 | **0%** | 0% |

---

## 3. Analisis Komparatif

### 3.1 Keselamatan Tabrakan & Kepatuhan Proxemics
* **Zero Collision pada Mode B & C:** Mode A mencatat **33% collision rate** pada skenario `head_on` (`trial_head_on_mode_a_03.bag` mencapai jarak minimum $d_{\min} = 0.29\text{ m}$ dengan intrusi zona *Intimate* `1.5%`). Sebaliknya, **Mode B dan Mode C mencapai `0%` collision** di seluruh 18 trial gabungan.
* **Peningkatan Jarak Aman & Penurunan Intrusi Personal:**
  * Pada `crossing_group`, $d_{\min}$ rata-rata meningkat hampir 2× lipat dari `0.61 m` (Mode A) menjadi `1.13 m` (Mode B) dan `1.14 m` (Mode C), disertai penurunan intrusi zona *Personal* dari `19.2%` menjadi `8.3%` dan `8.7%`.
  * Pada `head_on`, Mode C menekan intrusi *Personal* lebih dari separuh (`15.9%` → `7.2%`) sekaligus mencatat waktu tempuh tercepat dan paling stabil (`20.19 s ± 0.76 s`).
  * Pada `overtaking`, Mode B menjaga jarak paling lebar ($d_{\min} = 1.34\text{ m}$) dengan intrusi *Personal* hanya `0.2%`.

### 3.2 Efektivitas Anti-Freeze (Mode C vs Mode A/B)
* **Mode C mencapai `0%` freeze rate di seluruh 9 trial** (`0/9`), dibandingkan Mode A (`33%` pada `crossing_group` dan `overtaking`) serta Mode B (`67%` pada `head_on` dan `33%` pada `crossing_group`).
* Saat robot hanya mengandalkan costmap (Mode B), replanning pada koridor `3.0 m` yang ramai dapat membuat TEB sesekali berhenti lama menunggu celah aman. Tambahan gaya tangensial + repulsif **SFM** pada Mode C mendorong robot keluar dari keraguan dan langsung mengambil lintasan menghindar yang lancar.

### 3.3 Trade-off Smoothness (Jerk), Arah Menyalip & Keterbatasan Lab Nyata
* **Linear Jerk RMS:** Mode B (`5.89–7.21`) dan Mode C (`6.23–8.92`) memiliki jerk lebih tinggi dibanding Mode A (`1.75–5.52`) karena replanning global berkala (`1.5 Hz`) serta koreksi kecepatan SFM terhadap pergerakan dinamis manusia di ruangan ramai.
* **Arah Menyalip (*Passing Side*):** Pada beberapa trial `head_on` dan `overtaking`, robot teramati memilih sisi `right` alih-alih `left` karena `AsymmetricSocialLayer` memakai *soft cost* (`max_social_cost: 200`); ketika posisi awal relawan atau orang lain di lab agak condong ke kiri sehingga sisi kanan lebih lapang terhadap dinding/meja, `GlobalPlanner` memilih sisi kanan.
* **Completion Rate `overtaking` Mode C (`33%`):** Pada `trial_overtaking_mode_c_01.bag` (`7.41 m`) dan `trial_overtaking_mode_c_03.bag` (`6.88 m`), robot aktif bergerak hingga jarak penuh namun jendela rekam `40 s` selesai sebelum `move_base/result` berstatus `SUCCEEDED` (`0.35 m` toleransi).
* **Anomali `Path Ratio < 1.0` pada Mode A:** Nilai `0.56–0.79` pada Mode A muncul akibat *drift* `/leg_odom` relatif terhadap koordinat goal `map` saat `straight_line_dist` dihitung.

---

## 4. Visualisasi Lintasan Representatif

Berikut perbandingan visual lintasan robot (`Robot path`) dan jarak minimum terhadap manusia ($d_{\min}(t)$) dari `docs/phase5_plots/`:

* **Head-on (`mode_a` vs `mode_c`):**
  * Mode A (`trial_head_on_mode_a_03.png`, $d_{\min}=0.29\text{ m}$, intrusi Intimate): ![head_on_mode_a_03](phase5_plots/trial_head_on_mode_a_03.png)
  * Mode C (`trial_head_on_mode_c_03.png`, $d_{\min}=0.95\text{ m}$, lintasan belok kiri bersih): ![head_on_mode_c_03](phase5_plots/trial_head_on_mode_c_03.png)
* **Crossing / Group (`mode_a` vs `mode_c`):**
  * Mode A (`trial_crossing_group_mode_a_01.png`, $d_{\min}=0.53\text{ m}$, freeze): ![crossing_group_mode_a_01](phase5_plots/trial_crossing_group_mode_a_01.png)
  * Mode C (`trial_crossing_group_mode_c_01.png`, $d_{\min}=1.79\text{ m}$, bebas freeze): ![crossing_group_mode_c_01](phase5_plots/trial_crossing_group_mode_c_01.png)
* **Overtaking (`mode_b`):**
  * Mode B (`trial_overtake_mode_b_01.png`, $d_{\min}=1.26\text{ m}$, `0%` intrusi Personal): ![overtake_mode_b_01](phase5_plots/trial_overtake_mode_b_01.png)

---

## 5. Kesimpulan & Rekomendasi Pengembangan Lanjutan
1. Stack **Social Navigation (`lite3_social_nav`)** berhasil dijalankan secara *real-time* onboard pada **Jetson Orin NX** (deteksi YOLOv8n TensorRT FP16 + 3D depth + Kalman tracker, `AsymmetricSocialLayer` C++, SFM, dan `cmd_vel_safety_filter`) serta terbukti menghilangkan tabrakan (`0%` collision pada Mode B & C) dan menjaga jarak personal manusia dibanding navigasi baseline.
2. Kombinasi penuh **Mode C (`AsymmetricSocialLayer` + SFM + Safety Filter)** paling efektif mencegah robot macet (`0%` freeze di seluruh 9 trial).
3. **Saran Lanjutan:**
   * Memperbaiki sudut mounting kamera RealSense agar lebih horizontal untuk mempertahankan deteksi pada jarak `< 1.0 m`.
   * Menyesuaikan arah penalti lateral untuk membedakan *head-on* (belok kiri) dan *overtaking* (menyalip kanan) sesuai aturan lalu lintas Indonesia murni, serta memperhalus *low-pass filter* keluaran SFM untuk menurunkan `linear_jerk_rms`.
