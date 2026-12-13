# Phase 1.1: Audit Read-Only Perception Host & Lingkungan Jaringan

## 1. Informasi Lingkungan Developer Laptop
Hasil inspeksi langsung pada laptop developer:
* **OS:** Ubuntu 24.04.4 LTS (`noble`, kernel `7.0.0-44-generic` x86_64)
* **ROS Native:** Tidak terpasang (`/opt/ros` tidak ada)
* **Docker:** Terpasang (`Docker version 29.1.3`) — siap digunakan untuk container **ROS 1 Noetic** pada Sub-fase 1.2.
* **GPU Laptop:** Tidak ada GPU NVIDIA (`CPU-only`).
* **Interface Jaringan Aktif saat Audit:**
  * `wlp1s0`: `192.168.2.16/26` (Gateway/AP `192.168.2.1`, neighbor `192.168.2.10` tercatat di ARP table)
  * `enx5aa430c7e19e`: `10.212.103.116/24` (default route internet)

## 2. Informasi Awal Perception Host (dari Handoff & Screenshot `jetson_release`)
* **Platform:** NVIDIA Jetson Orin NX Developer Kit (`p3767-0000`, 16GB RAM, NV Power Mode `[3]: 25W`)
* **OS & JetPack:** Ubuntu 20.04 Focal (`5.10.120-tegra`), **JetPack 5.1.2** (`L4T 35.4.1`)
* **Libraries Onboard:** CUDA `11.4.315`, cuDNN `8.6.0.166`, TensorRT `8.5.2.2`, VPI `2.3.9`

## 3. Topologi Koneksi SSH Robot (Terkonfirmasi)
Robot menggunakan koneksi **2-hop SSH** dari laptop ke Jetson Orin NX:
1. **Hop 1 (`ysc@192.168.2.1`):** Host AP Wi-Fi robot (Rockchip / router internal di subnet `192.168.2.0/26`).
2. **Hop 2 (`ysc@192.168.1.103`):** Extension **Jetson Orin NX** di jaringan internal `192.168.1.0/24`.

Untuk akses **1 langkah langsung** dari laptop developer ke Jetson Orin NX, gunakan SSH `ProxyJump`:
```bash
ssh -J ysc@192.168.2.1 ysc@192.168.1.103
```
*(Percobaan `ssh -o BatchMode=yes` langsung ke `192.168.1.103` dari laptop sebelumnya timeout karena subnet `192.168.1.0/24` berada di balik hop `192.168.2.1`.)*

## 4. Langkah Pengambilan Data Audit (Read-Only)
Skrip audit read-only telah disiapkan di [scripts/audit_jetson_readonly.sh](file:///home/kresna/Documents/mobrot-FP/scripts/audit_jetson_readonly.sh) (tidak mengubah file apa pun di robot).

Setelah dijalankan pada Perception Host, bagian di bawah ini akan dilengkapi sebelum commit Sub-fase 1.1:
* [ ] IP aktif Jetson Orin NX & Rockchip + peran masing-masing host
* [ ] Path catkin workspace bawaan pabrik & mekanisme autostart
* [ ] Backup file YAML & launch `move_base` ke `docs/robot_factory_backup/`
* [ ] Local planner aktif (`DWA` / `TEB`), footprint robot, serta wiring `/cmd_vel` vs `/cmd_vel_corrected`
* [ ] Resolusi RGB-D RealSense, optical frames, dan status `align_depth`
* [ ] Paket ROS 1 & Python/PyTorch/TensorRT/Ultralytics yang tersedia di Jetson Orin NX
