# Dataset Rosbag untuk Pengembangan & Validasi Offline

File `.bag` tidak di-commit ke Git (diabaikan melalui `.gitignore`), sedangkan skrip perekam dan manifest ini dilacak untuk memastikan reproduksibilitas.

## Skenario Dataset Uji (Robot Diam dalam Mode Stand)
Rekam 4 bag di area uji tengah lab ($660 \times 300\text{ cm}$) menggunakan [scripts/record_social_bag.sh](file:///home/kresna/Documents/mobrot-FP/scripts/record_social_bag.sh):

| Nama Bag | Durasi Saran | Deskripsi Skenario | Tujuan Validasi |
| :--- | :---: | :--- | :--- |
| `01_static_human` | `20 s` | 1 orang berdiri diam bertahap di jarak ~1.5 m, ~2.5 m, ~3.5 m depan kamera RealSense | Kalibrasi jarak 3D RGB-D vs `/scan` LiDAR (Sub-fase 3.2) |
| `02_head_on` | `25 s` | 1 orang berjalan lurus mendekati robot dari ~4.5 m hingga ~1.0 m lalu berbelok | Uji ByteTrack ID & Kalman Filter kecepatan (Sub-fase 3.3) |
| `03_overtaking` | `25 s` | 1 orang berjalan pelan menjauh searah kamera | Uji estimasi arah gerak & *asymmetric forward cost* |
| `04_crossing_group` | `30 s` | 1 orang melintas kiri–kanan tegak lurus + 2 orang berdiri berdampingan (`< 1.5 m`) | Uji *group space* & multi-person tracking |

## Cara Merekam dari Laptop
```bash
./scripts/record_social_bag.sh 01_static_human 20
./scripts/record_social_bag.sh 02_head_on 25
./scripts/record_social_bag.sh 03_overtaking 25
./scripts/record_social_bag.sh 04_crossing_group 30
```

## Cara Memutar Ulang Secara Offline (Docker Mode Offline)
```bash
./docker/start_dev.sh
# di dalam container:
roslaunch lite3_social_nav offline_bag_validation.launch bag_file:=/ws/bags/01_static_human.bag rviz:=true
```
