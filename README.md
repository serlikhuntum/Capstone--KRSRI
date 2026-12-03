# Hexapod SAR Robot — CoP (Center of Pressure) & Tripod Gait

Robot hexapod (6 kaki, 18 servo) berbasis ROS untuk aplikasi *Search and Rescue* (deteksi korban via kamera), dilengkapi sistem sensor tekanan kaki (FSR) untuk menghitung **Center of Pressure (CoP)** secara real-time dan memvisualisasikannya di RViz, guna memvalidasi kualitas pola jalan **tripod gait**.

## Daftar Isi
- [Fitur](#fitur)
- [Hardware](#hardware)
- [Arsitektur / Alur Data](#arsitektur--alur-data)
- [Struktur Package](#struktur-package)
- [Instalasi & Build](#instalasi--build)
- [Menjalankan Robot](#menjalankan-robot)
- [Kalibrasi Sensor Kaki (wajib sebelum uji CoP)](#kalibrasi-sensor-kaki-wajib-sebelum-uji-cop)
- [Topik & Service ROS](#topik--service-ros)
- [Visualisasi RViz](#visualisasi-rviz)
- [Status & Kendala Saat Ini](#status--kendala-saat-ini)
- [Rencana Pengembangan](#rencana-pengembangan)

## Fitur
- Gait **tripod** 6 kaki (3 kaki menapak bergantian membentuk segitiga tumpu).
- 6x sensor tekanan kaki (FSR) → estimasi gaya (Newton) per kaki + status kontak (menapak/terangkat).
- Perhitungan **CoP** real-time: `CoP = Σ(Fᵢ·pᵢ) / ΣFᵢ`, hanya dari kaki yang menapak.
- Visualisasi langsung di **RViz**: heksagon tumpu, bola kaki (hijau = menapak, oranye = terangkat), panah gaya, titik CoP, dan panel angka.
- Kalibrasi otomatis (*tare* + *acuan berdiri*) agar beban ke-6 kaki terbaca rata saat robot berdiri datar.
- Deteksi korban (*victim detection*) via kamera + model SSD-MobileNet (`jetson-inference`).
- Sensor jarak (VL53L0X x4) untuk deteksi rintangan, IMU (BNO055) untuk orientasi, sensor IR untuk keamanan.
- Jembatan web via `rosbridge_websocket` untuk integrasi dashboard/monitoring eksternal.
- Logging CoP ke CSV (`/tmp/cop_log.csv`) untuk analisis pola gait pasca-uji.

## Hardware
| Komponen | Fungsi |
|---|---|
| Jetson Nano | Komputer utama (ROS node, inference kamera) |
| 18x Servo (Dynamixel + PCA9685) | Penggerak 3 sendi x 6 kaki |
| 6x FSR (RFP602) + ADS1115 | Sensor tekanan telapak kaki → estimasi gaya tumpu |
| BNO055 | IMU (yaw/roll/pitch) |
| VL53L0X x4 | Sensor jarak (rintangan) |
| Sensor IR x2 | Deteksi objek/keamanan |
| Kamera | Deteksi korban (SSD-MobileNet ONNX) |

Massa robot acuan: **3.11 kg** (dipakai untuk konversi tegangan sensor → Newton, lihat `foot_filter.h`).

## Arsitektur / Alur Data
1. **6x sensor FSR** → dibaca **ADS1115** → diproses `foot_runner.h` (jalan di node `sensor` atau `foot_force_node`).
2. Node tersebut menerbitkan dua topik: `/foot_force` (tegangan mentah, V) dan `/foot_state` (gaya dalam N + status kontak per kaki, hasil olahan `foot_filter.h`).
3. Topik `/foot_state` dikonsumsi oleh dua node secara paralel:
   - **`subbb`** (fungsi `cop_update()` di `inverse.cpp`) — menjalankan gait, menerbitkan `/leg_phase` (fase ayun/tumpu tiap kaki), dan mencatat log ke `/tmp/cop_log.csv`.
   - **`cop_viz.py`** — menerbitkan `/cop/markers` (MarkerArray untuk RViz), `/cop/xy` (`Float32MultiArray`: `x_mm, y_mm, F_total, valid, n_kaki`), dan `/cop/point` (`PointStamped`).
Urutan kaki konsisten di semua topik: **L1, L2, L3, R1, R2, R3** (+X = depan, +Y = kiri).

## Struktur Package
| Folder | File | Keterangan |
|---|---|---|
| `src/` | `sensor.cpp` | Node `sensor`: IMU + VL53L0X + IR + servo + FSR (dipakai `expo.launch`) |
| `src/` | `foot_force_node.cpp` | Node khusus FSR saja, tanpa IMU/kamera (dipakai `cop.launch`) |
| `src/` | `subbb.cpp` | Node gait utama (tripod walk, kontrol servo Dynamixel, tombol fisik) |
| `src/` | `korbannn.cpp` | Deteksi korban (kamera + jetson-inference) |
| `src/` | `servopubb.cpp`, `servosubb.cpp`, `stopp.cpp`, `publish.cpp` | Node pendukung servo/kontrol lain |
| `src/` | `kalibrasi_kaki.cpp` | Tool CLI kalibrasi awal sensor FSR (v0, k per kaki) |
| `src/` | `test_foot.cpp` | Tool cek pemetaan kaki sensor |
| `include/` | `foot_filter.h` | Pengolah sinyal FSR: tare, auto-zero, histeresis kontak, skala Newton |
| `include/` | `foot_runner.h` | Loop baca sensor + publish `/foot_force`, `/foot_state` |
| `include/` | `inverse.cpp`, `inverse_header.h` | Kinematika kaki, trayektori gait, `cop_update()` |
| `include/` | `foot_calib.h` | Kalibrasi bawaan (v0/k) hasil `kalibrasi_kaki` |
| `scripts/` | `cop_viz.py` | Visualisasi RViz + publish `/cop/xy`, `/cop/point` |
| `scripts/` | `cop_setup.py` | Wizard kalibrasi: TARE → ACUAN BERDIRI → cek rata |
| `launch/` | `expo.launch` | Program lengkap (sensor + subbb + korbannn + cop_viz + rosbridge) |
| `launch/` | `cop.launch` | Khusus uji CoP (foot_force_node + subbb + cop_viz [+ rviz opsional]) |
| `rviz/` | `cop.rviz` | Konfigurasi RViz siap pakai |

## Instalasi & Build
Prasyarat: ROS (Melodic/Noetic), Jetson Nano dengan `JetsonGPIO`, `dynamixel_sdk`, `jetson-inference`/`jetson-utils`, CUDA.

```bash
cd ~/syerli_ws
catkin_make
source devel/setup.bash
```

## Menjalankan Robot
**Operasional penuh** (sensor lengkap + gait + deteksi korban + visualisasi CoP):
```bash
roslaunch expo expo.launch
```
RViz tidak otomatis menyala di launch ini — buka terpisah dengan konfigurasi yang sudah disediakan:
```bash
rosrun rviz rviz -d $(rospack find expo)/rviz/cop.rviz
```

**Khusus uji CoP** (tanpa IMU/kamera, RViz otomatis via argumen):
```bash
roslaunch expo cop.launch rviz:=true
```
> Jangan jalankan node `sensor` (dari `expo.launch`) bersamaan dengan `foot_force_node` (dari `cop.launch`) — keduanya membaca I2C yang sama dan menerbitkan `/foot_state` yang sama.

## Kalibrasi Sensor Kaki (wajib sebelum uji CoP)
Agar gaya ke-6 kaki terbaca rata saat berdiri datar, jalankan wizard kalibrasi setiap setelah sensor/kabel diubah:
```bash
rosrun expo cop_setup.py
```
Alurnya:
1. **TARE** — robot diangkat (kaki menggantung, tidak disentuh) → semua F dinolkan.
2. **ACUAN BERDIRI** — robot diletakkan di lantai datar, 6 kaki menapak, diam 3 detik → tiap kaki diskalakan ke `m·g/6`.
3. Script otomatis memvalidasi: **lolos** jika selisih gaya terbesar-terkecil < 10% dan CoP dalam radius 5 mm dari pusat.

Hasil kalibrasi tersimpan otomatis di `~/.ros/foot_cal.txt` dan dimuat ulang setiap node start (tidak perlu diulang tiap kali robot dinyalakan, kecuali sensor/kabel berubah).

Untuk menggeser titik nol CoP secara halus setelah kalibrasi:
```bash
rosservice call /cop/zero         # ukur offset 2 detik, 6 kaki menapak
rosservice call /cop/zero_clear   # hapus offset
```

## Topik & Service ROS
| Topik/Service | Tipe | Keterangan |
|---|---|---|
| `/foot_force` | `Float32MultiArray[6]` | Tegangan mentah sensor (V) |
| `/foot_state` | `Float32MultiArray[15]` | Gaya (N) + status kontak per kaki + status umum |
| `/foot_tare` | `std_msgs/Empty` | Trigger tare (nol sensor) |
| `/foot_stand_ref` | `std_msgs/Empty` | Trigger acuan berdiri (ratakan skala) |
| `/leg_phase` | `Int32MultiArray[6]` | 1 = kaki sedang fase ayun, dari node gait |
| `/cop/markers` | `visualization_msgs/MarkerArray` | Visualisasi RViz |
| `/cop/xy` | `Float32MultiArray` | `[x_mm, y_mm, F_total_N, valid, n_kaki_menapak]` |
| `/cop/point` | `geometry_msgs/PointStamped` | Titik CoP (meter) |
| `/cop/zero`, `/cop/zero_clear` | `std_srvs/Trigger` | Nol-kan / hapus offset CoP |

## Visualisasi RViz
Fixed Frame: `map` (TF `map → base_link` dipublish otomatis oleh `cop_viz.py`). Tampilan menunjukkan:
- Bola **hijau** = kaki menapak, **oranye** = kaki terangkat.
- Panah kuning tegak di tiap kaki menapak, tinggi sebanding gaya (N).
- Segi-banyak biru = poligon tumpu (dari kaki yang menapak saja).
- Titik **merah** = CoP.
- Panel teks: nilai F per kaki, F total, dan label pola tumpu (`TRIPOD A`, `TRIPOD B`, `6 KAKI`, atau `TIDAK BERSIH`).

## Status & Kendala Saat Ini
- Kalibrasi *tare* + *acuan berdiri* berhasil: selisih gaya antar-kaki saat berdiri 6 kaki rata **6.8%**, CoP di pusat (**±1 mm**).
- Pola tripod bergantian (segitiga bersih A/B) sudah terbentuk **±62%** durasi pengujian jalan (dari 0% sebelum kalibrasi); sisanya transisi wajar saat kaki mendarat/lepas landas.
- **Kendala terbuka**: beban di dalam satu segitiga tumpu masih berat sebelah — satu kaki (R3) menahan hingga ±3.5x beban kaki lain dalam grup tripod yang sama, meski saat berdiri 6 kaki bebannya sudah rata. Diduga titik berat (CoG) robot belum tepat di tengah saat alas tumpu menyempit jadi 3 kaki; masih diisolasi apakah penyebabnya statis (distribusi bobot komponen) atau dinamis (inersia/PID saat melangkah).
- Pengujian masih di lantai datar, belum mencakup rintangan.

## Rencana Pengembangan
- [ ] Uji distribusi beban saat robot diam pada pose tripod statis (isolasi penyebab CoG vs dinamika gait).
- [ ] Perbaikan keseimbangan beban tripod (penyesuaian fisik bobot komponen dan/atau kompensasi trayektori gait).
- [ ] Tambah pengulangan pengujian pola jalan untuk validasi konsistensi.
- [ ] Lanjut ke pengujian CoP & gait di atas rintangan.

---
*Dikembangkan di atas ROS1 (Melodic/Noetic), diuji di Jetson Nano.*
