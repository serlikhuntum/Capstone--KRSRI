# Implementation Center of Pressure pada Robot Hexapod KRSRI

Hexapod SAR Robot — CoP (Center of Pressure) & Tripod Gait
Robot hexapod (6 kaki, 18 servo) berbasis ROS untuk aplikasi Search and Rescue (deteksi korban via kamera), dilengkapi sistem sensor tekanan kaki (FSR) untuk menghitung Center of Pressure (CoP) secara real-time dan memvisualisasikannya di RViz, guna memvalidasi kualitas pola jalan tripod gait.

Massa robot acuan: 3.11 kg (dipakai untuk konversi tegangan sensor → Newton, lihat foot_filter.h).
FSR x6 → ADS1115 → foot_runner.h (node "sensor" / "foot_force_node")
                       → /foot_force   (tegangan mentah, V)
                       → /foot_state   (gaya N + status kontak per kaki, via foot_filter.h)
                                │
                 ┌──────────────┴───────────────┐
                 ▼                               ▼
        subbb (gait + cop_update()        cop_viz.py
        di inverse.cpp)                   → /cop/markers   (RViz MarkerArray)
        → /leg_phase (fase ayun/tumpu)     → /cop/xy        (Float32MultiArray: x_mm,y_mm,F_total,valid,n_kaki)
        → /tmp/cop_log.csv                 → /cop/point     (PointStamped)

# Struktur Package 
src/expo/
├── src/
│   ├── sensor.cpp          # node "sensor": IMU + VL53L0X + IR + servo + FSR (dipakai expo.launch)
│   ├── foot_force_node.cpp # node khusus FSR saja, tanpa IMU/kamera (dipakai cop.launch)
│   ├── subbb.cpp           # node gait utama (tripod walk, kontrol servo Dynamixel, tombol fisik)
│   ├── korbannn.cpp        # deteksi korban (kamera + jetson-inference)
│   ├── servopubb.cpp / servosubb.cpp / stopp.cpp / publish.cpp
│   ├── kalibrasi_kaki.cpp  # tool CLI kalibrasi awal sensor FSR (v0, k per kaki)
│   └── test_foot.cpp       # tool cek pemetaan kaki sensor
├── include/
│   ├── foot_filter.h       # pengolah sinyal FSR: tare, auto-zero, histeresis kontak, skala Newton
│   ├── foot_runner.h       # loop baca sensor + publish /foot_force, /foot_state
│   ├── inverse.cpp / inverse_header.h  # kinematika kaki, trayektori gait, cop_update()
│   └── foot_calib.h        # kalibrasi bawaan (v0/k) hasil kalibrasi_kaki
├── scripts/
│   ├── cop_viz.py          # visualisasi RViz + publish /cop/xy, /cop/point
│   └── cop_setup.py        # wizard kalibrasi: TARE → ACUAN BERDIRI → cek rata
├── launch/
│   ├── expo.launch         # program lengkap (sensor + subbb + korbannn + cop_viz + rosbridge)
│   └── cop.launch          # khusus uji CoP (foot_force_node + subbb + cop_viz [+ rviz opsional])
└── rviz/cop.rviz           # konfigurasi RViz siap pakai

# Menjalankan Robot
roslaunch expo expo.launch # Operasional penuh 
rosrun rviz rviz -d $(rospack find expo)/rviz/cop.rviz # Untuk menjalankan Rviz
rosrun expo cop_setup.py # Agar gaya ke-6 kaki terbaca rata saat berdiri datar.
rosservice call /cop/zero & rosservice call /cop/zero_clear   # Untuk menggeser titik nol CoP secara halus setelah kalibrasi.

# Visualisasi RViz
Fixed Frame: map (TF map → base_link dipublish otomatis oleh cop_viz.py). Tampilan menunjukkan:

- Bola hijau = kaki menapak, oranye = kaki terangkat.
- Panah kuning tegak di tiap kaki menapak, tinggi sebanding gaya (N).
- Segi-banyak biru = poligon tumpu (dari kaki yang menapak saja).
- Titik merah = CoP.
- Panel teks: nilai F per kaki, F total, dan label pola tumpu (TRIPOD A, TRIPOD B, 6 KAKI, atau TIDAK BERSIH).

# Status & Kendala Saat Ini
Kalibrasi tare + acuan berdiri berhasil: selisih gaya antar-kaki saat berdiri 6 kaki rata 6.8%, CoP di pusat (±1 mm).
Pola tripod bergantian (segitiga bersih A/B) sudah terbentuk ±62% durasi pengujian jalan (dari 0% sebelum kalibrasi); sisanya transisi wajar saat kaki mendarat/lepas landas.
Kendala terbuka: beban di dalam satu segitiga tumpu masih berat sebelah — satu kaki (R3) menahan hingga ±3.5x beban kaki lain dalam grup tripod yang sama, meski saat berdiri 6 kaki bebannya sudah rata. Diduga titik berat (CoG) robot belum tepat di tengah saat alas tumpu menyempit jadi 3 kaki; masih diisolasi apakah penyebabnya statis (distribusi bobot komponen) atau dinamis (inersia/PID saat melangkah).
Pengujian masih di lantai datar, belum mencakup rintangan.
