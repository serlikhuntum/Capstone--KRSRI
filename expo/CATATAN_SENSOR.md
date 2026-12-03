# Sensor tekanan kaki: kaki terangkat = 0.00, menapak > 2.00

Alur data
  sensor / foot_force_node  --(/foot_state: F[6], kontak[6], status)-->  subbb (CoP)  &  cop_viz.py (RViz /cop/markers)
  (ADS1115 -> foot_runner.h -> foot_filter.h)

Setelah `catkin_make`:
1. Kalibrasi ulang (skala baru: berdiri rata ~ FOOT_F_STAND = 5.0):
     ./kalibrasi_kaki cal   -> tempel foot_v0 / foot_k ke src/foot_calib.h (satu-satunya tempat kalibrasi)
2. Jalankan roslaunch expo expo.launch (atau rosrun expo foot_force_node untuk uji sensor saja).
3. Robot DIANGKAT, kaki tidak disentuh:  rostopic pub -1 /foot_tare std_msgs/Empty
   (log: "TARE OK. v0 baru: ..."). Semua F harus 0.00. Setelah itu letakkan robot: F > 2.00 di kaki yang menapak.
4. RViz: topik /cop/markers, Fixed Frame = frame_id di launch (default base_link). Hentikan cop_node.py lama.

Parameter di include/foot_filter.h: FOOT_F_STAND, FOOT_ON (2.0), FOOT_OFF (1.5), FOOT_ON_SAMPLES, FOOT_TARE_SEC.
Opsional: <param name="auto_tare_on_start" value="true"/> pada node sensor (robot harus diangkat saat start).
