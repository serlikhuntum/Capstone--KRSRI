#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Setup CoP satu kali jalan: TARE (kaki terangkat) -> ACUAN BERDIRI (berdiri rata) -> cek F tiap kaki rata & CoP ~ (0,0).
Jalankan setelah `roslaunch expo cop.launch` (atau `rosrun expo foot_force_node`):
    rosrun expo cop_setup.py
Hasil kalibrasi disimpan otomatis oleh node sensor ke ~/.ros/foot_cal.txt dan dipakai lagi saat node start.
Python 2.7 / 3.
"""
from __future__ import division, print_function
import sys
import time
import rospy
from std_msgs.msg import Empty, Float32MultiArray

try:
    ask = raw_input          # python 2
except NameError:
    ask = input              # python 3

NAMES = ["L1", "L2", "L3", "R1", "R2", "R3"]
PX = [128.17, 0.0, -128.17, 128.17, 0.0, -128.17]
PY = [74.0, 148.0, 74.0, -74.0, -148.0, -74.0]

last = {"msg": None, "t": 0.0}


def cb(m):
    if len(m.data) >= 13:
        last["msg"] = list(m.data)
        last["t"] = time.time()


def wait_data(timeout=5.0):
    t0 = time.time()
    while time.time() - t0 < timeout and not rospy.is_shutdown():
        if last["msg"] is not None and time.time() - last["t"] < 0.5:
            return True
        time.sleep(0.05)
    return False


def sample(sec):
    """rata-rata F, kontak, dan CoP selama `sec` detik"""
    n = 0
    sF = [0.0] * 6
    con = [0] * 6
    cx = cy = 0.0
    nc = 0
    t0 = time.time()
    while time.time() - t0 < sec and not rospy.is_shutdown():
        m = last["msg"]
        if m is not None and m[12] == 0:
            F = [0.0 if f != f else f for f in m[0:6]]
            for i in range(6):
                sF[i] += F[i]
                con[i] += 1 if m[6 + i] > 0.5 else 0
            tot = sum(F[i] for i in range(6) if m[6 + i] > 0.5)
            if tot >= 2.0:
                cx += sum(F[i] * PX[i] for i in range(6) if m[6 + i] > 0.5) / tot
                cy += sum(F[i] * PY[i] for i in range(6) if m[6 + i] > 0.5) / tot
                nc += 1
            n += 1
        time.sleep(0.02)
    if n == 0:
        return None
    return [f / n for f in sF], [c / n for c in con], (cx / nc if nc else 0.0), (cy / nc if nc else 0.0)


def main():
    rospy.init_node("cop_setup")
    rospy.Subscriber("/foot_state", Float32MultiArray, cb, queue_size=1)
    pub_tare = rospy.Publisher("/foot_tare", Empty, queue_size=1)
    pub_ref = rospy.Publisher("/foot_stand_ref", Empty, queue_size=1)
    time.sleep(1.0)
    if not wait_data():
        print("GAGAL: tidak ada /foot_state. Jalankan dulu: roslaunch expo cop.launch")
        return 1

    print("\n=== LANGKAH 1: TARE (nol sensor) ===")
    ask("ANGKAT robot (semua kaki menggantung, jangan disentuh), lalu tekan Enter... ")
    pub_tare.publish(Empty())
    time.sleep(3.5)
    r = sample(1.0)
    if r is None or max(r[0]) != 0.0:
        print("TARE belum bersih (F tidak nol). Lihat log foot_force_node: 'TARE OK' / 'TARE DITOLAK'. Ulangi skrip.")
        return 1
    print("TARE OK: semua F = 0.00")

    print("\n=== LANGKAH 2: ACUAN BERDIRI ===")
    ask("Letakkan robot di lantai DATAR, pose berdiri (siap), keenam kaki menapak, diam. Tekan Enter... ")
    time.sleep(1.0)
    r = sample(1.0)
    if r is None or min(r[1]) < 0.9:
        print("Tidak semua kaki terbaca menapak (kontak %s). Pastikan keenam kaki menapak (F >= 2 N), ulangi." %
              " ".join("%s=%.0f%%" % (NAMES[i], 100 * r[1][i]) for i in range(6)) if r else "tidak ada data")
        return 1
    pub_ref.publish(Empty())
    print("Mengukur acuan 3 detik, JANGAN gerakkan robot...")
    time.sleep(4.0)

    print("\n=== HASIL (rata-rata 3 detik) ===")
    r = sample(3.0)
    if r is None:
        print("Tidak ada data.")
        return 1
    F, con, cx, cy = r
    mean = sum(F) / 6.0
    spread = (max(F) - min(F)) / mean * 100 if mean > 0 else 999
    print("F (N)  : " + "  ".join("%s=%.2f" % (NAMES[i], F[i]) for i in range(6)))
    print("rata-rata %.2f N | selisih terbesar-terkecil %.1f%% | CoP = (%.1f, %.1f) mm" % (mean, spread, cx, cy))
    ok = spread < 10.0 and abs(cx) < 5.0 and abs(cy) < 5.0 and min(con) > 0.9
    if ok:
        print("\nRATA. Kalibrasi tersimpan di ~/.ros/foot_cal.txt (dipakai otomatis tiap node start).")
        return 0
    print("\nBELUM RATA. Cek log foot_force_node: 'ACUAN BERDIRI OK' atau 'DITOLAK'. Pastikan 6 kaki menapak & robot diam, ulangi skrip.")
    return 1


if __name__ == "__main__":
    sys.exit(main())
