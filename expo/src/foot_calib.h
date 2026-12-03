#ifndef FOOT_CALIB_H_
#define FOOT_CALIB_H_
// Kalibrasi bawaan 6 sensor tekanan (urutan L1 L2 L3 R1 R2 R3).
// Hasil ./kalibrasi_kaki (robot digantung lalu berdiri rata). k = 1/(Vberdiri - V0), satuan 1/V.
// F (newton) dihitung di node: F = k * (V - v0) * f_stand, dengan f_stand = massa*g/6 (3.11 kg -> ~5.08 N).
// Letakkan file ini di: src/expo/src/foot_calib.h
// Kalau ada ~/.ros/foot_cal.txt (hasil cop_setup.py), angka di file itu dipakai MENGGANTIKAN ini.
static float foot_v0[6] = {0.217f, 0.256f, 0.143f, 0.129f, 0.399f, 0.310f};
static float foot_k[6]  = {5.151f, 4.673f, 10.296f, 9.950f, 10.403f, 10.610f};
#endif
