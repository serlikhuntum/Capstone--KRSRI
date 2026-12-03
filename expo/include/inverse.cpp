#include <cstring>
#include "inverse_header.h"
// #include "icecream.hpp"
#include <unistd.h>
#include <stdlib.h>
#include <stdio.h>
#include "cmath"
#include <chrono>
auto start_tangga = std::chrono::high_resolution_clock::now();
bool timer_tangga_berjalan = false;
void setPosisiServo(uint8_t dxl_id, uint16_t posisi)
{
    uint8_t dxl_error = 0;
    int dxl_comm_result;
 
    dxl_comm_result = packetHandler->write2ByteTxRx(portHandler, dxl_id, ADDR_AX_GOAL_POSITION, posisi, &dxl_error);
}
// void setPosisiServoSync(uint8_t dxl_id1, uint16_t posisi1, uint8_t dxl_id2, uint16_t posisi2) {
//     dynamixel::GroupSyncWrite groupSyncWrite(portHandler, packetHandler, ADDR_AX_GOAL_POSITION, 2);
 
//     uint8_t param1[2] = {DXL_LOBYTE(posisi1), DXL_HIBYTE(posisi1)};
//     uint8_t param2[2] = {DXL_LOBYTE(posisi2), DXL_HIBYTE(posisi2)};
 
//     groupSyncWrite.addParam(dxl_id1, param1);
//     groupSyncWrite.addParam(dxl_id2, param2);
 
//     groupSyncWrite.txPacket();
//     groupSyncWrite.clearParam();
// }
void setPosisiServoSync(uint8_t dxl_id1, uint16_t posisi1, uint8_t dxl_id2, uint16_t posisi2) {
    // Batasi posisi agar tidak melebihi batas (untuk AX 0–1023)
    if (posisi1 > 1023) posisi1 = 1023;
    if (posisi2 > 1023) posisi2 = 1023;
    // if (posisi3 > 1023) posisi3 = 1023;
 
    dynamixel::GroupSyncWrite groupSyncWrite(portHandler, packetHandler, ADDR_AX_GOAL_POSITION, 2);
 
    uint8_t param1[2] = {DXL_LOBYTE(posisi1), DXL_HIBYTE(posisi1)};
    uint8_t param2[2] = {DXL_LOBYTE(posisi2), DXL_HIBYTE(posisi2)};
    
 
    // Tambahkan parameter servo ke GroupSyncWrite
    if (!groupSyncWrite.addParam(dxl_id1, param1)) {
        printf("Gagal menambahkan parameter untuk ID %d\n", dxl_id1);
    }
    if (!groupSyncWrite.addParam(dxl_id2, param2)) {
        printf("Gagal menambahkan parameter untuk ID %d\n", dxl_id2);
    }
 
    // Kirim paket perintah ke servo
    int dxl_comm_result = groupSyncWrite.txPacket();
    if (dxl_comm_result != COMM_SUCCESS) {
        printf("Gagal mengirim paket: %s\n", packetHandler->getTxRxResult(dxl_comm_result));
    }
 
    // Bersihkan parameter setelah pengiriman
    groupSyncWrite.clearParam();
}
void setPosisiServoSync(uint8_t dxl_id, uint16_t posisi) {
    if (posisi > 1023) posisi = 1023;
 
    // GroupSyncWrite tetap bisa dipakai untuk satu servo, walau kurang efisien
    dynamixel::GroupSyncWrite groupSyncWrite(portHandler, packetHandler, ADDR_AX_GOAL_POSITION, 2);
    uint8_t param[2] = {DXL_LOBYTE(posisi), DXL_HIBYTE(posisi)};
 
    // Hanya tambahkan satu parameter
    groupSyncWrite.addParam(dxl_id, param);
 
    // Kirim paket
    groupSyncWrite.txPacket();
    groupSyncWrite.clearParam();
}
 
// 1. Fungsi Inverse Kinematics (Hanya Menghitung Posisi Sudut)
void inverse_k(uint8_t dxl_id, float x, float y, float z, int kecepatan)
{
    // a. HITUNG THETA Coxa
    theta_c = radToServomx(atan2(y, x));
    x0 = sqrt((y * y) + (x * x));
 
    // b. HITUNG THETA Femur
    x1 = x0 - c;
    theta_f1 = radToServomx(atan2(z, x1));
    a = sqrt((z * z) + (x1 * x1));
    float c_f2 = (pow(f, 2) + pow(a, 2) - pow(t, 2)) / (2 * a * f);
    c_f2 = fmaxf(-1.0f, fminf(1.0f, c_f2));
    theta_f2 = radToServomx(acos(c_f2));
    theta_f = theta_f1 + theta_f2;
 
    float c_t = (pow(f, 2) + pow(t, 2) - pow(a, 2)) / (2 * f * t);
    c_t = fmaxf(-1.0f, fminf(1.0f, c_t));
    theta_t = radToServomx(acos(c_t) - 1.57);
 
    // d. Normalisasi 0 derajat servo
    if (dxl_id == kR1 || dxl_id == kR2 || dxl_id == kR3)
    {
        theta_c_real = 2048 - theta_c;
        theta_f_real = 2048 + theta_f;
        theta_t_real = 2048 - theta_t;
    }
 
    if (dxl_id == kL1 || dxl_id == kL2 || dxl_id == kL3)
    {
        theta_c_real = 2048 - theta_c;
        theta_f_real = 2048 - theta_f;
        theta_t_real = 2048 + theta_t;
    }
 
    // e. Simpan ke array sesuai ID Kaki
    switch (dxl_id)
    {
    case kR1:
        posisi_servo[0] = theta_t_real;
        posisi_servo[1] = theta_f_real;
        posisi_servo[2] = theta_c_real;
        speed_servo[0] = kecepatan;
        speed_servo[1] = kecepatan;
        speed_servo[2] = kecepatan;
        R1_x = x; R1_y = y; R1_z = z;
        break;
    case kR2:
        posisi_servo[3] = theta_t_real;
        posisi_servo[4] = theta_f_real;
        posisi_servo[5] = theta_c_real;
        speed_servo[3] = kecepatan;
        speed_servo[4] = kecepatan;
        speed_servo[5] = kecepatan;
        R2_x = x; R2_y = y; R2_z = z;
        break;
    case kR3:
        posisi_servo[6] = theta_t_real;
        posisi_servo[7] = theta_f_real;
        posisi_servo[8] = theta_c_real;
        speed_servo[6] = kecepatan;
        speed_servo[7] = kecepatan;
        speed_servo[8] = kecepatan;
        R3_x = x; R3_y = y; R3_z = z;
        break;
    case kL1:
        posisi_servo[9] = theta_t_real;
        posisi_servo[10] = theta_f_real;
        posisi_servo[11] = theta_c_real;
        speed_servo[9] = kecepatan;
        speed_servo[10] = kecepatan;
        speed_servo[11] = kecepatan;
        L1_x = x; L1_y = y; L1_z = z;
        break;
    case kL2:
        posisi_servo[12] = theta_t_real;
        posisi_servo[13] = theta_f_real;
        posisi_servo[14] = theta_c_real;
        speed_servo[12] = kecepatan;
        speed_servo[13] = kecepatan;
        speed_servo[14] = kecepatan;
        L2_x = x; L2_y = y; L2_z = z;
        break;
    case kL3:
        posisi_servo[15] = theta_t_real;
        posisi_servo[16] = theta_f_real;
        posisi_servo[17] = theta_c_real;
        speed_servo[15] = kecepatan;
        speed_servo[16] = kecepatan;
        speed_servo[17] = kecepatan;
        L3_x = x; L3_y = y; L3_z = z;
        break;
    }
}
 
// 2. Fungsi Kirim 18 Servo Sekaligus
void kirim_semua_servo()
{
    dynamixel::GroupSyncWrite groupSyncWriteMX(portHandler, packetHandler, ADDR_MX_GOAL_POSITION, LEN_MX_GOAL_POSITION);
 
    for (int i = 0; i < 18; i++)
    {
        param_goal_position[0] = DXL_LOBYTE(posisi_servo[i]);
        param_goal_position[1] = DXL_HIBYTE(posisi_servo[i]);
 
        groupSyncWriteMX.addParam(dxl_idku[i], param_goal_position);
    }
 
    groupSyncWriteMX.txPacket();
    groupSyncWriteMX.clearParam();
}

// Titik nol CoP: hasil `rosservice call /cop/zero` (~/.ros/cop_offset.txt, satuan meter).
static float cop_off_x_mm = 0.0f, cop_off_y_mm = 0.0f;
static void cop_load_offset()
{
    const char *home = getenv("HOME");
    if (!home) return;
    char path[256];
    snprintf(path, sizeof path, "%s/.ros/cop_offset.txt", home);
    FILE *f = fopen(path, "r");
    if (!f) { cop_off_x_mm = cop_off_y_mm = 0.0f; return; }   // file tidak ada = tanpa offset
    float ox, oy;
    if (fscanf(f, "%f %f", &ox, &oy) == 2) { cop_off_x_mm = ox * 1000.0f; cop_off_y_mm = oy * 1000.0f; }
    fclose(f);
}

// =====================================================================================
// CoP: baca gaya telapak (/foot_state) -> hitung CoP -> catat CSV -> (opsional) cetak.
// Tidak ada balancing: fungsi ini TIDAK mengubah posisi/servo apa pun.
//   CoP = sum(F_i * p_i) / sum(F_i)       (p_i = pmrt_leg_x / pmrt_leg_y, mm; hanya kaki yang menapak)
// =====================================================================================
void cop_update()
{
    double now = cop_now();
    static int off_cnt = 0;
    if (off_cnt++ % 200 == 0) cop_load_offset();   // muat ulang tiap ~200 panggilan, jadi /cop/zero baru ikut terbaca
    // ---- gaya & kontak per kaki: sudah diolah node sensor (/foot_state) ----
    bool fok = foot_state_ok.load() && ((now - foot_last_time) < COP_FORCE_TIMEOUT);
    for (int i = 0; i < 6; i++)
    {
        foot_F[i]       = fok ? foot_F_in[i].load() : 0.0f;
        foot_contact[i] = fok && foot_contact_in[i].load();
    }

    // ---- CoP dari kaki yang menapak ----
    pmrt_cop_ok = false;
    pmrt_F_total = 0.0f;
    if (fok)
    {
        double sF = 0, sx = 0, sy = 0;
        for (int i = 0; i < 6; i++)
        {
            float Fi = foot_contact[i] ? foot_F[i] : 0.0f;
            sF += Fi;  sx += Fi * pmrt_leg_x[i];  sy += Fi * pmrt_leg_y[i];
        }
        pmrt_F_total = (float)sF;
        if (sF >= PMRT_F_TOTAL_MIN)
        {
            pmrt_cop_x = (float)(sx / sF) - cop_off_x_mm;
            pmrt_cop_y = (float)(sy / sF) - cop_off_y_mm;
            pmrt_cop_ok = true;
        }
    }

#if COP_LOG_CSV
    {
        static FILE  *csv = nullptr;
        static double t0 = 0;
        static int    fl = 0;
        if (!csv) {
            csv = fopen("/tmp/cop_log.csv", "w");
            if (csv) fprintf(csv, "t,fok,FL1,FL2,FL3,FR1,FR2,FR3,copx,copy,ftot,copok\n");
        }
        if (t0 == 0) t0 = now;
        if (csv) {
            fprintf(csv, "%.4f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.3f,%d\n",
                    now - t0, fok ? 1 : 0,
                    foot_F[0], foot_F[1], foot_F[2], foot_F[3], foot_F[4], foot_F[5],
                    pmrt_cop_x, pmrt_cop_y, pmrt_F_total, pmrt_cop_ok ? 1 : 0);
            if (++fl % 50 == 0) fflush(csv);
        }
    }
#endif

#if COP_PRINT_SUBBB
    static int lg = 0;
    if (++lg % 20 == 0)
    {
        static const char *nm[6] = {"L1", "L2", "L3", "R1", "R2", "R3"};
        char kon[32] = "";
        for (int i = 0; i < 6; i++) if (foot_contact[i]) { strcat(kon, nm[i]); strcat(kon, " "); }
        printf("fok=%d | F L1=%.2f L2=%.2f L3=%.2f R1=%.2f R2=%.2f R3=%.2f | CoP[%s] x=%.1f y=%.1f mm Ftot=%.2f | kontak: %s\n",
               fok ? 1 : 0,
               foot_F[0], foot_F[1], foot_F[2], foot_F[3], foot_F[4], foot_F[5],
               pmrt_cop_ok ? "OK" : "--", pmrt_cop_x, pmrt_cop_y, pmrt_F_total, kon);
    }
#endif
}

void polinomial_trj(uint32_t dxl_id, float xp1, float yp1, float zp1, float xp2, float yp2, float zp2, float xp3, float yp3, float zp3, float xp4, float yp4, float zp4)
{
    float A, B, C, D; // utk perhitungan polinomial
    float px, py, pz; // hasil polinomial
    int nmr_data = 0; // no data array
 
    // hitung end point dengan polinomial
 
    for (float t = 0.0; t <= 1.009; t = t + iterasi)
    {
        // hitung polinomial
        A = pow((1 - t), 3);
        B = 3 * t * pow(1 - t, 2);
        C = 3 * pow(t, 2) * (1 - t);
        D = pow(t, 3);
        px = A * xp1 + B * xp2 + C * xp3 + D * xp4;
        py = A * yp1 + B * yp2 + C * yp3 + D * yp4;
        pz = A * zp1 + B * zp2 + C * zp3 + D * zp4;
 
        // simpan hasil perhitungan
        switch (dxl_id)
        {
 
        case kR1:
            array_px_R1[nmr_data] = px;
            array_py_R1[nmr_data] = py;
            array_pz_R1[nmr_data] = pz;
            break;
        case kR2:
            array_px_R2[nmr_data] = px;
            array_py_R2[nmr_data] = py;
            array_pz_R2[nmr_data] = pz;
            break;
        case kR3:
            array_px_R3[nmr_data] = px;
            array_py_R3[nmr_data] = py;
            array_pz_R3[nmr_data] = pz;
            break;
        case kL1:
            array_px_L1[nmr_data] = px;
            array_py_L1[nmr_data] = py;
            array_pz_L1[nmr_data] = pz;
            break;
        case kL2:
            array_px_L2[nmr_data] = px;
            array_py_L2[nmr_data] = py;
            array_pz_L2[nmr_data] = pz;
            break;
        case kL3:
            array_px_L3[nmr_data] = px;
            array_py_L3[nmr_data] = py;
            array_pz_L3[nmr_data] = pz;
            break;
        }
 
        nmr_data++;
    }
 
    jlh_data = nmr_data;
}
 
void trj_lurus(uint32_t dxl_id, float x0, float y0, float z0, float x1, float y1, float z1)
{
    if (dxl_id < 6) leg_swing[dxl_id] = false;
    float xp1, yp1, zp1; // titik vektor1
    float xp2, yp2, zp2; // titik vektor2
    float xp3, yp3, zp3; // titik vektor3
    float xp4, yp4, zp4; // titik vektor4
 
    // tentukan titik vektor polinomial
    xp1 = x0;
    yp1 = y0;
    zp1 = z0; // P1
    xp2 = x0;
    yp2 = y0;
    zp2 = z0; // P2
    xp3 = x1;
    yp3 = y1;
    zp3 = z1; // P3
    xp4 = x1;
    yp4 = y1;
    zp4 = z1; // P4
    polinomial_trj(dxl_id, xp1, yp1, zp1, xp2, yp2, zp2, xp3, yp3, zp3, xp4, yp4, zp4);
}
 
// trayektori langkah
void trj_langkah(uint32_t dxl_id, float x0, float y0, float z0, float x1, float y1, float zp)
{
    if (dxl_id < 6) leg_swing[dxl_id] = true;
    float xp1, yp1, zp1; // titik vektor1
    float xp2, yp2, zp2; // titik vektor2
    float xp3, yp3, zp3; // titik vektor3
    float xp4, yp4, zp4; // titik vektor4
 
    float z1;
    z1 = (zp - (0.25 * z0)) / 0.75;
    // tentukan titik vektor polinomial
    xp1 = x0;
    yp1 = y0;
    zp1 = z0; // P1
    xp2 = x0;
    yp2 = y0;
    zp2 = z1; // P2
    xp3 = x1;
    yp3 = y1;
    zp3 = z1; // P3
    xp4 = x1;
    yp4 = y1;
    zp4 = z0; // P4
    polinomial_trj(dxl_id, xp1, yp1, zp1, xp2, yp2, zp2, xp3, yp3, zp3, xp4, yp4, zp4);
}
 
// eksekusi trayektori
void trj_start(uint32_t id_kakiR1, uint32_t id_kakiR2, uint32_t id_kakiR3, uint32_t id_kakiL1, uint32_t id_kakiL2, uint32_t id_kakiL3, int kecepatan, int dly_trj)
{
    // Publish fase kaki (swing/stance) untuk cop_node.py (/leg_phase, mask_swing).
    // leg_swing[] sudah di-set oleh trj_langkah()/trj_lurus() sebelum trj_start() ini dipanggil,
    // jadi urutannya pasti sinkron dengan trajektori yang akan dieksekusi di bawah.
    {
        std_msgs::Int32MultiArray ph;
        ph.data.resize(6);
        for (int i = 0; i < 6; i++) ph.data[i] = leg_swing[i] ? 1 : 0;
        leg_phase_pub.publish(ph);
    }
 
    // // Cetak data ke terminal
    // printf("\n=== DATA TRAJEKTORI LANGKAH (BEZIER L1) ===\n");
    // printf("Step,X,Y,Z\n");
    // for (int i = 0; i < jlh_data; i++) {
    //     printf("%d,%.2f,%.2f,%.2f\n", i, array_px_L1[i], array_py_L1[i], array_pz_L1[i]);
    // }
    // printf("===========================================\n\n");
    
    // // Paksa Linux untuk LANGSUNG menampilkan teks di terminal detik ini juga!
    // fflush(stdout); 
 
    for (int i = 0; i < jlh_data; i++)
    {
        cop_update();   // hitung CoP dari gaya telapak terbaru (tanpa koreksi apa pun)
 
        if (id_kakiR1 == kR1) inverse_k(id_kakiR1, array_px_R1[i], array_py_R1[i], array_pz_R1[i], kecepatan);
        if (id_kakiR2 == kR2) inverse_k(id_kakiR2, array_px_R2[i], array_py_R2[i], array_pz_R2[i], kecepatan);
        if (id_kakiR3 == kR3) inverse_k(id_kakiR3, array_px_R3[i], array_py_R3[i], array_pz_R3[i], kecepatan);
        if (id_kakiL1 == kL1) inverse_k(id_kakiL1, array_px_L1[i], array_py_L1[i], array_pz_L1[i], kecepatan);
        if (id_kakiL2 == kL2) inverse_k(id_kakiL2, array_px_L2[i], array_py_L2[i], array_pz_L2[i], kecepatan);
        if (id_kakiL3 == kL3) inverse_k(id_kakiL3, array_px_L3[i], array_py_L3[i], array_pz_L3[i], kecepatan);
 
        kirim_semua_servo();
        usleep((useconds_t)(dly_trj * gait_slow));
    }
}
void translasi_body(float pos_x, float pos_y, float pos_z , int kecepatan, int dly_trj) {
 
  //hitung posisi relatif thdp bodi
//   kaki_to_body();
 
  //hitung koordinat selanjutnya
//kaki R1
  n_body_R1_x = body_R1_x + pos_x;
  n_body_R1_y = body_R1_y + pos_y;
  n_body_R1_z = body_R1_z + pos_z;
  //kaki R2
  n_body_R2_x = body_R2_x + pos_x;
  n_body_R2_y = body_R2_y + pos_y;
  n_body_R2_z = body_R2_z + pos_z;
  //kaki R3
  n_body_R3_x = body_R3_x + pos_x;
  n_body_R3_y = body_R3_y + pos_y;
  n_body_R3_z = body_R3_z + pos_z;
  //kaki L1
  n_body_L1_x = body_L1_x + pos_x;
  n_body_L1_y = body_L1_y + pos_y;
  n_body_L1_z = body_L1_z + pos_z;
  //kaki L2
  n_body_L2_x = body_L2_x + pos_x;
  n_body_L2_y = body_L2_y + pos_y;
  n_body_L2_z = body_L2_z + pos_z;
  //kaki L3
  n_body_L3_x = body_L3_x + pos_x;
  n_body_L3_y = body_L3_y + pos_y;
  n_body_L3_z = body_L3_z + pos_z;
  
  siap();
    usleep(1000000);
    // gerakkan kaki (pos sekarang ke pos baru)
 
    inverse_k(kR1, 40, -60, R1_z, ultra_slow);
    inverse_k(kR2, 40, -60, R2_z, ultra_slow);
    inverse_k(kR3, 40, -15, -60, ultra_slow);
    inverse_k(kL1, 40, 60, L1_z, ultra_slow);
    inverse_k(kL2, 40, 70, L2_z, ultra_slow);
    inverse_k(kL3, 40, 10, -60, ultra_slow);
 
}
void translasi_body_kanan(int kecepatan, int dly_trj)
{
    // 1. Definisikan koordinat TUJUAN yang Anda inginkan di sini
    //    (Saya ambil dari contoh yang Anda berikan)
    float target_R1_x = 60;
    float target_R1_y = 15;
    float target_R2_x = 40;
    float target_R2_y = 40;
    float target_R3_x = 80;
    float target_R3_y = 40;
    float target_L1_x = 60;
    float target_L1_y = -10;
    float target_L2_x = 40;
    float target_L2_y = -40;
    float target_L3_x = 80;
    float target_L3_y = -40;
 
    // 2. Buat lintasan dari posisi SEKARANG ke posisi TUJUAN
    //    Untuk Z, kita gunakan posisi Z saat ini agar ketinggian tidak berubah.
    trj_lurus(kR1, R1_x, R1_y, R1_z, target_R1_x, target_R1_y, -60);
    trj_lurus(kR2, R2_x, R2_y, R2_z, target_R2_x, target_R2_y, -60);
    trj_lurus(kR3, R3_x, R3_y, R3_z, target_R3_x, target_R3_y, R3_z); // z dari contoh Anda
    trj_lurus(kL1, L1_x, L1_y, L1_z, target_L1_x, target_L1_y, -60);
    trj_lurus(kL2, L2_x, L2_y, L2_z, target_L2_x, target_L2_y, -60);
    trj_lurus(kL3, L3_x, L3_y, L3_z, target_L3_x, target_L3_y, L3_z); // z dari contoh Anda
 
    // 3. Eksekusi gerakan dengan halus menggunakan kecepatan dan delay
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, kecepatan, dly_trj);
}
void translasi_body_kiri(int kecepatan, int dly_trj)
{
    // 1. Definisikan koordinat TUJUAN yang Anda inginkan di sini
    //    (Saya ambil dari contoh yang Anda berikan)
    float target_R1_x = 40;
    float target_R1_y = -60;
    float target_R2_x = 40;
    float target_R2_y = -60;
    float target_R3_x = 40;
    float target_R3_y = -15;
    float target_L1_x = 40;
    float target_L1_y = 60;
    float target_L2_x = 40;
    float target_L2_y = 70;
    float target_L3_x = 40;
    float target_L3_y = 10;
 
    // 2. Buat lintasan dari posisi SEKARANG ke posisi TUJUAN
    //    Untuk Z, kita gunakan posisi Z saat ini agar ketinggian tidak berubah.
    trj_lurus(kR1, R1_x, R1_y, R1_z, target_R1_x, target_R1_y, R1_z);
    trj_lurus(kR2, R2_x, R2_y, R2_z, target_R2_x, target_R2_y, R2_z);
    trj_lurus(kR3, R3_x, R3_y, R3_z, target_R3_x, target_R3_y, -60); // z dari contoh Anda
    trj_lurus(kL1, L1_x, L1_y, L1_z, target_L1_x, target_L1_y, L1_z);
    trj_lurus(kL2, L2_x, L2_y, L2_z, target_L2_x, target_L2_y, L2_z);
    trj_lurus(kL3, L3_x, L3_y, L3_z, target_L3_x, target_L3_y, -60); // z dari contoh Anda
 
    // 3. Eksekusi gerakan dengan halus menggunakan kecepatan dan delay
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, kecepatan, dly_trj);
}
//hitung koordinat kaki terhadap pusat body
void kaki_to_body() {
  //kaki R1
  body_R1_x = R1_x + offset_R1_x;
  body_R1_y = R1_y + offset_R1_y;
  body_R1_z = R1_z + offset_R1_z;
  //kaki R2
  body_R2_x = R2_x + offset_R2_x;
  body_R2_y = R2_y + offset_R2_y;
  body_R2_z = R2_z + offset_R2_z;
  //kaki R3
  body_R3_x = R3_x + offset_R3_x;
  body_R3_y = R3_y + offset_R3_y;
  body_R3_z = R3_z + offset_R3_z;
  //kaki L1
  body_L1_x = L1_x + offset_L1_x;
  body_L1_y = L1_y + offset_L1_y;
  body_L1_z = L1_z + offset_L1_z;
  //kaki L2
  body_L2_x = L2_x + offset_L2_x;
  body_L2_y = L2_y + offset_L2_y;
  body_L2_z = L2_z + offset_L2_z;
  //kaki L3
  body_L3_x = L3_x + offset_L3_x;
  body_L3_y = L3_y + offset_L3_y;
  body_L3_z = L3_z + offset_L3_z;
  
}
//hitung koordinat kaki terhadap pusat coxa (Inverse kinematics)
void kaki_to_coxa() {
  //koordinat kaki baru
  //kaki R1
  n_R1_x = n_body_R1_x - offset_R1_x;
  n_R1_y = n_body_R1_y - offset_R1_y;
  n_R1_z = n_body_R1_z - offset_R1_z;
  //kaki R2
  n_R2_x = n_body_R2_x - offset_R2_x;
  n_R2_y = n_body_R2_y - offset_R2_y;
  n_R2_z = n_body_R2_z - offset_R2_z;
  //kaki R3
  n_R3_x = n_body_R3_x - offset_R3_x;
  n_R3_y = n_body_R3_y - offset_R3_y;
  n_R3_z = n_body_R3_z - offset_R3_z;
  //kaki L1
  n_L1_x = n_body_L1_x - offset_L1_x;
  n_L1_y = n_body_L1_y - offset_L1_y;
  n_L1_z = n_body_L1_z - offset_L1_z;
  //kaki L2
  n_L2_x = n_body_L2_x - offset_L2_x;
  n_L2_y = n_body_L2_y - offset_L2_y;
  n_L2_z = n_body_L2_z - offset_L2_z;
  //kaki L3
  n_L3_x = n_body_L3_x - offset_L3_x;
  n_L3_y = n_body_L3_y - offset_L3_y;
  n_L3_z = n_body_L3_z - offset_L3_z;
  
}
void kalkulasi_PID() {
 
  if (nilai_sensor > 180) {
    nilai_sensor -= 360;
  }
  else if (nilai_sensor < -180) {
    nilai_sensor += 360;
  }
 
  error = setpoint - nilai_sensor;
  delta_error = error - error_sebelumnya;
 
  P = Kp * error;
  I = Ki * ((error + error_sebelumnya) * T);
  D = Kd * (delta_error / T);
 
  hasil_PID = P + I + D;
 
  if (hasil_PID > 15) {
    hasil_PID = 17;
  }
 
  if (hasil_PID < -15) {
    hasil_PID = -17;
  }
 
  error_sebelumnya = error;
//   usleep(1000);
 
}
// Fungsi IK dengan Rotasi Roll (untuk pergerakan menyamping di tangga)
void inverse_k_with_roll(uint8_t dxl_id, float x, float y, float z, float roll_deg, float offset_y, float offset_z, int kecepatan)
{
    // Konversi derajat ke radian
    float roll_rad = roll_deg * (M_PI / 180.0);
 
    // 1. Aplikasikan Rotasi Roll pada koordinat Y dan Z
    float y_rot = y * cos(roll_rad) - z * sin(roll_rad);
    float z_rot = y * sin(roll_rad) + z * cos(roll_rad);
 
    // 2. Aplikasikan Pergeseran Bodi (Offset Y dan Z)
    float y_final = y_rot + offset_y;
    float z_final = z_rot + offset_z;
 
    // 3. Masukkan ke IK standar
    inverse_k(dxl_id, x, y_final, z_final, kecepatan);
}
void trj_start_tangga_roll(uint32_t id_kakiR1, uint32_t id_kakiR2, uint32_t id_kakiR3, 
                            uint32_t id_kakiL1, uint32_t id_kakiL2, uint32_t id_kakiL3, 
                            float roll_deg, float offset_y, int kecepatan, int dly_trj)
{
    for (int i = 0; i < jlh_data; i++)
    {
        // Ganti inverse_k biasa dengan inverse_k_with_roll
        if (id_kakiR1 == kR1) inverse_k_with_roll(id_kakiR1, array_px_R1[i], array_py_R1[i], array_pz_R1[i], roll_deg, offset_y, 0, kecepatan);
        if (id_kakiR2 == kR2) inverse_k_with_roll(id_kakiR2, array_px_R2[i], array_py_R2[i], array_pz_R2[i], roll_deg, offset_y, 0, kecepatan);
        if (id_kakiR3 == kR3) inverse_k_with_roll(id_kakiR3, array_px_R3[i], array_py_R3[i], array_pz_R3[i], roll_deg, offset_y, 0, kecepatan);
        if (id_kakiL1 == kL1) inverse_k_with_roll(id_kakiL1, array_px_L1[i], array_py_L1[i], array_pz_L1[i], roll_deg, offset_y, 0, kecepatan);
        if (id_kakiL2 == kL2) inverse_k_with_roll(id_kakiL2, array_px_L2[i], array_py_L2[i], array_pz_L2[i], roll_deg, offset_y, 0, kecepatan);
        if (id_kakiL3 == kL3) inverse_k_with_roll(id_kakiL3, array_px_L3[i], array_py_L3[i], array_pz_L3[i], roll_deg, offset_y, 0, kecepatan);
 
        kirim_semua_servo();
        usleep((useconds_t)(dly_trj * gait_slow));
    }
}
void tanggav2_with_roll() 
{
    // =========================================================
    // PERBAIKAN NILAI ROLL & OFFSET
    // =========================================================
    float target_roll = -10.0;     // DIPERBAIKI: Pake MINUS agar bodi miring KE ATAS tangga
    float target_offset_y = 12.0;  // DIPERBAIKI: Pake PLUS agar bodi terdorong MASUK ke tangga
 
    // Langkah Tripod 1
    trj_langkah(kL1, L1_x, L1_y, L1_z, 70, 20, -115);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 70, -20, -115);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 80, 0, -115);
    trj_lurus(kR1, R1_x, R1_y, R1_z, 60, -20, -50);
    trj_lurus(kR3, R3_x, R3_y, R3_z, 60, 20, -50);
    trj_lurus(kL2, L2_x, L2_y, L2_z, 110, 0, -70);
    
    // Pemanggilan dengan roll & offset baru
    trj_start_tangga_roll(kR1, kR2, kR3, kL1, kL2, kL3, target_roll, target_offset_y, ultra_fast, 20000);
 
    // Langkah Tripod 2
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, 0, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 0, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 50, 0, -115);
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 20, -70);
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, -20, -70);
    trj_lurus(kR2, R2_x, R2_y, R2_z, 60, 0, -50);
 
    // Pemanggilan dengan roll & offset baru
    trj_start_tangga_roll(kR1, kR2, kR3, kL1, kL2, kL3, target_roll, target_offset_y, ultra_fast, 20000);
}
 
void siap()
{
    trj_lurus(kR1, 90, 0, -80, 90, 0, -80);
    trj_lurus(kR2, 90, 0, -80, 90, 0, -80);
    trj_lurus(kR3, 90, 0, -80, 90, 0, -80);
 
    trj_lurus(kL1, 90, 0, -80, 90, 0, -80);
    trj_lurus(kL2, 90, 0, -80, 90, 0, -80);
    trj_lurus(kL3, 90, 0, -80, 90, 0, -80);
 
    // trj_lurus(R1, 40, 0, -60, 40, 0, -60);
    // trj_lurus(R2, 40, 0, -60, 40, 0, -60);
    // trj_lurus(R3, 40, 0, -60, 40, 0, -60);
 
    // trj_lurus(L1, 40, 0, -60, 40, 0, -60);
    // trj_lurus(L2, 40, 0, -60, 40, 0, -60);
    // trj_lurus(L3, 40, 0, -60, 40, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
    // trj_start(xx, xx, xx, xx, xx, xx,  ultra_fast, 15000);
}
 
 
void siap_angkat_korban()
{
    trj_lurus(kR1, 80, 15, -60, 80, 15, -60);
    trj_lurus(kR2, 80, -40, -60, 80, -40, -60);
    trj_lurus(kR3, 80, -15, -60, 80, -15, -60);
 
    trj_lurus(kL1, 80, -15, -60, 80, -15, -60);
    trj_lurus(kL2, 80, 40, -60, 80, 40, -60);
    trj_lurus(kL3, 80, 15, -60, 80, 15, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 12000);
    // trj_start(xx, xx, R3, xx, xx, xx,  ultra_fast, 25000);
}
void siap_tangga()
{
    trj_lurus(kR1, 80, 0, -100, 80, 0, -100);
    trj_lurus(kR2, 80, 0, -100, 80, 0, -100);
    trj_lurus(kR3, 100, 0, -80, 100, 0, -80);
 
    trj_lurus(kL1, 70, 0, -60, 70, 0, -50);
    trj_lurus(kL2, 70, 0, -60, 70, 0, -50);
    trj_lurus(kL3, 60, 0, -60, 60, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
}
 
void coba_putar_kananv2()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, -35, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -35, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, -35, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -80); // 100
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -80); // 100
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 5000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, -35, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, -35, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -35, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -80); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -80); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 5000);
}
void putar_kanan_korban()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, -8, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -8, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, -8, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -80); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -80); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, -8, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, -8, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -8, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -80); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -80); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
}
void putar_kanan_korban34()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, -10, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -10, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, -10, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 20000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, -10, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, -10, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -10, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 20000);
}
void coba_putar_kananv3()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, -25, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -25, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, -25, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, -25, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, -25, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -25, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
}
void coba_putar_kananv35()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, -15, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -15, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, -15, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); // 60
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); // 60
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, -15, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, -15, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -15, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
}
void coba_putar_kiriv2()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, 25, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, 25, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 25, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); // 100
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); // 100
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 6000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, 25, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 25, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, 25, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 6000);
}
void coba_putar_kannav2()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, -25, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -25, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, -25, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); // 100
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); // 100
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 6000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, -25, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, -25, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -25, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 6000);
}
void putar_kiri_korban()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, 8, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, 8, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 8, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -80); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -80); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, 8, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 8, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, 8, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -80); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -80); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
}
void putar_kiri_korban34()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, 10, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, 10, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 10, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 20000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, 10, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 10, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, 10, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 20000);
}
void coba_putar_kiriv3()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, 25, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, 25, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 25, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, 25, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 25, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, 25, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
}
void coba_putar_kiriv35()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, 25, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, 25, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 25, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); // 60
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); // 60
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, 25, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 25, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, 25, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
}
void putar_kiri_rintangan()
{
   // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 80, 20, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, 20, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 80, 20, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, 0, -50); // 50
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 0, -50); // 50
    trj_lurus(kL2, L2_x, L2_y, L2_z, 80, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, 20, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, 20, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 80, 20, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 80, 0, -50); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, 0, -50); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 80, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000); 
}
void putar_kanan_rintangan()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 80, -20, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, -20, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 80, -20, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, 0, -50); // 50
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 0, -50); // 50
    trj_lurus(kL2, L2_x, L2_y, L2_z, 80, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, -20, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, -20, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 80, -20, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 80, 0, -50); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, 0, -50); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 80, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
}
void siapv2()
{
    trj_lurus(kR1, 80, -60, -60, 80, -60, -60);
    trj_lurus(kR2, 80, 0, -60, 80, 0, -60);
    trj_lurus(kR3, 80, 60, -60, 80, 60, -60);
 
    trj_lurus(kL1, 80, 60, -60, 80, 60, -60);
    trj_lurus(kL2, 80, 0, -60, 80, 0, -60);
    trj_lurus(kL3, 80, -60, -60, 80, -60, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 25000);
}
void siapv3()
{
    trj_lurus(kR1, 80, -10, -80, 80, -10, -80);
    trj_lurus(kR2, 80, 0, -80, 80, 0, -80);
    trj_lurus(kR3, 80, 40, -80, 80, 40, -80);
 
    trj_lurus(kL1, 80, 10, -80, 80, 10, -80);
    trj_lurus(kL2, 80, 0, -80, 80, 0, -80);
    trj_lurus(kL3, 80, -40, -80, 80, -40, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 25000);
}
void coba_majuv()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 60, -20, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -20, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 30, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 20, -70); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 20, -70); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -70);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 60, 20, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 20, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -30, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, -20, -70); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, -20, -70); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -70);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
}
void coba_majuv32()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 60, -10, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -20, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 10, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 60, 10, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 20, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -10, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
}
void coba_majuv37()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 50, -10, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -30, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 20, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 5000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 50, 10, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 30, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -20, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 5000);
}
void coba_majuv3()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, -20, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -20, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 15, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -90); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -90); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -90);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 5000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, 20, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 20, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -15, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -90); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -90); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -90);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 5000);
}
void coba_majuv33()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, -20, -40);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, -40, -40);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 80, 40, -40);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, -20, -90); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 0, -80);   // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 80, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 40000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, 10, -40);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, 40, -40);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 80, -40, -40);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 20, -90); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, 0, -80);  // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 80, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 40000);
}
void coba_mundurv39()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 80, 40, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 60, 0, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 80, -30, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 100, -20, -50); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 50, -50);   // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 80, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, -40, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 60, 0, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 80, 30, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 100, 20, -50); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, -50, -50); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 80, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
}
void coba_mundurv3()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, 30, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, 0, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, -15, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, -10, -90); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 40, -90);  // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -90);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, -30, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 0, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, 15, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 10, -90);  // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, -40, -90); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -90);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
}
void mundurrv32()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, 25, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 60, 0, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, -15, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, -15, -70); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 35, -70);  // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -70);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, -25, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 60, 0, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, 15, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 15, -70);  // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, -35, -70); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -70);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
}
void coba_mundurv4()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, 20, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, 0, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, -15, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, -10, -70); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 30, -70);  // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -70);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, -20, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, 0, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, 15, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 10, -70);  // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, -30, -70); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -70);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
}
void coba_putar_kanan_tanggav2()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, -10, -115);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -10, -115);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 60, -10, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -40); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -40); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, med_fast, 12000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 70, -10, -80);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 70, -10, -80);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -10, -115);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -70); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -70); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 80, 0, -40);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, med_fast, 12000);
}
void coba_putar_kiri_tanggav2()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 80, 10, -115);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, 10, -115);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 100, 10, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, 0, -50); // 80
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 0, -50); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 80, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, med_fast, 12000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, 10, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, 10, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 50, 10, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -70); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -70); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 80, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, med_fast, 12000);
}
void coba_majuv2()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 80, 25, -40);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, -25, -40);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 80, 15, -40);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, -40, -60); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 10, -60);  // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 80, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 20000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, -25, -40);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, 25, -40);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 80, -15, -40);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 80, 40, -60);  // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, -10, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 80, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 20000);
}
 
void coba_maju()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 80, -25, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, 25, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 40, 0, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, 25, -80);  // 80
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, -25, -80); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 40, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, -25, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, 25, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 100, 0, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 80, 25, -80); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, -25, -80); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 100, -0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
}
void coba_maju2()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 80, -15, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, 15, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 40, 0, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, 15, -60);  // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, -15, -60); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 70, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, -15, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, 15, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 100, 0, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 80, 15, -60); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, -15, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
}
void maju_korban5()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 70, -5, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, 0, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 0, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -90);   // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, -20, -90); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 25, -90);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 70, 5, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 0, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, 0, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -90);  // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 20, -90); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, -25, -90);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
}
void maju_korban3dan4()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 50, 0, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 100, -10, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 20, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 50, 0, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 100, 10, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -20, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
}
void coba_maju1()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 70, 30, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 70, -30, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 110, 0, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 120, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 110, 30, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 110, -30, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 50, 0, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
}
// void coba_maju1()
// {
//     // kanan
//     trj_langkah(kL1, L1_x, L1_y, L1_z, 70, 40, -40);
//     trj_langkah(kL3, L3_x, L3_y, L3_z, 80, -40, -40);
//     trj_langkah(kR2, R2_x, R2_y, R2_z, 80, 0, -40);
 
//     trj_lurus(kR1, R1_x, R1_y, R1_z, 70, 35, -80); // 90
//     trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 35, -80); // 90
//     trj_lurus(kL2, L2_x, L2_y, L2_z, 80, 0, -80);
//     trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 30000);
 
//     trj_langkah(kR1, R1_x, R1_y, R1_z, 80, 40, -40);
//     trj_langkah(kR3, R3_x, R3_y, R3_z, 80, -40, -40);
//     trj_langkah(kL2, L2_x, L2_y, L2_z, 120, 0, -40);
 
//     trj_lurus(kL1, L1_x, L1_y, L1_z, 80, 0, -80); // 95
//     trj_lurus(kL3, L3_x, L3_y, L3_z, 80, 0, -80); // 100
//     trj_lurus(kR2, R2_x, R2_y, R2_z, 120, 0, -80);
//     trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 30000);
// }
void coba_maju11()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 80, 30, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, -30, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 110, 0, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, -30, -70); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 30, -70);  // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 120, 0, -70);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, 30, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, -30, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 50, 0, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 80, -30, -70); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, 30, -70);  // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 70, 0, -70);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
}
void coba_maju3()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, 25, -110);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -25, -110);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 110, 0, -110);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, -25, -70);  // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 25, -70); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 120, 0, -70);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, 25, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, -25, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 50, 0, -110);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, -25, -70); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 25, -70); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 70, 0, -70);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
    // // kanan
    // trj_langkah(kL1, L1_x, L1_y, L1_z, 80, 15, -40);
    // trj_langkah(kL3, L3_x, L3_y, L3_z, 80, -15, -40);
    // trj_langkah(kR2, R2_x, R2_y, R2_z, 70, 0, -40);
 
    // trj_lurus(kR1, R1_x, R1_y, R1_z, 80, 10, -80); // 90
    // trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 10, -80); // 90
    // trj_lurus(kL2, L2_x, L2_y, L2_z, 70, 0, -80);
    // trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 20000);
 
    // trj_langkah(kR1, R1_x, R1_y, R1_z, 80, 20, -40);
    // trj_langkah(kR3, R3_x, R3_y, R3_z, 80, -20, -40);
    // trj_langkah(kL2, L2_x, L2_y, L2_z, 120, 0, -40);
 
    // trj_lurus(kL1, L1_x, L1_y, L1_z, 80, 0, -80); // 95
    // trj_lurus(kL3, L3_x, L3_y, L3_z, 80, 0, -80); // 100
    // trj_lurus(kR2, R2_x, R2_y, R2_z, 120, 0, -80);
    // trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 20000);
}
 
void putar_kanan_korban32()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, -15, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -15, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, -15, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -80); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -80); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 6000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, -15, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, -15, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -15, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -80); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -80); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 6000);
}
void putar_kiri_korban32()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, 15, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, 15, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 15, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -80); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -80); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 6000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, 15, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 15, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, 15, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -80); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -80); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 6000);
}
 
void coba_majurintangan()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, -40, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, 40, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 40, 0, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 35, -50);  // 60
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, -35, -50); // 50
    trj_lurus(kL2, L2_x, L2_y, L2_z, 40, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, -40, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 40, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 110, 0, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -50); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -50); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 110, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
}
void coba_majurintangan1()
{
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, -40, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, 40, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 40, 0, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 35, -50);  // 60
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, -35, -50); // 40
    trj_lurus(kL2, L2_x, L2_y, L2_z, 40, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, -40, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 40, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 110, 0, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -50); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -50); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 110, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
}
void coba_rintangankanan1()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 80, -20, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, -20, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 80, -20, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, 0, -50); // 50
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 0, -50); // 50
    trj_lurus(kL2, L2_x, L2_y, L2_z, 80, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, -20, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, -20, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 80, -20, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 80, 0, -50); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, 0, -50); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 80, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
}
void coba_rintangankiri1()
{
    trj_langkah(kL1, L1_x, L1_y, L1_z, 80, 20, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, 20, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 80, 20, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, 0, -50); // 50
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 0, -50); // 50
    trj_lurus(kL2, L2_x, L2_y, L2_z, 80, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, 20, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, 20, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 80, 20, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 80, 0, -50); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, 0, -50); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 80, 0, -50);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 8000);
}
void coba_mundur()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 80, 35, -40);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, -35, -40);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 60, 0, -40);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, 0, -80); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 0, -80); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 80, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 35000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, 35, -40);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, -35, -40);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 120, 0, -40);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 80, 0, -80); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, 0, -80); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 80, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 35000);
}
 
void mundur_robot()
{
    // MUNDUR //belum buat
    trj_langkah(kL1, L1_x, L1_y, L1_z, 40, 10, -60);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 40, 10, -60);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 40, -10, -60);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 40, 0, -95); // 90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 40, 0, -70); // 90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 40, 0, -90);
 
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 40, -10, -60);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 40, -10, -60);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 40, 10, -60);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 40, 0, -90); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 40, 0, -90); // 100
    trj_lurus(kR2, R2_x, R2_y, R2_z, 40, 0, -90);
 
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
}
 
void kiri_robot()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 30, 0, -60);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 30, 0, -60);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 50, 0, -60);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 40, 0, -80); // 40
    trj_lurus(kR3, R3_x, R3_y, R3_z, 40, 0, -80); // 40
    trj_lurus(kL2, L2_x, L2_y, L2_z, 40, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 50, 0, -60);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 50, 0, -60);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 30, 0, -60);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 40, 0, -80); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 40, 0, -80); // 00
    trj_lurus(kR2, R2_x, R2_y, R2_z, 40, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
}
 
void kanan_robot()
{
    // kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 30, 0, -60);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 30, 0, -60);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 50, 0, -60);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 40, 0, -80); // 40
    trj_lurus(kR3, R3_x, R3_y, R3_z, 40, 0, -80); // 40
    trj_lurus(kL2, L2_x, L2_y, L2_z, 40, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 50, 0, -60);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 50, 0, -60);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 30, 0, -60);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 40, 0, -80); // 95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 40, 0, -80); // 00
    trj_lurus(kR2, R2_x, R2_y, R2_z, 40, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
}
 
void coba_putar_kanan()
{
 
    // langkah kaki kiri
    trj_langkah(kL1, L1_x, L1_y, L1_z, 80, -20, -100); // x0,y0,x1,y1,z0,zp
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, -20, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 80, -20, -100);
    // geser kaki kanan
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, 0, -80);
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 0, -80);
    trj_lurus(kL2, L2_x, L2_y, L2_z, 80, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
    // langkah kaki kanan
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, -20, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, -20, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 80, -20, -100);
    // geser kaki kanan
    trj_lurus(kL1, L1_x, L1_y, L1_z, 80, 0, -80);
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, 0, -80);
    trj_lurus(kR2, R2_x, R2_y, R2_z, 80, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
}
void putar_kanan()
{
 
    // langkah kaki kiri
    trj_langkah(kL1, L1_x, L1_y, L1_z, -40, 15, -75); // x0,y0,x1,y1,z0,zp
    trj_langkah(kL3, L3_x, L3_y, L3_z, -40, 15, -70);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 40, -15, -70);
    // geser kaki kanan
    trj_lurus(kR1, R1_x, R1_y, R1_z, 40, 0, -95);
    trj_lurus(kR3, R3_x, R3_y, R3_z, 40, 0, -70);
    trj_lurus(kL2, L2_x, L2_y, L2_z, -40, 0, -90);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
    // langkah kaki kanan
    trj_langkah(kR1, R1_x, R1_y, R1_z, 40, -15, -70);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 40, -15, -50);
    trj_langkah(kL2, L2_x, L2_y, L2_z, -40, 15, -70);
    // geser kaki kanan
    trj_lurus(kL1, L1_x, L1_y, L1_z, -40, 0, -90);
    trj_lurus(kL3, L3_x, L3_y, L3_z, -40, 0, -90);
    trj_lurus(kR2, R2_x, R2_y, R2_z, 40, 0, -90);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
}
void coba_putar_kiri()
{
    // langkah kaki kiri
    trj_langkah(kL1, L1_x, L1_y, L1_z, 80, 20, -100); // x0,y0,x1,y1,z0,zp
    trj_langkah(kL3, L3_x, L3_y, L3_z, 80, 20, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 80, 20, -100);
    // geser kaki kanan
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, 0, -80);
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 0, -80);
    trj_lurus(kL2, L2_x, L2_y, L2_z, 80, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
    // langkah kaki kanan
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, 20, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, 20, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 80, 20, -100);
    // geser kaki kanan
    trj_lurus(kL1, L1_x, L1_y, L1_z, 80, 0, -80);
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, 0, -80);
    trj_lurus(kR2, R2_x, R2_y, R2_z, 80, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
}
void putar_kiri()
{
    // langkah kaki kiri
    trj_langkah(kL1, L1_x, L1_y, L1_z, -40, -15, -70); // x0,y0,x1,y1,z0,zp
    trj_langkah(kL3, L3_x, L3_y, L3_z, -40, -15, -70);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 40, 15, -70);
    // geser kaki kanan
    trj_lurus(kR1, R1_x, R1_y, R1_z, 40, 0, -95);
    trj_lurus(kR3, R3_x, R3_y, R3_z, 40, 0, -70);
    trj_lurus(kL2, L2_x, L2_y, L2_z, -40, 0, -90);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
    // langkah kaki kanan
    trj_langkah(kR1, R1_x, R1_y, R1_z, 40, 15, -75);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 40, 15, -50);
    trj_langkah(kL2, L2_x, L2_y, L2_z, -40, -15, -70);
    // geser kaki kanan
    trj_lurus(kL1, L1_x, L1_y, L1_z, -40, 0, -90);
    trj_lurus(kL3, L3_x, L3_y, L3_z, -40, 0, -90);
    trj_lurus(kR2, R2_x, R2_y, R2_z, 40, 0, -90);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
}
void tanggav1()
{
 
    // langkah kaki kanan
    trj_langkah(kL1, L1_x, L1_y, L1_z, 95, 30, -10);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 95, -30, -10);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 80, 0, -30); // 10
    // geser kaki kanan
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, -30, -100);
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 30, -100);
    trj_lurus(kL2, L2_x, L2_y, L2_z, 60, 0, -45);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 30000);
 
    // langkah kaki kiri
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, 10, -40); // x0,y0,x1,y1,z0,zp
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, -10, -40);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 100, 0, -10); // 25
    // geser kaki kanan
    trj_lurus(kL1, L1_x, L1_y, L1_z, 70, 30, -45);
    trj_lurus(kL3, L3_x, L3_y, L3_z, 70, -30, -45);
    trj_lurus(kR2, R2_x, R2_y, R2_z, 100, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 30000);
}
void tanggav2()
{
    // static bool cetak_grafik = false;
 
    // auto cetak_log = [&](const char* nama_kaki, const char* nama_fungsi,
    //                       float* px, float* py, float* pz) {
    //     if (cetak_grafik) return;
    //     printf("\n---- Kaki %s | %s ----\n", nama_kaki, nama_fungsi);
    //     printf("Step,X,Y,Z\n");
    //     for (int i = 0; i < jlh_data; i++) {
    //         printf("%d,%.2f,%.2f,%.2f\n", i, px[i], py[i], pz[i]);
    //     }
    //     fflush(stdout);
    // };
 
    // ---- langkah kaki kanan ----
    trj_langkah(kL1, L1_x, L1_y, L1_z, 70, 20, -115);
    //cetak_log("L1", "trj_langkah", array_px_L1, array_py_L1, array_pz_L1);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 70, -20, -115);
   /// cetak_log("L3", "trj_langkah", array_px_L3, array_py_L3, array_pz_L3);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 80, 0, -115);
    //cetak_log("R2", "trj_langkah", array_px_R2, array_py_R2, array_pz_R2);
    trj_lurus(kR1, R1_x, R1_y, R1_z, 60, -20, -50);
    //cetak_log("R1", "trj_lurus", array_px_R1, array_py_R1, array_pz_R1);
    trj_lurus(kR3, R3_x, R3_y, R3_z, 60, 20, -50);
   // cetak_log("R3", "trj_lurus", array_px_R3, array_py_R3, array_pz_R3);
    trj_lurus(kL2, L2_x, L2_y, L2_z, 110, 0, -70);
   // cetak_log("L2", "trj_lurus", array_px_L2, array_py_L2, array_pz_L2);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, med_fast, 12000);
 
    // ---- langkah kaki kiri ----
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, 0, -100);
    //cetak_log("R1", "trj_langkah", array_px_R1, array_py_R1, array_pz_R1);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 0, -100);
    //cetak_log("R3", "trj_langkah", array_px_R3, array_py_R3, array_pz_R3);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 50, 0, -115);
    //cetak_log("L2", "trj_langkah", array_px_L2, array_py_L2, array_pz_L2);
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 20, -70);
    //cetak_log("L1", "trj_lurus", array_px_L1, array_py_L1, array_pz_L1);
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, -20, -70);
    //cetak_log("L3", "trj_lurus", array_px_L3, array_py_L3, array_pz_L3);
    trj_lurus(kR2, R2_x, R2_y, R2_z, 60, 0, -50);
    //cetak_log("R2", "trj_lurus", array_px_R2, array_py_R2, array_pz_R2);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, med_fast, 12000);
 
    //cetak_grafik = true;
}
 
void tangga_korban4()
{
    // langkah kaki kiri
    trj_langkah(kL1, L1_x, L1_y, L1_z, 50, 15, -115); // x0,y0,x1,y1,z0,zp
    trj_langkah(kL3, L3_x, L3_y, L3_z, 50, -20, -115);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 0, -110); // 25
    // geser kaki kanan
    trj_lurus(kR1, R1_x, R1_y, R1_z, 80, -30, -40);
    trj_lurus(kR3, R3_x, R3_y, R3_z, 80, 30, -40);
    trj_lurus(kL2, L2_x, L2_y, L2_z, 100, 0, -80);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 30000);
    // langkah kaki kanan
    trj_langkah(kR1, R1_x, R1_y, R1_z, 60, 10, -110);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 60, -10, -110);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 40, 0, -110); // 10
    // geser kaki kanan
    trj_lurus(kL1, L1_x, L1_y, L1_z, 80, 15, -70);
    trj_lurus(kL3, L3_x, L3_y, L3_z, 80, -20, -70);
    trj_lurus(kR2, R2_x, R2_y, R2_z, 40, 0, -40);
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 30000);
}
void salam()
{
    trj_lurus(kR1, R1_x, R1_y, R1_z, 10, 2, -100);  // 90
    trj_lurus(kL1, L1_x, L1_y, L1_z, 10, -2, -100); // 90
    trj_start(kR1, xx, xx, kL1, xx, xx, ultra_fast, 30000);
    trj_langkah(kR1, R1_x, R1_y, R1_z, 10, -2, -100); // 90
    trj_lurus(kL1, L1_x, L1_y, L1_z, 10, 2, -100);    // 90
    trj_start(kR1, xx, xx, kL1, xx, xx, ultra_fast, 30000);
}
void expo_start_salam_reverse()
{
  inverse_k(kR1, 80, 0, -100, slow);
  inverse_k(kL1, 80, 0, -100, slow);
  inverse_k(kR2, 80, 0, -90, slow);
  inverse_k(kL2, 80, 0, -90, slow);
  inverse_k(kR3, 40, -10, -110, slow);
  inverse_k(kL3, 40, 10, -110, slow);
 
}
void hormat()
{
  inverse_k(kR1, 20, 8, -100, slow);
  inverse_k(kL1, 20, -8, -100, slow);
  inverse_k(kR2, 80, 20, -90, slow);
  inverse_k(kL2, 80, -20, -90, slow);
  inverse_k(kR3, 80, 0, -60, slow);
  inverse_k(kL3, 80, 0, -60, slow);
//   uint8_t dxl_idku[] = {19, 20, 21};
    // uint16_t posisi_servo[] = {793, 700, 512};
    // uint16_t posisi_servo[] = {260,  235};
    // uint16_t posisi_servo[] = {249,  235};//(letak korban 2(450,450)ambil korban 2(400,330))
 
    // Panggil fungsi sync write
    // setPosisiServo(dxl_idku, posisi_servo, 3);
 
}
void tanggav2_korban4()
{
    // langkah kaki kiri
    trj_langkah(kL1, L1_x, L1_y, L1_z, -25, 0, -15); // x0,y0,x1,y1,z0,zp
    trj_langkah(kL3, L3_x, L3_y, L3_z, -25, 0, -15);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 65, 0, -25); // 25
    // geser kaki kanan
    trj_lurus(kR1, R1_x, R1_y, R1_z, 15, 0, -105);
    trj_lurus(kR3, R3_x, R3_y, R3_z, 15, 0, -105);
    trj_lurus(kL2, L2_x, L2_y, L2_z, -80, 0, -85);
    trj_start(kL1, kL2, kL3, kR1, kR2, kR3, med, 15);
    // langkah kaki kanan
    trj_langkah(kR1, R1_x, R1_y, R1_z, 80, 0, -35);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 80, 0, -35);
    trj_langkah(kL2, L2_x, L2_y, L2_z, -25, 0, -10); // 10
    // geser kaki kanan
    trj_lurus(kL1, L1_x, L1_y, L1_z, -80, 0, -85);
    trj_lurus(kL3, L3_x, L3_y, L3_z, -80, 0, -85);
    trj_lurus(kR2, R2_x, R2_y, R2_z, 25, 0, -105);
    trj_start(kL1, kL2, kL3, kR1, kR2, kR3, med, 15);
}
void imupid_jalanbiasa()
{
 
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, 13 - hasil_PID, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, 13 - hasil_PID, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 13 - hasil_PID, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -80); //- hasil_PID //90
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -80); // - hasil_PID //90
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -80); //+ hasil_PID
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, 13 - hasil_PID, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 13 - hasil_PID, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, 13 - hasil_PID, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -80); //+ hasil_PID //95
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -80); //+ hasil_PID //80
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -80); //- hasil_PID
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 10000);
}
 
void imupid_jalanrintangan()
{
 
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, -10 - hasil_PID, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, -10 - hasil_PID, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, -10 - hasil_PID, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -70); //- hasil_PID
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -70); //- hasil_PID
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -70); //- hasil_PID
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 3000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, -10 - hasil_PID, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, -10 - hasil_PID, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, -10 - hasil_PID, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -70); // + hasil_PID
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -70); // + hasil_PID
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -70); //- hasil_PID
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 3000);
}
void imupid_jalanlicin()
{
 
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, L1_y - hasil_PID, -100);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, L3_y - hasil_PID, -100);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, R2_y - hasil_PID, -100);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); //- hasil_PID
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); //- hasil_PID
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -60); //- hasil_PID
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 3000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, R1_y - hasil_PID, -100);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, R3_y - hasil_PID, -100);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, L2_y - hasil_PID, -100);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // + hasil_PID
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // + hasil_PID
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60); //- hasil_PID
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 3000);
}
void imupid_jalanlicin2()
{
 
    trj_langkah(kL1, L1_x, L1_y, L1_z, 90, 15 + hasil_PID, -90);
    trj_langkah(kL3, L3_x, L3_y, L3_z, 90, 15 + hasil_PID, -90);
    trj_langkah(kR2, R2_x, R2_y, R2_z, 90, 15 + hasil_PID, -90);
 
    trj_lurus(kR1, R1_x, R1_y, R1_z, 90, 0, -60); //- hasil_PID
    trj_lurus(kR3, R3_x, R3_y, R3_z, 90, 0, -60); //- hasil_PID
    trj_lurus(kL2, L2_x, L2_y, L2_z, 90, 0, -60); //- hasil_PID
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 5000);
 
    trj_langkah(kR1, R1_x, R1_y, R1_z, 90, 15 + hasil_PID, -90);
    trj_langkah(kR3, R3_x, R3_y, R3_z, 90, 15 + hasil_PID, -90);
    trj_langkah(kL2, L2_x, L2_y, L2_z, 90, 15 + hasil_PID, -90);
 
    trj_lurus(kL1, L1_x, L1_y, L1_z, 90, 0, -60); // + hasil_PID
    trj_lurus(kL3, L3_x, L3_y, L3_z, 90, 0, -60); // + hasil_PID
    trj_lurus(kR2, R2_x, R2_y, R2_z, 90, 0, -60); //- hasil_PID
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 5000);
}
// 1. FUNGSI KHUSUS SET BODI STATIS (KIRIM 18 SERVO SERENTAK TANPA RESET)
void kirim_bodi_statis(float target_z)
{
    // Update koordinat global
    R1_x = 90; R1_y = 0; R1_z = target_z;
    R2_x = 90; R2_y = 0; R2_z = target_z;
    R3_x = 90; R3_y = 0; R3_z = target_z;
    L1_x = 90; L1_y = 0; L1_z = target_z;
    L2_x = 90; L2_y = 0; L2_z = target_z;
    L3_x = 90; L3_y = 0; L3_z = target_z;
 
    // Buat trajektori lurus diam
    trj_lurus(kR1, 90, 0, target_z, 90, 0, target_z);
    trj_lurus(kR2, 90, 0, target_z, 90, 0, target_z);
    trj_lurus(kR3, 90, 0, target_z, 90, 0, target_z);
    trj_lurus(kL1, 90, 0, target_z, 90, 0, target_z);
    trj_lurus(kL2, 90, 0, target_z, 90, 0, target_z);
    trj_lurus(kL3, 90, 0, target_z, 90, 0, target_z);
 
    // Eksekusi trajektori dengan delay 15000 us (sesuai fungsi siap)
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 15000);
}
 
/// =========================================================================
// 1. FUNGSI BODI NAIK (BERTAMBAH TINGGI & PERMANEN LOCK)
// =========================================================================
void eksekusi_body_naik()
{
    float z_lama = R1_z; // Simpan posisi Z aktif saat ini
 
    // Bodi NAIK = Kaki menjejak memanjang = Z makin NEGATIF
    if (bodi_z_saat_ini > -110.0) {
        bodi_z_saat_ini -= step_z; // DIKURANGI 5 (misal -80 -> -85 -> -90)
    }
 
    // A. UPDATE & KUNCI KOORDINAT GLOBAL SEBELUM TRAJEKTORI
    R1_x = 90; R1_y = 0; R1_z = bodi_z_saat_ini;
    R2_x = 90; R2_y = 0; R2_z = bodi_z_saat_ini;
    R3_x = 90; R3_y = 0; R3_z = bodi_z_saat_ini;
    L1_x = 90; L1_y = 0; L1_z = bodi_z_saat_ini;
    L2_x = 90; L2_y = 0; L2_z = bodi_z_saat_ini;
    L3_x = 90; L3_y = 0; L3_z = bodi_z_saat_ini;
 
    // B. BUAT TRAJEKTORI MULUS DARI Z_LAMA KE BODI_Z_SAAT_INI
    trj_lurus(kR1, 90, 0, z_lama, 90, 0, bodi_z_saat_ini);
    trj_lurus(kR2, 90, 0, z_lama, 90, 0, bodi_z_saat_ini);
    trj_lurus(kR3, 90, 0, z_lama, 90, 0, bodi_z_saat_ini);
    trj_lurus(kL1, 90, 0, z_lama, 90, 0, bodi_z_saat_ini);
    trj_lurus(kL2, 90, 0, z_lama, 90, 0, bodi_z_saat_ini);
    trj_lurus(kL3, 90, 0, z_lama, 90, 0, bodi_z_saat_ini);
 
    // C. EKSEKUSI GERAKAN
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 50000);
}
 
// =========================================================================
// 2. FUNGSI BODI TURUN (BERKURANG RENDAH & PERMANEN LOCK)
// =========================================================================
void eksekusi_body_turun()
{
    float z_lama = R1_z; // Simpan posisi Z aktif saat ini
 
    // Bodi TURUN = Kaki menekuk = Z mendekati 0 / MAKIN POSITIF
    if (bodi_z_saat_ini < -50.0) {
        bodi_z_saat_ini += step_z; // DITAMBAH 5 (misal -90 -> -85 -> -80)
    }
 
    // A. UPDATE & KUNCI KOORDINAT GLOBAL SEBELUM TRAJEKTORI
    R1_x = 90; R1_y = 0; R1_z = bodi_z_saat_ini;
    R2_x = 90; R2_y = 0; R2_z = bodi_z_saat_ini;
    R3_x = 90; R3_y = 0; R3_z = bodi_z_saat_ini;
    L1_x = 90; L1_y = 0; L1_z = bodi_z_saat_ini;
    L2_x = 90; L2_y = 0; L2_z = bodi_z_saat_ini;
    L3_x = 90; L3_y = 0; L3_z = bodi_z_saat_ini;
 
    // B. BUAT TRAJEKTORI MULUS DARI Z_LAMA KE BODI_Z_SAAT_INI
    trj_lurus(kR1, 90, 0, z_lama, 90, 0, bodi_z_saat_ini);
    trj_lurus(kR2, 90, 0, z_lama, 90, 0, bodi_z_saat_ini);
    trj_lurus(kR3, 90, 0, z_lama, 90, 0, bodi_z_saat_ini);
    trj_lurus(kL1, 90, 0, z_lama, 90, 0, bodi_z_saat_ini);
    trj_lurus(kL2, 90, 0, z_lama, 90, 0, bodi_z_saat_ini);
    trj_lurus(kL3, 90, 0, z_lama, 90, 0, bodi_z_saat_ini);
 
    // C. EKSEKUSI GERAKAN
    trj_start(kR1, kR2, kR3, kL1, kL2, kL3, ultra_fast, 50000);
}