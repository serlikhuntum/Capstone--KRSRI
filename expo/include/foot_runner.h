#ifndef FOOT_RUNNER_H_
#define FOOT_RUNNER_H_
// Loop baca 6 sensor tekanan -> olah (foot_filter.h) -> terbitkan topik. Dipakai sensor.cpp DAN foot_force_node.cpp
// supaya keduanya identik.
//
// Topik terbit:
//   /foot_force  Float32MultiArray[6]   tegangan mentah (V)                       (tetap, kompatibel lama)
//   /foot_state  Float32MultiArray[13]  [0..5]  F tiap kaki dalam NEWTON (perkiraan) (0.0 tepat bila tidak menapak; urutan L1 L2 L3 R1 R2 R3)
//                                       [6..11] kontak 1/0
//                                       [12]    status: 0=normal, 1=sedang tare, -1=ada kanal gagal baca
//                                       [13]    open_mask: bit i = 1 bila sensor kaki i mati/putus (tegangan ~0 V)   (BARU, boleh diabaikan pembaca lama)
//                                       [14]    robot di lantai: 1 = jumlah gaya >= 50% berat, 0 = robot DIANGKAT (semua F = 0)   (BARU)
// Topik masuk:
//   /foot_tare   std_msgs/Empty         ukur ulang nol sensor (ANGKAT robot dulu, lalu kirim, diam 2 detik)
//   /foot_stand_ref std_msgs/Empty      acuan berdiri: robot berdiri rata, 6 kaki menapak -> tiap kaki = m*g/6, CoP = (0,0) (kirim SETELAH tare)
//   /leg_phase   Int32MultiArray[6]     1 = swing (dari program gait), dipakai untuk auto-zero pelan
#include <ros/ros.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/Empty.h>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <string>
#include "../src/ads1115_foot.h"
#include "../src/foot_calib.h"      // foot_v0[6], foot_k[6] dari ./kalibrasi_kaki cal (SATU-SATUNYA tempat kalibrasi)
#include "foot_filter.h"

class FootRunner
{
public:
    explicit FootRunner(ros::NodeHandle &nh)
    {
        raw_pub_   = nh.advertise<std_msgs::Float32MultiArray>("foot_force", 1);
        state_pub_ = nh.advertise<std_msgs::Float32MultiArray>("foot_state", 1);
        tare_sub_  = nh.subscribe("foot_tare", 1, &FootRunner::tareCb, this);
        stand_sub_ = nh.subscribe("foot_stand_ref", 1, &FootRunner::standCb, this);
        phase_sub_ = nh.subscribe("leg_phase", 1, &FootRunner::phaseCb, this);
        for (int i = 0; i < 6; i++) swing_[i] = false;
        proc_.set_calibration(foot_v0, foot_k);
        // Kalibrasi tersimpan (hasil tare / acuan berdiri terakhir) menggantikan angka di foot_calib.h.
        const char *home = std::getenv("HOME");
        ros::param::param<std::string>("~calib_file", calib_path_, std::string(home ? home : "/tmp") + "/.ros/foot_cal.txt");
        bool use_saved = true;
        ros::param::param("~use_saved_calib", use_saved, true);
        if (use_saved) load_saved_calib();
        else ROS_INFO("Kalibrasi tersimpan DIABAIKAN (use_saved_calib=false): memakai foot_calib.h");
        double mass = FOOT_ROBOT_MASS_KG;
        ros::param::param("~robot_mass_kg", mass, mass);          // massa robot (kg) -> F dalam newton
        proc_.set_robot_mass((float)mass);
        ROS_INFO("Skala gaya: massa %.2f kg -> %.2f N per kaki saat berdiri rata (F dalam newton, perkiraan)", mass, proc_.f_stand());
        bool gate = true;
        ros::param::param("~gate_swing", gate, true);              // true = kaki yang diperintah AYUN dipaksa "angkat" (tripod bersih di RViz)
        proc_.gate_swing = gate;
        ROS_INFO("gate_swing=%s (%s)", gate ? "true" : "false", gate ? "fase ayun dari /leg_phase menentukan kaki terangkat" : "murni sensor, untuk diagnosis");
        ros::param::param("~auto_tare_on_start", auto_tare_, false);  // true = nol dihitung otomatis setelah node start (robot harus diangkat!)
        ros::param::param("~auto_tare_delay", auto_delay_, 3.0);       // detik: tunggu ADS1115 stabil sebelum tare pertama
        ros::param::param("~auto_tare_tries", auto_tries_max_, 15);    // jumlah percobaan maksimum (tiap ~4 detik) sampai TARE OK
        if (auto_tare_)
            ROS_INFO("Tare otomatis AKTIF: menunggu robot DIANGKAT (boleh dinyalakan di lantai dulu). Begitu terangkat dan diam, tare jalan sendiri (diulang tiap ~4 detik bila ditolak, maks %d kali).",
                     auto_tries_max_);
    }

    // Jalankan sampai ros::ok() false atau *keep_running false.
    void loop(const volatile bool *keep_running = nullptr)
    {
        FootADC adc;
        if (!adc.open_bus())
        {
            ROS_ERROR("Gagal membuka /dev/i2c-1 untuk sensor tekanan (coba: sudo usermod -aG i2c $USER)");
            return;
        }
        ros::Rate rate(50);   // laju nyata dibatasi waktu konversi ADS1115
        auto t_prev = std::chrono::steady_clock::now();
        int  last_tare_seq = 0, last_stand_seq = 0;
        const auto t_loop0 = std::chrono::steady_clock::now();
        double next_auto = auto_delay_;
        while (ros::ok() && (keep_running == nullptr || *keep_running))
        {
            if (auto_tare_ && !auto_done_ && !proc_.taring)
            {
                const double tl = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_loop0).count();
                if (tl >= next_auto)
                {
                    if (proc_.on_ground)
                    {
                        // Robot masih menapak di lantai (mis. baru dinyalakan supaya IMU terbaca rata): JANGAN tare, nol akan salah.
                        // Tunggu sampai robot diangkat, baru tare jalan sendiri.
                        ROS_INFO_THROTTLE(5.0, "Tare otomatis MENUNGGU: robot masih di lantai. Setelah IMU siap, ANGKAT robot (kaki menggantung, jangan sentuh telapak) -> tare jalan otomatis.");
                        next_auto = tl + 1.0;
                    }
                    else if (auto_tries_ >= auto_tries_max_)
                    {
                        ROS_ERROR("Tare otomatis GAGAL setelah %d percobaan. Pastikan robot DIANGKAT dan telapak tidak tersentuh, lalu jalankan: rostopic pub -1 /foot_tare std_msgs/Empty", auto_tries_max_);
                        auto_done_ = true;
                    }
                    else
                    {
                        auto_tries_++;
                        proc_.request_tare();
                        next_auto = tl + 4.0;
                    }
                }
            }
            float v[6];
            adc.read_all(v);                                       // kanal gagal = NaN
            auto t_now = std::chrono::steady_clock::now();
            float dt = std::chrono::duration<float>(t_now - t_prev).count();
            t_prev = t_now;

            bool sw[6];
            for (int i = 0; i < 6; i++) sw[i] = swing_[i].load();
            proc_.update(v, sw, dt);

            if (proc_.tare_seq != last_tare_seq)
            {
                last_tare_seq = proc_.tare_seq;
                if (proc_.tare_result == 1)
                {
                    ROS_INFO("TARE OK. v0 baru: %.3f %.3f %.3f %.3f %.3f %.3f",
                             proc_.v0e[0], proc_.v0e[1], proc_.v0e[2], proc_.v0e[3], proc_.v0e[4], proc_.v0e[5]);
                    save_calib();
                    auto_done_ = true;
                }
                else if (auto_tare_ && !auto_done_)
                    ROS_WARN("TARE DITOLAK: %s. Tare otomatis mencoba lagi (percobaan %d/%d). Angkat robot, jangan sentuh kaki.", proc_.tare_why, auto_tries_, auto_tries_max_);
                else
                    ROS_WARN("TARE DITOLAK: %s. Angkat robot, jangan sentuh kaki, ulangi.", proc_.tare_why);
            }

            if (proc_.stand_seq != last_stand_seq)
            {
                last_stand_seq = proc_.stand_seq;
                if (proc_.stand_result == 1)
                {
                    ROS_INFO("ACUAN BERDIRI OK. foot_k baru: %.3f %.3f %.3f %.3f %.3f %.3f  -> tiap kaki = %.2f N, CoP = (0,0) di pose ini",
                             proc_.k_value(0), proc_.k_value(1), proc_.k_value(2), proc_.k_value(3), proc_.k_value(4), proc_.k_value(5),
                             proc_.f_stand());
                    save_calib();
                }
                else
                {
                    ROS_WARN("ACUAN BERDIRI DITOLAK: keenam kaki harus menapak (F >= 2 N) dan diam selama 3 detik.");
                    static const char *NM[6] = {"L1", "L2", "L3", "R1", "R2", "R3"};
                    std::string miss, dead;
                    for (int i = 0; i < 6; i++)
                    {
                        if (proc_.stand_missing & (1 << i)) miss += std::string(NM[i]) + " ";
                        if (proc_.dead_mask & (1 << i))     dead += std::string(NM[i]) + " ";
                    }
                    if (!miss.empty()) ROS_WARN("  kaki yang belum terbaca menapak: %s-> jika kaki itu SUDAH menapak tapi tetap 0 N, sensornya tidak merespons (cek kabel/FSR/ADS1115 untuk kanal itu).", miss.c_str());
                    if (!dead.empty()) ROS_WARN("  sensor TIDAK MERESPONS tekanan (selisih V berdiri-terangkat < 0.02 V): %s", dead.c_str());
                }
            }

            if (proc_.open_mask)
            {
                static const char *NMO[6] = {"L1", "L2", "L3", "R1", "R2", "R3"};
                std::string op;
                for (int i = 0; i < 6; i++) if (proc_.open_mask & (1 << i)) op += std::string(NMO[i]) + " ";
                ROS_WARN_THROTTLE(5.0, "Sensor %s-> tegangan ~0 V: kabel / solder / konektor putus atau longgar (sensor sehat selalu > 0.05 V saat terangkat). Gerakkan kabelnya sambil lihat /foot_force.", op.c_str());
            }
            if (proc_.swing_conflict)
            {
                static const char *NMC[6] = {"L1", "L2", "L3", "R1", "R2", "R3"};
                std::string cf;
                for (int i = 0; i < 6; i++) if (proc_.swing_conflict & (1 << i)) cf += std::string(NMC[i]) + " ";
                ROS_WARN_THROTTLE(5.0, "Kaki diperintah AYUN tapi sensor masih membaca > 2 N: %s-> kaki belum benar-benar terangkat (naikkan tinggi angkat) atau sensor menempel (histeresis FSR).", cf.c_str());
            }

            ROS_INFO_THROTTLE(10.0, "ADS1115: %ld bacaan register-config dibuang, %ld lonjakan antar-kanal dibuang, %ld ulang MUX",
                              adc.rejected_count(), adc.glitch_count(), adc.mux_retry_count());
            std_msgs::Float32MultiArray raw;
            raw.data.assign(v, v + 6);
            raw_pub_.publish(raw);

            std_msgs::Float32MultiArray st;
            st.data.resize(15);
            for (int i = 0; i < 6; i++) { st.data[i] = proc_.F[i]; st.data[6 + i] = proc_.contact[i] ? 1.0f : 0.0f; }
            st.data[12] = proc_.taring ? 1.0f : (proc_.valid ? 0.0f : -1.0f);
            st.data[13] = (float)proc_.open_mask;
            st.data[14] = proc_.on_ground ? 1.0f : 0.0f;
            state_pub_.publish(st);

            rate.sleep();
        }
    }

private:
    ros::Publisher  raw_pub_, state_pub_;
    ros::Subscriber tare_sub_, phase_sub_, stand_sub_;
    bool   auto_tare_ = false, auto_done_ = false;
    double auto_delay_ = 3.0;
    int    auto_tries_ = 0, auto_tries_max_ = 15;
    FootProcessor   proc_;
    std::atomic<bool> swing_[6];

    std::string calib_path_;

    // File: 12 angka = v0[6] lalu k[6]. Ditulis setelah tare / acuan berdiri BERHASIL, dibaca saat node start.
    void save_calib()
    {
        std::ofstream f(calib_path_.c_str());
        if (!f) { ROS_WARN("Gagal menyimpan kalibrasi ke %s", calib_path_.c_str()); return; }
        f.precision(6);
        for (int i = 0; i < 6; i++) f << proc_.v0e[i] << " ";
        f << "\n";
        for (int i = 0; i < 6; i++) f << proc_.k_value(i) << " ";
        f << "\n";
        ROS_INFO("Kalibrasi disimpan: %s (hapus file ini untuk kembali ke foot_calib.h)", calib_path_.c_str());
    }
    void load_saved_calib()
    {
        std::ifstream f(calib_path_.c_str());
        if (!f) { ROS_INFO("Kalibrasi: memakai foot_calib.h (belum ada %s)", calib_path_.c_str()); return; }
        float v0[6], k[6];
        bool ok = true;
        for (int i = 0; i < 6; i++) { if (!(f >> v0[i]) || !(v0[i] >= 0.0f && v0[i] < 2.0f)) ok = false; }
        for (int i = 0; ok && i < 6; i++) { if (!(f >> k[i]) || !(k[i] > 0.1f && k[i] < 500.0f)) ok = false; }
        if (!ok) { ROS_WARN("File kalibrasi %s rusak -> memakai foot_calib.h", calib_path_.c_str()); return; }
        proc_.set_calibration(v0, k);
        ROS_INFO("Kalibrasi dimuat dari %s: v0 %.3f %.3f %.3f %.3f %.3f %.3f | k %.2f %.2f %.2f %.2f %.2f %.2f",
                 calib_path_.c_str(), v0[0], v0[1], v0[2], v0[3], v0[4], v0[5], k[0], k[1], k[2], k[3], k[4], k[5]);
    }

    void tareCb(const std_msgs::Empty::ConstPtr &)
    {
        ROS_INFO("Tare sensor tekanan dimulai (2 detik). Pastikan robot DIANGKAT dan kaki tidak disentuh.");
        proc_.request_tare();
    }
    void standCb(const std_msgs::Empty::ConstPtr &)
    {
        ROS_INFO("Acuan berdiri dimulai (3 detik). Robot harus berdiri rata, keenam kaki menapak, diam.");
        proc_.request_stand_ref();
    }
    void phaseCb(const std_msgs::Int32MultiArray::ConstPtr &m)
    {
        if (m->data.size() < 6) return;
        for (int i = 0; i < 6; i++) swing_[i] = (m->data[i] != 0);
    }
};

#endif
