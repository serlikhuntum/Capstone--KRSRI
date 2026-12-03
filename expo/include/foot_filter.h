#ifndef FOOT_FILTER_H_
#define FOOT_FILTER_H_
// =====================================================================================
// Pengolah sinyal 6 sensor tekanan telapak (RFP602 / FSR) -> gaya F tiap kaki + status kontak.
//
// TARGET (sesuai soal):
//   * kaki terangkat / tidak menapak  -> F = 0.00 PERSIS (bukan 0.3, bukan 2.00)
//   * kaki menapak                     -> F  > FOOT_ON (= 2.00)
//
// Kenapa pembacaan lama tidak bisa persis 0:
//   F = k*(V - v0) memakai v0 yang diukur SEKALI. Begitu tegangan "tanpa beban" bergeser sedikit
//   (drift suhu, tegangan sensor/divider berubah, telapak ikut menahan berat kaki, kabel bergeser),
//   V - v0 tidak lagi 0 dan F tidak lagi 0. Tidak ada zona mati (deadband), tidak ada histeresis,
//   dan tidak ada cara menyetel ulang nol.
//
// Yang dilakukan di sini:
//   1. TARE   : v0 per sensor diukur ulang kapan saja (robot diangkat -> kirim /foot_tare).
//   2. AUTO-ZERO pelan: saat kaki fase ayun (swing) / jelas tidak terbebani, v0 ikut bergerak mengikuti drift.
//   3. DEADBAND + HISTERESIS: kontak baru "ON" bila F >= FOOT_ON selama beberapa sampel berturut-turut,
//      baru "OFF" bila F < FOOT_OFF. Selama tidak kontak, F dikeluarkan = 0.0f tepat.
//   4. SKALA  : F dalam newton (perkiraan): berdiri rata (6 kaki menapak) ~ m*g/6 (> FOOT_ON).
// =====================================================================================
#include <cmath>
#include <vector>
#include <algorithm>
#include <atomic>
#include "../src/foot_calib.h"      // foot_v0[6], foot_k[6] (SATU-SATUNYA tempat kalibrasi bawaan)

// ---- Parameter yang boleh disetel -------------------------------------------------
// SATUAN F = NEWTON (PERKIRAAN). Skala: saat berdiri rata tiap kaki dianggap menahan m*g/6 (beban merata).
//   m = 3,1 kg  ->  m*g = 30,4 N  ->  F_stand = 5,07 N per kaki.   (massa dapat disetel: param ROS ~robot_mass_kg)
// Karena asumsi "beban merata", hasilnya adalah PERKIRAAN gaya, bukan hasil ukur. Untuk hasil ukur: kalibrasi dengan
// timbangan/beban acuan (gram x 0,00981 = N).
#define FOOT_ROBOT_MASS_KG 3.11f // massa robot (kg)  (3.11 kg -> m*g = 30.5 N -> 5.08 N per kaki saat berdiri rata)
#define FOOT_G             9.81f // m/s^2
#define FOOT_ON           2.0f   // N: F >= ini (berturut-turut FOOT_ON_SAMPLES sampel) -> KONTAK (tumpu), ~40% beban berdiri
#define FOOT_OFF          1.5f   // N: F <  ini -> kontak lepas (histeresis, mencegah kedip di sekitar 2.0 N)
#define FOOT_ON_SAMPLES   3      // jumlah sampel berturut-turut di atas FOOT_ON (buang lonjakan 1-2 sampel)
#define FOOT_LPF_HZ       6.0f   // low-pass F
#define FOOT_ADAPT_BAND   1.0f   // N, auto-zero (kaki tidak kontak, bukan swing) hanya bila F mentah < ini
#define FOOT_ADAPT_BAND_SW 1.8f  // N, idem untuk kaki fase ayun; HARUS < FOOT_ON supaya tidak menyerap kontak nyata
#define FOOT_ADAPT_MAX_V  0.02f  // auto-zero (robot di lantai) tidak boleh menggeser v0 lebih dari ini dari v0 kalibrasi (V).
                                 // DULU 0.15 V = LEBIH BESAR dari seluruh sinyal sensor (0.01-0.11 V) -> v0 bisa "tersedot" oleh nilai palsu.
#define FOOT_ADAPT_MAX_V_LIFT 0.06f // idem, tetapi saat robot terdeteksi DIANGKAT (on_ground = false)
#define FOOT_ADAPT_WIN_V  0.04f  // sampel yang beda > ini dari v0 efektif TIDAK dipakai auto-zero (lonjakan 0.000 V / 2-3.7 V dibuang, bukan diserap)
#define FOOT_TAU_LIFT     1.0f   // detik, laju auto-zero saat robot terangkat (semua kaki tak terbebani)
// ---- DETEKSI "ROBOT DI LANTAI" (berat total) ----
// Robot yang menapak menahan berat m*g; robot yang diangkat menahan ~0. Jumlah gaya SEMUA kaki dipakai sebagai saklar:
//   jumlah < FOOT_GROUND_OFF * m*g  -> semua F = 0.00 dan semua kontak = false (robot diangkat), apa pun drift per sensor.
//   jumlah >= FOOT_GROUND_ON  * m*g -> robot di lantai, kaki yang F >= FOOT_ON dianggap menapak.
#define FOOT_GROUND_ON      0.50f
#define FOOT_GROUND_OFF     0.35f
#define FOOT_GROUND_OFF_SEC 0.20f  // detik jumlah gaya harus di bawah FOOT_GROUND_OFF sebelum dinyatakan "diangkat"
#define FOOT_TAU_SWING    0.5f   // detik, laju auto-zero saat kaki fase ayun
#define FOOT_TAU_IDLE     6.0f   // detik, laju auto-zero saat tidak kontak tapi bukan swing (0 = matikan)
#define FOOT_SWING_HOLD   0.15f  // detik: kaki harus sudah ayun selama ini sebelum auto-zero dipakai
#define FOOT_SWING_GATE   0.10f  // detik sejak /leg_phase = AYUN: kaki dipaksa "angkat" (F = 0). Kaki yang diperintah mengayun tidak boleh
                                 // menahan beban; pembacaan > 2 N di sini hampir pasti sensor "menempel" (histeresis FSR), bukan kontak nyata.
#define FOOT_LAND_SEC     0.8f   // detik setelah fase ayun selesai (kaki mendarat): kontak dikenali dengan 1 sampel saja (bukan 3)
#define FOOT_OFF_STANCE   1.0f   // N: kaki fase TUMPU baru dianggap lepas bila F < ini (lebih longgar dari FOOT_OFF = 1.5 supaya tidak kedip)
#define FOOT_CONFLICT_SEC 0.4f   // detik: kaki diperintah ayun tapi sensor tetap > FOOT_ON selama ini -> dilaporkan (swing_conflict)
#define FOOT_FMAX_FACTOR  1.2f   // satu kaki tidak mungkin menahan > 1.2 x BERAT robot. Pembacaan di atas itu dianggap lonjakan palsu
                                 // (log: L1 sempat 42-49 N padahal robot 30.4 N) dan ditahan di nilai sebelumnya.
#define FOOT_SPIKE_HOLD   15     // maksimal sampel berturut-turut yang ditahan (sesudah itu nilai diterima apa adanya)
#define FOOT_OPEN_V       0.02f  // V: tegangan sensor sehat tidak pernah serendah ini (baseline terangkat semua kaki >= 0.09 V)
#define FOOT_OPEN_SEC     1.0f   // detik di bawah FOOT_OPEN_V -> dilaporkan sebagai kabel putus / konektor longgar (open_mask)
#define FOOT_STAND_SEC    3.0f   // lama pengukuran acuan berdiri (detik)
#define FOOT_TARE_SEC     2.0f   // lama pengukuran tare (detik)
#define FOOT_TARE_MAX_PP  0.08f  // tare ditolak bila sebaran P10-P90 sebuah kanal > ini (V) (kaki bergerak). P10-P90, BUKAN min-max:
                                 // satu lonjakan tersasar (0.1-0.4 V) tidak boleh menggagalkan tare.
#define FOOT_MIN_SAMPLES  8      // sampel minimum untuk tare / acuan berdiri. Laju baca sensor NYATA hanya ~6-9 Hz (bukan 50 Hz),
                                 // jadi syarat lama ">= 20 sampel" dalam 2 detik tidak pernah terpenuhi -> tare SELALU ditolak.
#define FOOT_TARE_MAX_DV  0.25f  // tare ditolak bila hasilnya > v0 acuan (kalibrasi / tare sebelumnya) + ini (V). Hanya pengaman kasar:
                                 // tare TETAP mengandaikan robot benar-benar diangkat saat tombol/topik tare dikirim

class FootProcessor
{
public:
    // Hasil terakhir (dibaca setelah update())
    float F[6];            // gaya per kaki (N, perkiraan). 0.0f tepat bila tidak kontak, NaN bila kanal gagal dibaca
    bool  contact[6];      // true = menapak/tumpu
    bool  valid;           // false bila ada kanal NaN (data tidak boleh dipakai untuk CoP)
    bool  taring;          // true selama proses tare berlangsung
    int   stand_result;    // 0 = belum pernah, 1 = acuan berdiri terakhir berhasil, -1 = ditolak
    bool  standing;        // true selama pengukuran acuan berdiri
    int   tare_result;     // 0 = belum pernah, 1 = tare terakhir berhasil, -1 = tare terakhir ditolak
    float v0e[6];          // v0 efektif (setelah tare / auto-zero)
    int   stand_missing = 0;  // bit i = 1 bila kaki i belum terbaca menapak saat acuan berdiri diminta
    int   dead_mask = 0;      // bit i = 1 bila sensor kaki i tidak merespons saat acuan berdiri (selisih V < 0.02) -> cek kabel/FSR
    const char *tare_why = "";  // alasan tare terakhir ditolak (teks)
    bool  gate_swing = true;   // true = kaki fase ayun dipaksa tidak kontak (param ROS ~gate_swing). false = murni sensor (untuk diagnosis)
    int   swing_conflict = 0;  // bit i = 1 bila kaki i diperintah ayun tapi sensor masih menekan > FOOT_ON (kaki tidak benar-benar terangkat / sensor menempel)
    int   open_mask = 0;       // bit i = 1 bila tegangan kaki i < FOOT_OPEN_V selama >= FOOT_OPEN_SEC (kabel/solder/konektor putus)
    long  spike_count = 0;     // jumlah sampel gaya yang dibuang karena melebihi FOOT_FMAX_FACTOR x berat
    bool  on_ground = false;   // true = jumlah gaya >= 50% berat robot (robot di lantai). false = diangkat -> F semua kaki = 0
    int   tare_seq = 0;    // naik 1 setiap tare selesai (berhasil ATAU ditolak) -> runner mendeteksi kejadian baru
    int   stand_seq = 0;   // idem untuk acuan berdiri

    FootProcessor() { init_default(); }

    // v0cal / k dari hasil `./kalibrasi_kaki cal` (k = 1/(vs - v0), jadi berdiri rata -> 1.0 sebelum dikali f_stand = m*g/6)
    void set_calibration(const float v0cal[6], const float k[6])
    {
        for (int i = 0; i < 6; i++) { v0c_[i] = v0cal[i]; v0t_[i] = v0cal[i]; v0e[i] = v0cal[i]; k_[i] = k[i]; }
    }

    // Massa robot (kg) -> gaya per kaki saat berdiri rata (N) = m*g/6
    void  set_robot_mass(float kg) { if (kg > 0.0f) f_stand_ = kg * FOOT_G / 6.0f; }
    float f_stand() const { return f_stand_; }

    // Boleh dipanggil dari thread lain (mis. callback ROS).
    void request_tare() { tare_req_ = true; }

    // ACUAN BERDIRI: robot berdiri rata (keenam kaki menapak) lalu panggil ini. Tiap kaki diskalakan ulang
    // (k_i = 1/(Vs_i - v0_i)) sehingga pada pose itu keenam kaki sama-sama = m*g/6 dan CoP = (0, 0).
    // Mengandaikan beban di pose acuan memang merata. Lakukan SETELAH tare.
    void request_stand_ref() { stand_req_ = true; }
    float k_value(int i) const { return k_[i]; }

    // v[6]     : tegangan (V), NaN = gagal baca
    // swing[6] : (boleh nullptr) true bila kaki sedang fase ayun menurut program gait
    // dt       : detik sejak update sebelumnya
    void update(const float v[6], const bool *swing, float dt)
    {
        if (dt < 0.001f) dt = 0.001f;
        if (dt > 0.2f)   dt = 0.2f;

        valid = true;
        for (int i = 0; i < 6; i++) if (std::isnan(v[i])) valid = false;

        if (!valid)                       // jangan menganggap kanal gagal sebagai "kaki terangkat"
        {
            for (int i = 0; i < 6; i++) { F[i] = std::isnan(v[i]) ? NAN : F[i]; }
            first_ = true;
            return;
        }

        // ---------- TARE ----------
        if (tare_req_.exchange(false)) { taring = true; tare_t_ = 0.0f; for (int i = 0; i < 6; i++) tare_buf_[i].clear(); }
        if (taring)
        {
            for (int i = 0; i < 6; i++) { tare_buf_[i].push_back(v[i]); F[i] = 0.0f; contact[i] = false; lp_[i] = 0.0f; on_cnt_[i] = 0; }
            tare_t_ += dt;
            if (tare_t_ >= FOOT_TARE_SEC) finish_tare();
            return;
        }

        // ---------- ACUAN BERDIRI (pengukuran berjalan, tampilan tetap normal) ----------
        if (stand_req_.exchange(false))
        {
            bool all = true;
            stand_missing = 0;
            for (int i = 0; i < 6; i++) if (!contact[i]) { all = false; stand_missing |= (1 << i); }
            if (!all) { stand_result = -1; stand_seq++; }   // harus 6 kaki menapak (stand_missing = kaki yang belum terbaca menapak)
            else { standing = true; stand_t_ = 0.0f; for (int i = 0; i < 6; i++) stand_buf_[i].clear(); }
        }
        if (standing)
        {
            for (int i = 0; i < 6; i++) stand_buf_[i].push_back(v[i]);
            stand_t_ += dt;
            if (stand_t_ >= FOOT_STAND_SEC) finish_stand();
        }

        const float a = dt / (dt + 1.0f / (2.0f * (float)M_PI * FOOT_LPF_HZ));
        for (int i = 0; i < 6; i++)
        {
            low_t_[i] = (v[i] < FOOT_OPEN_V) ? (low_t_[i] + dt) : 0.0f;
            if (low_t_[i] >= FOOT_OPEN_SEC) open_mask |= (1 << i); else open_mask &= ~(1 << i);
        }
        const float fmax = FOOT_FMAX_FACTOR * 6.0f * f_stand_;

        // ================= PASS 1: gaya mentah + auto-zero + low-pass tiap kaki =================
        for (int i = 0; i < 6; i++)
        {
            const bool sw = (swing != nullptr) && swing[i];
            swing_t_[i]  = sw ? (swing_t_[i] + dt) : 0.0f;
            stance_t_[i] = sw ? 0.0f : std::min(stance_t_[i] + dt, 100.0f);
            gate_[i] = gate_swing && sw && (swing_t_[i] >= FOOT_SWING_GATE);
            if (gate_[i]) { contact[i] = false; on_cnt_[i] = 0; }      // kaki ayun: tidak kontak

            float Fraw = f_stand_ * k_[i] * std::max(v[i] - v0e[i], 0.0f);   // gaya mentah (tidak pernah negatif)

            // ---------- AUTO-ZERO: ikut drift hanya bila kaki jelas tidak terbebani ----------
            float tau = 0.0f, band = 0.0f;
            if (!contact[i])
            {
                if (!on_ground)                                  { tau = FOOT_TAU_LIFT;  band = 1.0e9f; }   // robot diangkat: SEMUA kaki tak terbebani
                else if (swing_t_[i] >= FOOT_SWING_HOLD)         { tau = FOOT_TAU_SWING; band = FOOT_ADAPT_BAND_SW; }
                else if (FOOT_TAU_IDLE > 0.0f)                   { tau = FOOT_TAU_IDLE;  band = FOOT_ADAPT_BAND; }
            }
            // sampel yang jauh dari v0 efektif (mis. 0.000 V atau 2-3.7 V dari bacaan register salah) = lonjakan, JANGAN diserap
            if (tau > 0.0f && Fraw < band && std::fabs(v[i] - v0e[i]) < FOOT_ADAPT_WIN_V)
            {
                const float maxv = on_ground ? FOOT_ADAPT_MAX_V : FOOT_ADAPT_MAX_V_LIFT;
                float nv0 = v0e[i] + (dt / (dt + tau)) * (v[i] - v0e[i]);
                nv0 = std::min(std::max(nv0, v0t_[i] - maxv), v0t_[i] + maxv);
                v0e[i] = nv0;
                Fraw = f_stand_ * k_[i] * std::max(v[i] - v0e[i], 0.0f);
            }

            // ---------- pengaman lonjakan: satu kaki tidak mungkin > 1.2 x berat robot ----------
            if (!first_ && Fraw > fmax && spike_n_[i] < FOOT_SPIKE_HOLD) { spike_n_[i]++; spike_count++; Fraw = prevF_[i]; }
            else spike_n_[i] = 0;
            prevF_[i] = Fraw;

            // ---------- low-pass ----------
            if (first_) lp_[i] = Fraw; else lp_[i] += a * (Fraw - lp_[i]);
        }

        // ================= PASS 2: robot di lantai atau diangkat? (jumlah gaya semua kaki) =================
        {
            const float W = 6.0f * f_stand_;
            float fsum = 0.0f;
            for (int i = 0; i < 6; i++) if (!gate_[i]) fsum += lp_[i];
            if (!on_ground)
            {
                if (fsum >= FOOT_GROUND_ON * W) { on_ground = true; ground_low_t_ = 0.0f; }
            }
            else
            {
                if (fsum < FOOT_GROUND_OFF * W) { ground_low_t_ += dt; if (ground_low_t_ >= FOOT_GROUND_OFF_SEC) on_ground = false; }
                else ground_low_t_ = 0.0f;
            }
        }

        // ================= PASS 3: kontak (histeresis) + keluaran F =================
        for (int i = 0; i < 6; i++)
        {
            const bool sw = (swing != nullptr) && swing[i];

            // ---------- kaki fase ayun: F = 0 persis, dan laporkan bila sensor tetap menekan ----------
            if (gate_[i])
            {
                conflict_t_[i] = (lp_[i] >= FOOT_ON) ? (conflict_t_[i] + dt) : 0.0f;
                if (conflict_t_[i] >= FOOT_CONFLICT_SEC) swing_conflict |= (1 << i); else swing_conflict &= ~(1 << i);
                F[i] = 0.0f;
                continue;
            }
            conflict_t_[i] = 0.0f; swing_conflict &= ~(1 << i);

            // ---------- robot diangkat: SEMUA kaki = 0.00 persis, tidak ada kontak ----------
            if (!on_ground) { contact[i] = false; on_cnt_[i] = 0; F[i] = 0.0f; continue; }

            // ---------- histeresis kontak ----------
            // Kaki yang baru mendarat (fase tumpu < FOOT_LAND_SEC) dikenali dalam 1 sampel; kaki tumpu tidak mudah lepas.
            const bool  landing = !sw && stance_t_[i] < FOOT_LAND_SEC;
            const int   need    = landing ? 1 : FOOT_ON_SAMPLES;
            const float off_thr = sw ? FOOT_OFF : FOOT_OFF_STANCE;
            if (!contact[i])
            {
                on_cnt_[i] = (lp_[i] >= FOOT_ON) ? (on_cnt_[i] + 1) : 0;
                if (on_cnt_[i] >= need) contact[i] = true;
            }
            else if (lp_[i] < off_thr)
            {
                contact[i] = false;
                on_cnt_[i] = 0;
            }
            F[i] = contact[i] ? lp_[i] : 0.0f;       // <-- inti: tidak kontak = 0.0 PERSIS
        }
        first_ = false;
    }

private:
    float stance_t_[6], conflict_t_[6], low_t_[6], prevF_[6];
    bool  gate_[6] = {false, false, false, false, false, false};
    float ground_low_t_ = 0.0f;
    int   spike_n_[6];
    float v0c_[6], v0t_[6], k_[6], lp_[6], swing_t_[6], tare_t_;   // v0t_ = baseline terakhir (kalibrasi atau tare) = pusat batas auto-zero
    float f_stand_ = FOOT_ROBOT_MASS_KG * FOOT_G / 6.0f;
    int   on_cnt_[6];
    bool  first_;
    std::atomic<bool> tare_req_, stand_req_;
    float stand_t_ = 0.0f;
    std::vector<float> stand_buf_[6];
    std::vector<float> tare_buf_[6];

    void init_default()
    {
        for (int i = 0; i < 6; i++)
        {
            v0c_[i] = foot_v0[i]; v0t_[i] = foot_v0[i]; v0e[i] = foot_v0[i]; k_[i] = foot_k[i];
            F[i] = 0.0f; contact[i] = false; lp_[i] = 0.0f; swing_t_[i] = 0.0f; on_cnt_[i] = 0;
            stance_t_[i] = 100.0f; conflict_t_[i] = 0.0f; low_t_[i] = 0.0f; prevF_[i] = 0.0f; spike_n_[i] = 0;   // 100 = "sudah lama tumpu" (bukan baru mendarat)
        }
        valid = false; taring = false; tare_result = 0; stand_result = 0; standing = false; stand_req_ = false; tare_t_ = 0.0f; first_ = true; tare_req_ = false;
    }

    static float median(std::vector<float> &x)
    {
        std::sort(x.begin(), x.end());
        return x[x.size() / 2];
    }

    static float percentile(std::vector<float> x, float p)
    {
        std::sort(x.begin(), x.end());
        return x[(size_t)(p * (float)(x.size() - 1) + 0.5f)];
    }

    void finish_stand()
    {
        standing = false;
        float nk[6];
        dead_mask = 0;
        bool ok = ((int)stand_buf_[0].size() >= FOOT_MIN_SAMPLES);
        for (int i = 0; ok && i < 6; i++)
        {
            float d = median(stand_buf_[i]) - v0e[i];
            if (d < 0.02f) { ok = false; dead_mask |= (1 << i); }   // selisih terlalu kecil: sensor tidak menerima beban
            else nk[i] = 1.0f / d;
            if (!contact[i]) ok = false;                            // ada kaki yang lepas selama pengukuran
        }
        // catat SEMUA sensor mati (loop di atas berhenti di yang pertama)
        for (int i = 0; i < 6 && (int)stand_buf_[0].size() >= FOOT_MIN_SAMPLES; i++)
            if (median(stand_buf_[i]) - v0e[i] < 0.02f) dead_mask |= (1 << i);
        if (ok) { for (int i = 0; i < 6; i++) k_[i] = nk[i]; stand_result = 1; }
        else    stand_result = -1;
        stand_seq++;
    }

    void finish_tare()
    {
        taring = false;
        float nv[6];
        tare_why = "";
        bool ok = ((int)tare_buf_[0].size() >= FOOT_MIN_SAMPLES);
        if (!ok) tare_why = "sampel terlalu sedikit (laju baca sensor terlalu lambat)";
        for (int i = 0; ok && i < 6; i++)
        {
            nv[i] = median(tare_buf_[i]);
            float spread = percentile(tare_buf_[i], 0.9f) - percentile(tare_buf_[i], 0.1f);
            if (spread > FOOT_TARE_MAX_PP)          { ok = false; tare_why = "sinyal tidak diam (kaki bergerak / tersentuh)"; }
            if (nv[i] > v0t_[i] + FOOT_TARE_MAX_DV) { ok = false; tare_why = "ada telapak yang sedang tertekan (robot belum diangkat?)"; }
        }
        if (ok) { for (int i = 0; i < 6; i++) { v0e[i] = nv[i]; v0t_[i] = nv[i]; } tare_result = 1; }
        else    tare_result = -1;
        tare_seq++;
        first_ = true;
        on_ground = false; ground_low_t_ = 0.0f;
        for (int i = 0; i < 6; i++) { lp_[i] = 0.0f; contact[i] = false; on_cnt_[i] = 0; F[i] = 0.0f; }
    }
};

#endif
