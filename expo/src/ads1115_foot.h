#ifndef ADS1115_FOOT_H_
#define ADS1115_FOOT_H_
// Pembaca 6 sensor tekanan RFP602 lewat 2 modul ADS1115 (I2C).
// Dipakai oleh sensor_node (thread foot_force_loop) dan test_foot.cpp.
#include <cstdint>
#include <cmath>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/file.h>
#include <mutex>
#include "../include/foot_glitch.h"   // penyaring nilai tersasar antar-kanal
 
// Pemetaan indeks kaki -> (alamat ADS1115, kanal).
// URUTAN INDEKS HARUS SAMA DENGAN kL1,kL2,kL3,kR1,kR2,kR3 (0..5) di program gait.
// >>> UBAH sesuai kabel aslimu. Cek dengan test_foot: tekan satu telapak, lihat kolom mana yang naik.
#define FOOT_HOLD_FAIL 3   // siklus berturut-turut nilai lama boleh ditahan bila baca gagal
struct FootChan { uint8_t addr; int ch; };
static const FootChan FOOT_MAP[6] = {
    {0x48, 2},  // indeks 0 = L1
    {0x48, 1},  // indeks 1 = L2
    {0x48, 0},  // indeks 2 = L3
    {0x49, 1},  // indeks 3 = R1   (hasil uji tekan telapak)
    {0x49, 0},  // indeks 4 = R2
    {0x48, 3},  // indeks 5 = R3
};
 

// ---------------------------------------------------------------------------------------------------------
// TEMUAN dari kalibrasi_mentah_*.csv: lonjakan 2.1724 / 2.6844 / 3.1964 / 3.7084 V (dan 0.000 V pada kanal yang normalnya > 0.05 V)
// adalah ISI REGISTER CONFIG ADS1115 (0x43E3 / 0x53E3 / 0x63E3 / 0x73E3 = OS=0, MUX=AIN0..3, dan 0xC3E3..0xF3E3 = OS=1 -> negatif -> dulu
// dipotong jadi 0 V) yang terbaca sebagai DATA konversi. Itu terjadi bila penunjuk register (pointer) chip tidak sedang menunjuk register
// konversi saat dibaca (transaksi tulis-pointer dan baca terpisah disela transaksi lain / program lain yang juga membaca ADS1115 yang sama).
// Pembacaan seperti itu SELALU dibuang di sini, dan dulu ia meracuni v0 (auto-zero) sehingga kaki terangkat terbaca 5-12 N.
// ---------------------------------------------------------------------------------------------------------
static inline bool ads_is_config_image(int16_t raw)
{
    const uint16_t u = (uint16_t)raw;
    return (u & 0x0FFF) == 0x03E3 && ((u >> 12) & 0x07) >= 4;     // bit 14..12 = MUX 100..111 (kanal single-ended yang dipakai)
}
// Konversi raw -> volt. false = pembacaan tidak valid (isi register config, atau negatif besar).
static inline bool ads_decode(int16_t raw, float &volt)
{
    if (ads_is_config_image(raw)) return false;
    if (raw < -40) return false;                 // single-ended GND: noise paling banyak -beberapa LSB; negatif besar = bukan data
    if (raw < 0) raw = 0;
    volt = raw * 0.000125f;                      // LSB = 125 uV pada +/-4.096 V
    return true;
}

class FootADC
{
public:
    FootADC() : fd_(-1), lock_fd_(-1), glitches_(0), mux_retries_(0), rejected_(0) { for (int i = 0; i < 6; i++) { last_ok_[i] = NAN; fail_n_[i] = 0; } for (int i = 0; i < 6; i++) { hn_[i] = 0; h_[i][0] = h_[i][1] = h_[i][2] = 0.0f; } }
    ~FootADC() { if (fd_ >= 0) close(fd_); if (lock_fd_ >= 0) close(lock_fd_); }
 
    bool open_bus(const char *dev = "/dev/i2c-1")
    {
        fd_ = open(dev, O_RDWR);
        lock_fd_ = open("/tmp/ads1115_foot.lock", O_CREAT | O_RDWR, 0666);   // kunci antar-PROGRAM: hanya satu pembaca ADS1115 sekaligus
        return fd_ >= 0;
    }
 
    // Transaksi ATOMIK (satu ioctl I2C_RDWR = pointer + baca dengan repeated-start, bus dikunci selama transaksi): thread/program lain
    // tidak bisa menyela di antara "tulis pointer" dan "baca", jadi penunjuk register tidak bisa berubah di tengah jalan.
    bool reg_read16(uint8_t addr, uint8_t reg, uint16_t &val)
    {
        uint8_t out[2] = {0, 0};
        struct i2c_msg msgs[2];
        msgs[0].addr = addr; msgs[0].flags = 0;        msgs[0].len = 1; msgs[0].buf = &reg;
        msgs[1].addr = addr; msgs[1].flags = I2C_M_RD; msgs[1].len = 2; msgs[1].buf = out;
        struct i2c_rdwr_ioctl_data d; d.msgs = msgs; d.nmsgs = 2;
        if (ioctl(fd_, I2C_RDWR, &d) < 0) return false;
        val = (uint16_t)((out[0] << 8) | out[1]);
        return true;
    }
    bool reg_write16(uint8_t addr, uint8_t reg, uint16_t val)
    {
        uint8_t buf[3] = {reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF)};
        struct i2c_msg m; m.addr = addr; m.flags = 0; m.len = 3; m.buf = buf;
        struct i2c_rdwr_ioctl_data d; d.msgs = &m; d.nmsgs = 1;
        return ioctl(fd_, I2C_RDWR, &d) >= 0;
    }

    // Satu kanal, single-shot, +/-4.096 V, 860 SPS. false bila I2C gagal / konversi tidak selesai / data tidak valid.
    // Urutan: kunci -> tulis config (mulai konversi) -> tunggu bit OS = 1 & MUX cocok (config dibaca atomik) -> baca data atomik ->
    // tolak bila data = isi register config (ads_decode) -> ulangi maksimal 3 kali.
    bool read_volt(uint8_t addr, int ch, float &volt)
    {
        if (fd_ < 0 || ch < 0 || ch > 3) return false;
        std::lock_guard<std::mutex> tl(thread_mutex());                     // antar-thread (sensor.cpp: foot thread + thread lain di proses sama)
        if (lock_fd_ >= 0) flock(lock_fd_, LOCK_EX);                         // antar-program (mis. kalibrasi_kaki dijalankan saat node sensor masih hidup)
        bool ok = false;
        const uint8_t want_mux = (uint8_t)(4 + ch);                          // 100..111 = AINch/GND
        for (int attempt = 0; attempt < 3 && !ok; attempt++)
        {
            if (!reg_write16(addr, 0x01, (uint16_t)(((0xC3 | (ch << 4)) << 8) | 0xE3))) break;   // OS=1, MUX=AINch/GND, PGA=4.096V, 860SPS
            bool ready = false, mux_ok = false;
            for (int t = 0; t < 6 && !ready; t++)                            // tunggu bit OS = 1 (konversi selesai)
            {
                usleep(t == 0 ? 1300 : 400);
                uint16_t c;
                if (!reg_read16(addr, 0x01, c)) { ready = false; break; }
                ready  = (c & 0x8000) != 0;
                mux_ok = (((c >> 12) & 0x07) == want_mux);
            }
            if (!ready) break;
            if (!mux_ok) { mux_retries_++; continue; }                       // kanal tidak berpindah -> ulangi
            uint16_t d;
            if (!reg_read16(addr, 0x00, d)) break;
            if (ads_decode((int16_t)d, volt)) ok = true;
            else rejected_++;                                                // isi register config / negatif besar -> buang, coba lagi
        }
        if (lock_fd_ >= 0) flock(lock_fd_, LOCK_UN);
        return ok;
    }

    // Satu kanal dengan DUA konversi: konversi pertama dibuang.
    // ADS1115 memakai satu ADC untuk 4 kanal; sumber FSR + resistor pembagi berimpedansi tinggi sehingga
    // sisa tegangan kanal sebelumnya (yang sedang ditekan) masih "bocor" ke kanal berikutnya pada konversi pertama.
    // Akibatnya telapak yang TERANGKAT ikut terbaca > 0 bila tetangganya menapak. Konversi ke-2 sudah bersih.
    bool read_volt_settled(uint8_t addr, int ch, float &volt)
    {
        float dummy;
        if (!read_volt(addr, ch, dummy)) return false;
        return read_volt(addr, ch, volt);
    }
 
    // Baca keenam kaki. Kanal yang GAGAL diisi NaN (bukan 0), supaya kendali tidak mengira "kaki terangkat".
    // Urutan penyaringan: (1) buang nilai tersasar antar-kanal (FootGlitchGuard), (2) median-3 buang lonjakan 1 sampel
    // (keluaran tertunda 1 sampel).
    int read_all(float v[6])
    {
        float x[6];
        int ok = 0;
        for (int i = 0; i < 6; i++)
        {
            if (!read_volt_settled(FOOT_MAP[i].addr, FOOT_MAP[i].ch, x[i]))
            {
                // gagal baca sesaat: tahan nilai baik terakhir maksimal FOOT_HOLD_FAIL siklus (jangan langsung NaN -> seluruh frame /foot_state
                // jadi "SENSOR ERROR" dan semua kaki tampak 0). Lebih lama dari itu baru NaN (kanal benar-benar mati).
                if (!std::isnan(last_ok_[i]) && fail_n_[i] < FOOT_HOLD_FAIL) { fail_n_[i]++; x[i] = last_ok_[i]; }
                else x[i] = NAN;
            }
            else { ok++; fail_n_[i] = 0; last_ok_[i] = x[i]; }
        }
        guard_.filter(x);
        for (int i = 0; i < 6; i++)
        {
            if (std::isnan(x[i])) { v[i] = NAN; hn_[i] = 0; continue; }
            h_[i][2] = h_[i][1]; h_[i][1] = h_[i][0]; h_[i][0] = x[i];
            if (hn_[i] < 3) hn_[i]++;
            if (hn_[i] < 3) { v[i] = x[i]; continue; }
            float a = h_[i][0], b = h_[i][1], c = h_[i][2];
            float med = fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
            if (fabsf(b - med) > 0.15f) glitches_++;                    // titik tengah adalah lonjakan
            v[i] = med;
        }
        return ok;
    }

    long glitch_count() const { return glitches_ + guard_.count(); }
    long mux_retry_count() const { return mux_retries_; }
    long rejected_count() const { return rejected_; }   // jumlah pembacaan "isi register config" yang dibuang
 
private:
    int fd_, lock_fd_;
    long glitches_;
    long mux_retries_;
    long rejected_;
    float last_ok_[6];
    int   fail_n_[6];
    static std::mutex &thread_mutex() { static std::mutex m; return m; }
    FootGlitchGuard guard_;
    int   hn_[6];
    float h_[6][3];
};
 
#endif