// Uji dan kalibrasi 6 sensor RFP602. Keluaran: tegangan (V) -> gaya (N, PERKIRAAN).
//   g++ -std=c++14 kalibrasi_kaki.cpp -o kalibrasi_kaki
//   ./kalibrasi_kaki [massa_kg]      -> tampilan langsung: V dan F(N) tiap kaki (cek pemetaan kaki dengan menekan satu per satu)
//   ./kalibrasi_kaki cal [massa_kg]  -> kalibrasi: ukur v0 (tanpa beban) dan vs (berdiri rata); tabel lengkap + simpan CSV
// massa_kg default 3.11 (berat robot). Berdiri rata dianggap tiap kaki menahan m*g/6 (beban merata) -> F(N) = (m*g/6) * k * (V - v0).
// MATIKAN node sensor/subbb sebelum menjalankan (dua program tidak boleh membaca ADS1115 bersamaan).
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <ctime>
#include <unistd.h>
#include <cstring>
#include <chrono>
#include <vector>
#include <algorithm>
#include "ads1115_foot.h"
#include "foot_calib.h"      // foot_v0[6], foot_k[6] (dipakai tampilan langsung)
 
static const char *NM[6] = {"L1", "L2", "L3", "R1", "R2", "R3"};
static const float G = 9.81f;
static const float MASS_DEFAULT = 3.11f;   // kg, berat robot
 
struct Sample { int step; double t; float v[6]; };
 
// Rata-rata memakai MEDIAN (kebal lonjakan). noise = selisih terbesar-terkecil (mentah), supaya sisa lonjakan tetap terlihat.
// Semua sampel mentah dicatat ke 'log' untuk disimpan sebagai bukti kalibrasi.
static bool average(FootADC &adc, int step, double sec, float mean[6], float noise[6], std::vector<Sample> &log)
{
    std::vector<float> smp[6];
    auto t0 = std::chrono::steady_clock::now();
    double t;
    while ((t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count()) < sec)
    {
        float v[6];
        adc.read_all(v);
        Sample s; s.step = step; s.t = t;
        for (int i = 0; i < 6; i++) { s.v[i] = v[i]; if (!std::isnan(v[i])) smp[i].push_back(v[i]); }
        log.push_back(s);
        usleep(10000);
    }
    for (int i = 0; i < 6; i++)
    {
        if (smp[i].empty()) return false;
        std::vector<float> tt = smp[i];
        std::sort(tt.begin(), tt.end());
        mean[i] = tt[tt.size() / 2];
        noise[i] = tt.back() - tt.front();
    }
    printf("   (%zu sampel per kanal, lonjakan terdeteksi & dibuang sejauh ini: %ld)\n", smp[0].size(), adc.glitch_count());
    return true;
}
 
static void wait_enter(const char *msg) { printf("\n%s\nTekan Enter untuk mulai (diukur 8 detik)... ", msg); fflush(stdout); while (getchar() != '\n') {} }
 
int main(int argc, char **argv)
{
    bool cal = (argc > 1 && strcmp(argv[1], "cal") == 0);
    float mass = MASS_DEFAULT;
    if (cal && argc > 2) mass = (float)atof(argv[2]);
    if (!cal && argc > 1) mass = (float)atof(argv[1]);
    if (mass <= 0.0f) mass = MASS_DEFAULT;
    const float Wtot = mass * G;          // berat robot (N)
    const float Fst  = Wtot / 6.0f;       // gaya tiap kaki saat berdiri rata (N)
 
    FootADC adc;
    if (!adc.open_bus()) { printf("Gagal membuka /dev/i2c-1 (coba: sudo usermod -aG i2c $USER)\n"); return 1; }
 
    if (cal)
    {
        printf("Massa robot = %.2f kg  ->  berat = %.2f N  ->  tiap kaki saat berdiri rata = %.2f N (asumsi beban merata)\n", mass, Wtot, Fst);
        float v0[6], vs[6], n0[6], ns[6];
        std::vector<Sample> log;
        wait_enter("LANGKAH 1: robot diangkat / tidak ada yang menekan telapak sama sekali (tunggu ~30 detik agar sensor pulih).");
        if (!average(adc, 1, 8.0, v0, n0, log)) { printf("Ada kanal yang gagal dibaca.\n"); return 1; }
        wait_enter("LANGKAH 2: letakkan robot berdiri rata di pose siap() (keenam kaki menapak), biarkan diam.");
        if (!average(adc, 2, 8.0, vs, ns, log)) { printf("Ada kanal yang gagal dibaca.\n"); return 1; }
 
        float k[6], d[6], sens[6];
        // Ambang KEAMANAN (lebih ketat dari sekadar "jangan 0"): selisih < 0.05 V masih bisa dipakai tapi
        // sensitivitasnya terlalu tinggi -> rawan "kedip" / rawan ikut terganggu lonjakan kabel. < 0.02 V
        // berarti sensor itu PRAKTIS TIDAK MERESPONS beban (kabel/FSR/solder putus/longgar) -> JANGAN dipakai.
        const float D_MIN_PAKAI = 0.02f;   // di bawah ini: kaki itu TIDAK BOLEH dikalibrasi (tolak, bukan fallback k=1)
        const float D_MIN_AMAN  = 0.05f;   // di bawah ini: boleh dipakai tapi beri peringatan sensitivitas tinggi
        // V; sinyal FSR sungguhan yang diam (berdiri/terangkat, 8 detik) wajar bergoyang s/d ~0.15 V (body sway,
        // non-linearitas FSR). Lonjakan kabel/crosstalk ADS1115 yang terlihat di kalibrasi_mentah_*.csv jauh lebih
        // besar (1.9-3.7 V, ganjil sekali, mendekati rentang penuh ADC). 0.5 V memberi jarak aman di antara keduanya.
        const float NOISE_MAX   = 0.5f;
        bool any_reject = false, any_warn = false;
        printf("\nRUMUS:  k = 1 / (Vs - v0)            [1/V]\n");
        printf("        F(N) = %.2f * k * (V - v0)     <- gaya perkiraan; V = tegangan sensor (V)\n", Fst);
        printf("        sensitivitas = %.2f * k        [N/V]   (naik 1 V = sekian N)\n\n", Fst);
        printf(" kaki  v0(V)  noise1(V)  vs(V)  noise2(V)  selisih(V)    k(1/V)  sens(N/V)  F_berdiri(N)  ambang_ON(V)\n");
        for (int i = 0; i < 6; i++)
        {
            d[i] = vs[i] - v0[i];
            bool reject = (d[i] < D_MIN_PAKAI) || (n0[i] > NOISE_MAX) || (ns[i] > NOISE_MAX);
            k[i] = (d[i] > D_MIN_PAKAI) ? 1.0f / d[i] : 1.0f;     // fallback k=1 HANYA supaya tabel tidak bagi-nol; TIDAK untuk dipakai (lihat reject)
            sens[i] = Fst * k[i];
            const char *tag = "";
            if (reject)                      { tag = " <-- TOLAK: jangan tempel ke foot_calib.h, cek kabel/FSR/konektor dulu"; any_reject = true; }
            else if (d[i] < D_MIN_AMAN)       { tag = " <-- sensitivitas tinggi (selisih kecil), rawan kedip bila kabel kurang rapi"; any_warn = true; }
            if (vs[i] > 3.0f) tag = " <-- HAMPIR MENTOK";
            printf("  %s  %6.3f   %6.3f   %6.3f   %6.3f    %6.3f   %8.3f   %8.2f     %6.2f        %6.3f %s\n",
                   NM[i], v0[i], n0[i], vs[i], ns[i], d[i], k[i], sens[i], Fst, 2.0f / sens[i], tag);
        }
        printf("\nCatatan: noise1/noise2 = selisih terbesar-terkecil selama 8 detik (V). Idealnya < 0.02 V, DITOLAK bila > %.2f V\n"
               "(tanda kabel/konektor longgar atau crosstalk antar-kanal ADS1115 -- lihat kalibrasi_mentah_*.csv untuk bukti mentahnya).\n", NOISE_MAX);
        printf("Hasil F adalah PERKIRAAN: beban dianggap merata di enam kaki saat berdiri rata.\n");
        if (any_reject)
        {
            printf("\n!!! ADA KAKI DITOLAK. JANGAN tempel angka di bawah ini ke foot_calib.h apa adanya -- perbaiki dulu\n"
                   "    kabel/solder/konektor kaki yang ditolak, lalu ULANGI kalibrasi ini sampai semua kaki LULUS.\n"
                   "    (menempelkan k=1.0 hasil fallback membuat kaki itu nyaris MUSTAHIL terbaca menapak / selalu 0).\n");
        }
        else if (any_warn)
        {
            printf("\nSemua kaki LULUS (selisih >= %.2f V) tapi ada yang sensitivitasnya tinggi (lihat tanda di atas) --\n"
                   "boleh dipakai, tapi kalau sering 'kedip' di RViz, cek sambungan kaki itu juga.\n", D_MIN_PAKAI);
        }
        else
        {
            printf("\nSemua kaki LULUS dengan margin aman (selisih >= %.2f V, noise <= %.2f V).\n", D_MIN_AMAN, NOISE_MAX);
        }
 
        // ---- simpan CSV: ringkasan + data mentah ----
        char ts[32]; time_t now = time(nullptr); strftime(ts, sizeof ts, "%Y%m%d_%H%M%S", localtime(&now));
        char f1[96], f2[96];
        snprintf(f1, sizeof f1, "kalibrasi_ringkasan_%s.csv", ts);
        snprintf(f2, sizeof f2, "kalibrasi_mentah_%s.csv", ts);
        if (FILE *f = fopen(f1, "w"))
        {
            fprintf(f, "massa_kg,berat_N,F_berdiri_per_kaki_N\n%.3f,%.3f,%.3f\n", mass, Wtot, Fst);
            fprintf(f, "kaki,v0_V,noise_langkah1_V,vs_V,noise_langkah2_V,selisih_V,k_per_V,sensitivitas_N_per_V,F_berdiri_N,ambang_ON_V\n");
            for (int i = 0; i < 6; i++)
                fprintf(f, "%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.4f\n", NM[i], v0[i], n0[i], vs[i], ns[i], d[i], k[i], sens[i], Fst, 2.0f / sens[i]);
            fclose(f);
        }
        if (FILE *f = fopen(f2, "w"))
        {
            fprintf(f, "langkah,t_s,L1_V,L2_V,L3_V,R1_V,R2_V,R3_V\n");
            for (const Sample &s : log) { fprintf(f, "%d,%.3f", s.step, s.t); for (int i = 0; i < 6; i++) fprintf(f, ",%.4f", s.v[i]); fprintf(f, "\n"); }
            fclose(f);
        }
        printf("Disimpan: %s (tabel ringkasan) dan %s (semua sampel, langkah 1 = tanpa beban, langkah 2 = berdiri)\n", f1, f2);
 
        if (any_reject)
        {
            printf("\n(angka di bawah TIDAK ditempelkan otomatis karena ada kaki yang DITOLAK -- lihat peringatan di atas)\n");
            printf("static const float foot_v0[6] = {%.3ff, %.3ff, %.3ff, %.3ff, %.3ff, %.3ff};  // JANGAN DIPAKAI, lihat tanda TOLAK di atas\n",
                   v0[0], v0[1], v0[2], v0[3], v0[4], v0[5]);
            printf("static const float foot_k[6]  = {%.3ff, %.3ff, %.3ff, %.3ff, %.3ff, %.3ff};  // JANGAN DIPAKAI, lihat tanda TOLAK di atas\n",
                   k[0], k[1], k[2], k[3], k[4], k[5]);
            return 1;
        }
        printf("\nSemua kaki LULUS. Tempel ke src/foot_calib.h (BUKAN inverse_header.h):\n");
        printf("static const float foot_v0[6] = {%.3ff, %.3ff, %.3ff, %.3ff, %.3ff, %.3ff};\n",
               v0[0], v0[1], v0[2], v0[3], v0[4], v0[5]);
        printf("static const float foot_k[6]  = {%.3ff, %.3ff, %.3ff, %.3ff, %.3ff, %.3ff};\n", k[0], k[1], k[2], k[3], k[4], k[5]);
        return 0;
    }
 
    printf("massa %.2f kg -> %.2f N per kaki saat berdiri rata. Baris 1 = tegangan (V), baris 2 = F perkiraan (N), memakai foot_calib.h\n", mass, Fst);
    printf("     L1      L2      L3      R1      R2      R3\n");
    while (true)
    {
        float v[6];
        int ok = adc.read_all(v);
        printf("V: ");
        for (int i = 0; i < 6; i++) { if (std::isnan(v[i])) printf("  ERR   "); else printf(" %5.3f  ", v[i]); }
        printf(" | F(N): ");
        for (int i = 0; i < 6; i++) { if (std::isnan(v[i])) printf("  ERR  "); else printf(" %5.2f ", Fst * foot_k[i] * std::max(v[i] - foot_v0[i], 0.0f)); }
        printf(" ok=%d/6   \r", ok);
        fflush(stdout);
        usleep(50000);
    }
}
