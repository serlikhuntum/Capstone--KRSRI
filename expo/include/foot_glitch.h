#ifndef FOOT_GLITCH_H_
#define FOOT_GLITCH_H_
// Penyaring "nilai tersasar antar-kanal" untuk 6 sensor tekanan.
//
// Temuan dari kalibrasi_mentah_*.csv: tiap beberapa siklus, SATU kanal tiba-tiba membaca persis nilai kanal LAIN
// (mis. R1 0.03 V -> 0.4214 V = nilai R2; R3 0.2229 V -> 0.1436 V = nilai L1; L1 0.14 V -> 0.2208 V = nilai R3),
// bertahan 1-3 siklus lalu kembali. Median-3 tidak membuangnya (lonjakannya bisa 3 siklus berturut-turut), dan
// lonjakan sebesar itu (0.1-0.4 V) jauh lebih besar dari sinyal berdiri sungguhan (0.03-0.1 V) -> memicu "tumpu" palsu
// atau membuat tare ditolak.
//
// Aturan: bila sebuah kanal melompat > FOOT_GLITCH_JUMP dari nilai terakhirnya YANG DITERIMA, dan nilai barunya sama
// (selisih < FOOT_GLITCH_MATCH) dengan nilai kanal lain, itu dianggap tersasar -> tahan nilai lama.
// Maksimal FOOT_GLITCH_MAXHOLD siklus berturut-turut, sesudah itu nilai baru diterima (supaya tidak "macet").
#include <cmath>

#define FOOT_GLITCH_JUMP     0.04f   // V
#define FOOT_GLITCH_MATCH    0.003f  // V
#define FOOT_GLITCH_MAXHOLD  4       // siklus

class FootGlitchGuard
{
public:
    FootGlitchGuard() { reset(); }
    void reset() { for (int i = 0; i < 6; i++) { init_[i] = false; hold_[i] = 0; acc_[i] = 0.0f; } glitches_ = 0; }
    long count() const { return glitches_; }

    // x[6] = tegangan mentah satu siklus (NaN boleh). Diubah di tempat.
    void filter(float x[6])
    {
        float raw[6];
        for (int i = 0; i < 6; i++) raw[i] = x[i];
        for (int i = 0; i < 6; i++)
        {
            if (std::isnan(raw[i])) { init_[i] = false; continue; }
            if (!init_[i]) { acc_[i] = raw[i]; init_[i] = true; hold_[i] = 0; x[i] = raw[i]; continue; }

            bool stale = false;
            if (std::fabs(raw[i] - acc_[i]) > FOOT_GLITCH_JUMP)
            {
                for (int j = 0; j < 6 && !stale; j++)
                {
                    if (j == i) continue;
                    if (!std::isnan(raw[j]) && std::fabs(raw[i] - raw[j]) < FOOT_GLITCH_MATCH) stale = true;   // = nilai kanal j sekarang
                    if (init_[j] && std::fabs(raw[i] - acc_[j]) < FOOT_GLITCH_MATCH)           stale = true;   // = nilai kanal j terakhir
                }
            }
            if (stale && hold_[i] < FOOT_GLITCH_MAXHOLD) { hold_[i]++; glitches_++; x[i] = acc_[i]; }
            else { hold_[i] = 0; acc_[i] = raw[i]; x[i] = raw[i]; }
        }
    }

private:
    bool  init_[6];
    int   hold_[6];
    float acc_[6];
    long  glitches_;
};

#endif
