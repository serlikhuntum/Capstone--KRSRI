// g++ -std=c++14 test_foot.cpp -o test_foot
#include <cstdio>
#include <cmath>
#include "ads1115_foot.h"

int main()
{
    FootADC adc;
    if (!adc.open_bus()) {
        printf("Gagal membuka /dev/i2c-1\n");
        return 1;
    }

    // Tempel hasil output dari ./cal_foot ke sini:
    float foot_v0[6] = {0.185f, 0.309f, 0.156f, 0.155f, 0.492f, 0.312f};
    float foot_k[6]  = {8.132f, 4.188f, 11.606f, 5.746f, 13.998f, 13.012f};
 // ganti dengan hasil cal_foot
    const float FORCE_TH   = 0.20f; // sesuaikan dengan saran BAL_FORCE_TH dari cal_foot

    printf("indeks:    0=L1       1=L2       2=L3       3=R1       4=R2       5=R3\n");
    while (true)
    {
        float v[6];
        int ok = adc.read_all(v);
        printf("\r");
        for (int i = 0; i < 6; i++) {
            if (std::isnan(v[i])) {
                printf("   ERR    ");
            } else {
                float f_norm = (v[i] - foot_v0[i]) * foot_k[i];
                if (f_norm < 0.0f) f_norm = 0.0f;
                int napak = (f_norm >= FORCE_TH) ? 1 : 0;
                printf(" %4.2f(%d)  ", f_norm, napak);
            }
        }
        printf(" ok=%d/6   ", ok);
        fflush(stdout);
        usleep(50000);
    }
}