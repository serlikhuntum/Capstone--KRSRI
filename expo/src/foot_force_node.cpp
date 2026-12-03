// g++ -std=c++14 foot_force_node.cpp -o foot_force_node
#include <cstdio>
#include <cmath>
#include "ads1115_foot.h"
static double rata(FootADC &adc, int i, int N)
{
    double s = 0; int n = 0;
    for (int k = 0; k < N; k++) { float v[6]; adc.read_all(v); if (!std::isnan(v[i])) { s += v[i]; n++; } }
    return n ? s / n : NAN;
}
int main()
{
    FootADC adc; if (!adc.open_bus()) { printf("gagal buka i2c\n"); return 1; }
    const char *nm[6] = {"L1","L2","L3","R1","R2","R3"};
    double W; printf("Berat robot (gram): "); scanf("%lf", &W); getchar();
    double m1 = W / 6.0, m2 = W / 3.0, v0[6], k[6];
    for (int i = 0; i < 6; i++) {
        printf("\n[%s] telapak menggantung (bebas), Enter\n", nm[i]); getchar();
        v0[i] = rata(adc, i, 120);
        printf("[%s] tekan telapak di timbangan sampai %.0f g, tahan, Enter\n", nm[i], m1); getchar();
        double v1 = rata(adc, i, 120);
        printf("[%s] tekan sampai %.0f g, tahan, Enter\n", nm[i], m2); getchar();
        double v2 = rata(adc, i, 120);
        k[i] = 1.0 / (v1 - v0[i]);
        printf("%s  V0=%.3f  V(W/6)=%.3f  V(W/3)=%.3f  rasio ΔV2/ΔV1=%.2f (ideal 2.0)  k=%.3f\n",
               nm[i], v0[i], v1, v2, (v2 - v0[i]) / (v1 - v0[i]), k[i]);
    }
    printf("\nfloat foot_v0[6] = {"); for (int i = 0; i < 6; i++) printf("%.3ff%s", v0[i], i < 5 ? ", " : "};\n");
    printf("float foot_k[6]  = {");  for (int i = 0; i < 6; i++) printf("%.3ff%s", k[i],  i < 5 ? ", " : "};\n");
}