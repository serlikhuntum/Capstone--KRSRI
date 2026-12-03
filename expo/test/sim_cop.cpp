// Simulasi tanpa ROS/hardware: tare -> acuan berdiri -> F tiap kaki rata, CoP=(0,0); lalu tripod & beban miring.
#include <cstdio>
#include <random>
#include "foot_filter.h"
static const float PX[6]={128.17f,0,-128.17f,128.17f,0,-128.17f}, PY[6]={74,148,74,-74,-148,-74};
static void cop(const FootProcessor&p,float&x,float&y,float&ft,int&n){double s=0,sx=0,sy=0;n=0;for(int i=0;i<6;i++){float f=p.contact[i]?p.F[i]:0;if(f>0)n++;s+=f;sx+=f*PX[i];sy+=f*PY[i];}ft=s;x=s>=2?sx/s:0;y=s>=2?sy/s:0;}
int main(){
  std::mt19937 rng(1); std::normal_distribution<float> nz(0,0.002f);
  // sensor "nyata" (sengaja BEDA dari foot_calib.h): v0 nyata & V saat berdiri rata
  const float v0t[6]={0.100f,0.120f,0.170f,0.120f,0.230f,0.320f};
  const float dst[6]={0.0300f,0.0700f,0.0450f,0.0800f,0.1500f,0.0700f};   // V - v0 saat tiap kaki menahan m*g/6
  FootProcessor p; p.set_calibration(foot_v0,foot_k); p.set_robot_mass(3.1f);
  const float dt=0.02f; bool sw[6]={0,0,0,0,0,0}; float v[6];
  auto run=[&](float sec,const float scale[6],const bool*swing,bool rest){ for(int t=0;t<(int)(sec/dt);t++){ for(int i=0;i<6;i++) v[i]=v0t[i]+nz(rng)+(rest?0:scale[i]*dst[i]); p.update(v,swing,dt);} };
  float one[6]={1,1,1,1,1,1}, zero[6]={0,0,0,0,0,0};
  auto show=[&](const char*tag){float x,y,ft;int n;cop(p,x,y,ft,n);printf("%-34s F=[%5.2f %5.2f %5.2f %5.2f %5.2f %5.2f] n=%d CoP=(%7.2f,%7.2f) mm Ftot=%5.2f\n",tag,p.F[0],p.F[1],p.F[2],p.F[3],p.F[4],p.F[5],n,x,y,ft);};
  int fails=0; auto chk=[&](bool c,const char*m){printf("  %s %s\n",c?"[OK]  ":"[GAGAL]",m); if(!c)fails++;};

  run(1.0f,zero,sw,true);                         show("1. kaki terangkat (sebelum tare)");
  p.request_tare(); run(2.5f,zero,sw,true);       show("2. setelah TARE");
  chk(p.tare_result==1,"tare diterima");
  bool z=true; for(int i=0;i<6;i++) if(p.F[i]!=0.0f) z=false; chk(z,"terangkat -> F = 0.00 PERSIS");
  run(1.0f,one,sw,false);                          show("3. berdiri rata, SEBELUM acuan berdiri");
  p.request_stand_ref(); run(3.5f,one,sw,false);
  double acc[6]={0},ax=0,ay=0; int N=0;                           // rata-rata 2 detik (derau ADC membuat nilai sesaat naik-turun)
  for(int t=0;t<100;t++){ run(0.02f,one,sw,false); float x_,y_,f_;int n_; cop(p,x_,y_,f_,n_); for(int i=0;i<6;i++)acc[i]+=p.F[i]; ax+=x_; ay+=y_; N++; }
  float Favg[6]; for(int i=0;i<6;i++){Favg[i]=acc[i]/N; p.F[i]=Favg[i];}
  show("4. SESUDAH acuan berdiri (rata2 2 dtk)");
  chk(p.stand_result==1,"acuan berdiri diterima");
  float fs=p.f_stand(), mx=0; for(int i=0;i<6;i++) mx=fmaxf(mx,fabsf(Favg[i]-fs));
  chk(mx<0.15f,"keenam kaki sama = m*g/6 (selisih rata-rata < 0.15 N)");
  float x,y,ft;int n; cop(p,x,y,ft,n); chk(fabsf(ax/N)<3&&fabsf(ay/N)<3,"CoP berdiri rata ~ (0,0) (rata-rata < 3 mm)");
  bool ts[6]={1,0,1,0,1,0}; float st[6]={0,1.7f,0,1.7f,0,1.7f};   // swing L1 R1... : L1,L3,R2 ayun; L2,R1,R3 menopang
  run(1.0f,st,ts,false);                           show("5. tripod: L1 L3 R2 ayun");
  chk(p.F[0]==0&&p.F[2]==0&&p.F[4]==0,"kaki ayun F = 0.00 persis");
  cop(p,x,y,ft,n); chk(n==3&&ft>fs*5.0f,"3 kaki menopang menanggung beban total");
  float tilt[6]={1.4f,1.4f,1.4f,0.6f,0.6f,0.6f};
  run(1.5f,tilt,sw,false);                         show("6. beban bergeser ke kiri (+y)");
  cop(p,x,y,ft,n); chk(y>20,"CoP bergeser ke sisi kiri (y > 0)");
  printf("\nf_stand = %.2f N | hasil: %s\n",fs,fails?"ADA YANG GAGAL":"SEMUA LULUS"); return fails;
}
