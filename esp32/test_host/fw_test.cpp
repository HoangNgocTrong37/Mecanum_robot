#include "Arduino.h"
#include "esp_task_wdt.h"
uint32_t g_ms=0, g_us=0; int g_pin[64]; int g_pwm[64]; bool g_ledc_ok=true; FakeSerial Serial;
int g_wdt_reset=0,g_wdt_added=0,g_wdt_timeout=0;
#include "../esp32_mecanum_serial/esp32_mecanum_serial.ino"
static int fails=0, passes=0;
#define CHECK(name,cond) do{ if(cond){passes++;printf("PASS  %s\n",name);} else {fails++;printf("FAIL  %s\n",name);} }while(0)
static int seqn=100;
// chay t ms, moi 2 ms mot vong loop; neu cmd!=nullptr thi gui lai lenh moi 50 ms
static void run(int ms,const int*cmd=nullptr){
  for(int k=0;k<ms;k+=2){ g_ms+=2; g_us+=2000;
    if(cmd && (k%50)==0){ char b[64]; snprintf(b,64,"P,%d,%d,%d,%d,%d\n",seqn++,cmd[0],cmd[1],cmd[2],cmd[3]); Serial.feed(b);} loop(); } }
static int sgn(int pin_in1,int pin_in2){ return g_pin[pin_in1]==HIGH?1:(g_pin[pin_in2]==HIGH?-1:0); }
static int phys(int i){ return sgn(IN1[i],IN2[i])*(g_pin[IN1[i]]==HIGH||g_pin[IN2[i]]==HIGH ? g_pwm[PWM[i]]:0); }
int main(){
  for(int i=0;i<64;i++){g_pin[i]=-1;g_pwm[i]=-1;}
  g_ms=1000; g_us=1000000; setup();
  CHECK("V1 khoi dong: STBY thap, READY + INFO GAIN", g_pin[STBY]==LOW && Serial.out.find("READY,MECANUM_PWM_V1")!=std::string::npos && Serial.out.find("INFO,FW_V2,GAIN,1000,933,960,985")!=std::string::npos);
  CHECK("V2 watchdog 500 ms da dang ky", g_wdt_added==1 && g_wdt_timeout==500);
  CHECK("V3 bang chan da doi trai-phai (FL dung chan 21/22/26)", IN1[0]==21&&IN2[0]==22&&PWM[0]==26 && IN1[1]==18 && PWM[2]==27 && PWM[3]==23);
  run(20);
  CHECK("V4 chua co lenh: ra 0, STBY thap, T co timedOut=1", phys(0)==0&&g_pin[STBY]==LOW && Serial.out.find(",0,0,0,0,1\n")!=std::string::npos);
  int fwd[4]={160,160,160,160}; Serial.out.clear();
  run(100,fwd);
  float r100=ramped[0];
  CHECK("V5 ramp: sau 100 ms chi ~50 PWM (500 PWM/s)", r100>44 && r100<56);
  run(300,fwd);
  CHECK("V6 sau 400 ms dat 160 tren thang lenh", reported[0]==160&&reported[3]==160);
  CHECK("V7 GAIN: FL=160, FR=149, RL=154, RR=158", phys(0)==160&&phys(1)==149&&phys(2)==154&&phys(3)==158);
  CHECK("V8 STBY cao khi chay, wdt duoc reset moi vong", g_pin[STBY]==HIGH && g_wdt_reset>200);
  // dong bo: chuyen tu tien sang ngang trai (-,+,+,-), kiem tra mot nua chang
  int left[4]={-160,160,160,-160};
  run(320,left);
  CHECK("V9 ramp dong bo khi doi huong: FL va RR cung dung o ~0, FR/RL giu 160", fabsf(ramped[0])<6&&fabsf(ramped[3])<6&&reported[1]==160&&reported[2]==160);
  CHECK("V10 banh di qua 0: PWM xuat cua FL bang 0 (tha troi), chua dao chieu", phys(0)==0);
  run(340,left);
  CHECK("V11 dat ngang trai", reported[0]==-160&&reported[1]==160&&reported[2]==160&&reported[3]==-160 && phys(0)==-160 && phys(3)==-158);
  // ti le giua banh trong qua trinh ramp: lenh (80,40,40,80) tu 0
  run(800); int mix[4]={80,40,-40,-80};
  run(60,mix);
  CHECK("V12 ti le 2:1 duoc giu trong luc tang toc", fabsf(ramped[0]-2*ramped[1])<0.5f && fabsf(ramped[3]+ramped[0])<0.5f && ramped[0]>20 && ramped[0]<40);
  // timeout: ngung gui lenh
  run(300,mix);
  run(240);
  CHECK("V13 290 ms khong lenh: van chay", reported[0]==80);
  run(12);
  CHECK("V14 >=300 ms: timedOut=1, bat dau giam toc", timedOut && validCommand==false);
  run(200);
  CHECK("V15 giam ve 0 trong <=160 ms (80/500), STBY thap", reported[0]==0&&phys(0)==0&&g_pin[STBY]==LOW);
  // goi sai: huy va giam toc
  run(400,fwd); Serial.feed("X,1\n"); run(2);
  CHECK("V16 goi sai dinh dang: lenh dich ve 0", target[0]==0 && !validCommand);
  run(400);
  CHECK("V17 sau goi sai: dung han", phys(0)==0&&g_pin[STBY]==LOW);
  Serial.feed("P,1,161,0,0,0\n"); run(10);
  CHECK("V18 PWM vuot 160 bi tu choi", reported[0]==0&&!validCommand);
  // loi tran millis(): lenh cu khong duoc ap dung lai
  run(200,mix); uint32_t t0=lastCommand; run(400);
  g_ms=t0+100; g_us+=2000; loop(); run(10);
  CHECK("V19 sau tran 2^32 ms lenh cu KHONG duoc ap dung lai (da sua)", target[0]==0 && reported[0]==0);
  // handshake bridge: gui ? va P,0,0,0,0,0 -> T co seq va 0,0,0,0,0
  Serial.out.clear(); Serial.feed("?\nP,7,0,0,0,0\n"); run(60);
  CHECK("V20 tuong thich bridge: READY va T,..,7,0,0,0,0,0", Serial.out.find("READY,MECANUM_PWM_V1")!=std::string::npos && Serial.out.find(",7,0,0,0,0,0\n")!=std::string::npos);
  printf("\nTong: %d dat, %d khong dat\n", passes, fails);
  return fails?1:0;
}
