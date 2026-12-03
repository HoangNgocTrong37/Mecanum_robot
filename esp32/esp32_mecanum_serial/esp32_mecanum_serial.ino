// =============================================================================
// Firmware ESP32 điều khiển 4 động cơ xe mecanum qua USB Serial – PHIÊN BẢN 2
// =============================================================================
// Phần cứng : ESP32-WROOM-32 DevKit, hai driver TB6612FNG, 4 động cơ DC.
// Core      : Arduino-ESP32 3.x (bắt buộc: API LEDC theo chân và esp_task_wdt
//             kiểu ESP-IDF 5).
// Điều khiển: VÒNG HỞ, không encoder. Jetson (mecanum_bridge.py) gửi PWM mong
//             muốn cho 4 bánh, firmware làm mượt và bù sai lệch rồi xuất driver.
//
// SO VỚI BẢN 1 (commit dfdffc7), bản này thêm/sửa:
//   1. ĐỔI CHÂN TRÁI <-> PHẢI. Bản 1 đấu nhầm hai bên: kênh ghi "FL" thực ra
//      nối bánh trước-phải, "RL" nối bánh sau-phải (và ngược lại). Hệ quả là
//      lệnh tiến/lùi vẫn đúng nhưng lệnh đi ngang và lệnh xoay bị ngược dấu,
//      nên phía Jetson phải đặt MANUAL_LATERAL_SIGN = MANUAL_ROTATION_SIGN = -1.
//      Bản này sửa tận gốc trong bảng chân, nên phía Jetson PHẢI đặt lại hai
//      hệ số đó về +1 (nếu không sẽ bị đảo dấu hai lần).
//   2. WATCHDOG PHẦN CỨNG (TWDT 500 ms): loop() bị treo quá 500 ms thì ESP32
//      tự khởi động lại; khi khởi động STBY = LOW nên xe dừng, và bridge nhận
//      READY giữa chừng sẽ chốt dừng.
//   3. RAMP ĐỒNG BỘ: lệnh PWM không nhảy bậc mà đổi với tốc độ tối đa
//      RAMP_PWM_PER_S. Cả 4 bánh cùng đi theo một tỉ lệ nên hướng chuyển động
//      không bị méo trong lúc tăng/giảm tốc. Ramp đi qua 0 khi đảo chiều nên
//      thay thế cơ chế chặn đảo chiều 500 ms của bản 1 (cơ chế đó làm sai tỉ
//      lệ giữa các bánh).
//   4. GAIN TỪNG BÁNH: bù sai khác giữa 4 động cơ, đo bằng video ở PWM 80,
//      không tải (02/12/2026). Lấy bánh chậm nhất làm chuẩn GAIN = 1.
//   5. SỬA LỖI TRÀN millis(): bản 1 không xóa cờ lệnh hợp lệ khi timeout, nên
//      sau 2^32 ms (~49,7 ngày) lệnh cũ có thể được áp dụng lại. Bản này xóa
//      lệnh ngay khi timeout.
//   6. Không bật/tắt STBY mỗi lần cập nhật nữa (ramp cập nhật mỗi 2 ms). STBY
//      chỉ LOW khi cả 4 bánh đều bằng 0.
//
// Thứ tự bánh dùng ở mọi nơi: FL FR RL RR
//   FL = trước-trái, FR = trước-phải, RL = sau-trái, RR = sau-phải.
//
// GIAO THỨC: GIỮ NGUYÊN bản 1, mecanum_bridge.py không cần sửa.
//   Jetson → ESP32:
//     P,seq,FL,FR,RL,RR   seq: 0..1000000000; mỗi PWM: -160..160.
//     ?                   Hỏi định danh. Không làm mới watchdog lệnh.
//   ESP32 → Jetson:
//     READY,MECANUM_PWM_V1                   Khi khởi động và khi nhận '?'.
//     INFO,FW_V2,GAIN,g1,g2,g3,g4            Một lần khi khởi động (phần nghìn).
//     T,ms,seq,FL,FR,RL,RR,timedOut          Mỗi 50 ms. FL..RR là lệnh SAU RAMP,
//                                            TRƯỚC GAIN (cùng thang với lệnh P).
//     ERROR,PWM_INIT                         Khởi tạo PWM thất bại.
// =============================================================================

#include <Arduino.h>
#include <esp_arduino_version.h>

#if ESP_ARDUINO_VERSION_MAJOR != 3
#error "Select Arduino-ESP32 core 3.x for this firmware"
#endif

#include <esp_task_wdt.h>
#include <stdlib.h>
#include <stdio.h>
#include <errno.h>

// -----------------------------------------------------------------------------
// CẤU HÌNH PHẦN CỨNG
// -----------------------------------------------------------------------------
// Bảng chân theo VỊ TRÍ THỰC của bánh, thứ tự FL FR RL RR.
// Cột "kênh bản 1" để đối chiếu với README cũ và các video đo tốc độ
// (video được đặt tên theo kênh bản 1 vì calibrate_pwm.py chọn bánh theo kênh).
//
//   Vị trí | IN1 | IN2 | PWM | Kênh bản 1 | Tốc độ đo @PWM 80 | GAIN
//   FL     |  21 |  22 |  26 |    FR      |   89,6 vòng/phút  | 1,000
//   FR     |  18 |  19 |  25 |    FL      |   96,0 vòng/phút  | 0,933
//   RL     |  13 |  14 |  27 |    RR      |   93,3 vòng/phút  | 0,960
//   RR     |  16 |  17 |  23 |    RL      |   91,0 vòng/phút  | 0,985
constexpr uint8_t IN1[4]={21,18,13,16};
constexpr uint8_t IN2[4]={22,19,14,17};
constexpr uint8_t PWM[4]={26,25,27,23};

// STBY chung cho hai TB6612. Nên có điện trở kéo xuống 10 kΩ ra GND để driver
// tắt trong lúc ESP32 khởi động lại (chân chưa được cấu hình).
constexpr uint8_t STBY=4;

// Dấu lắp đặt từng bánh. Sau khi đổi chân, lệnh tiến (+,+,+,+) vẫn làm cả 4
// bánh quay về phía trước, nên giữ nguyên 1. Đổi thành -1 nếu một bánh quay lùi.
constexpr int MOTOR_SIGN[4]={1,1,1,1};

// GAIN từng bánh theo phần nghìn (1000 = 1,000). Tính bằng
// GAIN_i = tốc độ bánh chậm nhất / tốc độ bánh i, cùng PWM 80, không tải.
// Mọi GAIN ≤ 1 nên PWM sau GAIN không bao giờ vượt MAX_PWM.
constexpr int GAIN_PERMILLE[4]={1000,933,960,985};

constexpr int MAX_PWM=160;            // giới hạn |PWM| (thang 8 bit 0..255)

// Ramp: tốc độ thay đổi lệnh tối đa (PWM/giây), áp cho bánh thay đổi nhiều nhất;
// các bánh khác thay đổi theo cùng tỉ lệ. 500 PWM/s: 0 → 160 mất 0,32 s,
// đảo chiều 160 → -160 mất 0,64 s.
constexpr float RAMP_PWM_PER_S=500.0f;

// Mốc thời gian (ms).
constexpr uint32_t TIMEOUT_MS=300;    // không có lệnh P hợp lệ → lệnh đích = 0
constexpr uint32_t FEEDBACK_MS=50;    // chu kỳ gửi T
constexpr uint32_t CONTROL_US=2000;   // chu kỳ điều khiển 2 ms
constexpr uint32_t WDT_MS=500;        // watchdog phần cứng

// -----------------------------------------------------------------------------
// BIẾN TRẠNG THÁI
// -----------------------------------------------------------------------------
int   target[4]={};      // lệnh đã lưu từ gói P hợp lệ gần nhất
float ramped[4]={};      // lệnh sau ramp (số thực để ramp mịn)
int   reported[4]={};    // ramped đã làm tròn, gửi trong T
int   outPwm[4]={};      // PWM có dấu thực sự xuất ra driver (sau GAIN, dấu lắp)
bool  outInit=false;     // đã ghi chân lần đầu chưa

uint32_t lastCommand=0, lastFeedback=0, lastControlUs=0;
long lastSeq=-1;
bool validCommand=false, pwmReady=false;
bool timedOut=true;

char rx[96]; size_t rxLen=0; bool discard=false;

// -----------------------------------------------------------------------------
// HÀM TIỆN ÍCH
// -----------------------------------------------------------------------------
// Hủy lệnh: lệnh đích về 0, bánh giảm tốc theo ramp rồi dừng.
void invalidate() { validCommand=false; for(int i=0;i<4;++i) target[i]=0; }

void identity() { Serial.println("READY,MECANUM_PWM_V1"); }

// Đọc số nguyên có dấu, phải kết thúc đúng bằng terminator (xem bản 1).
bool integerField(const char*& p,long& value,char terminator) {
  if(!(*p=='-' || (*p>='0' && *p<='9'))) return false;
  char* end=nullptr; errno=0; value=strtol(p,&end,10);
  if(errno==ERANGE || end==p || *end!=terminator) return false;
  p=end+(terminator!=0); return true;
}

// -----------------------------------------------------------------------------
// PHÂN TÍCH MỘT DÒNG LỆNH (giống bản 1)
// -----------------------------------------------------------------------------
void parse(const char* line) {
  if(line[0]=='?' && line[1]==0) { identity(); return; }
  if(line[0]!='P' || line[1]!=',') { invalidate(); return; }
  const char* p=line+2; long seq,v[4];
  if(!integerField(p,seq,',') || seq<0 || seq>1000000000L) { invalidate(); return; }
  for(int i=0;i<4;++i) {
    if(!integerField(p,v[i],i==3 ? 0 : ',') || v[i]<-MAX_PWM || v[i]>MAX_PWM) {
      invalidate(); return;
    }
  }
  for(int i=0;i<4;++i) target[i]=int(v[i]);
  lastSeq=seq; lastCommand=millis(); validCommand=true;
}

// -----------------------------------------------------------------------------
// RAMP ĐỒNG BỘ
// -----------------------------------------------------------------------------
// Đưa ramped[] tiến về goal[] với bước tối đa maxStep cho bánh lệch nhiều nhất.
// Mọi bánh dùng chung một hệ số k = maxStep / độ lệch lớn nhất, nên véc-tơ lệnh
// đi thẳng từ trạng thái cũ tới trạng thái mới: tỉ lệ giữa các bánh, tức hướng
// chuyển động của xe, được giữ trong suốt quá trình tăng/giảm tốc.
void rampTo(const int goal[4], float maxStep) {
  float maxDiff=0;
  for(int i=0;i<4;++i) { float d=fabsf(goal[i]-ramped[i]); if(d>maxDiff) maxDiff=d; }
  if(maxDiff<=maxStep) { for(int i=0;i<4;++i) ramped[i]=float(goal[i]); return; }
  float k=maxStep/maxDiff;
  for(int i=0;i<4;++i) ramped[i]+=k*(goal[i]-ramped[i]);
}

// -----------------------------------------------------------------------------
// XUẤT RA DRIVER
// -----------------------------------------------------------------------------
// Từ ramped[]: nhân GAIN, kẹp |PWM| ≤ MAX_PWM, áp dấu lắp đặt, ghi chân.
// Chỉ ghi các bánh có giá trị thay đổi.
void writeMotors() {
  bool any=false;
  for(int i=0;i<4;++i) {
    long v=lroundf(ramped[i]*GAIN_PERMILLE[i]/1000.0f);
    if(v>MAX_PWM) v=MAX_PWM; else if(v<-MAX_PWM) v=-MAX_PWM;
    int c=int(v)*MOTOR_SIGN[i];
    any |= c!=0;
    if(outInit && c==outPwm[i]) continue;
    // Bảng chân lý TB6612: c>0 → IN1=H, IN2=L; c<0 → IN1=L, IN2=H;
    // c=0 → IN1=IN2=L và PWM=H: trạng thái OFF trở kháng cao, bánh thả trôi.
    // Ramp luôn đi qua 0 khi đảo chiều nên không có bước nhảy IN1/IN2 khi
    // bánh đang chạy nhanh.
    digitalWrite(IN1[i],c>0 ? HIGH:LOW);
    digitalWrite(IN2[i],c<0 ? HIGH:LOW);
    ledcWrite(PWM[i],c ? abs(c):255);
    outPwm[i]=c;
  }
  outInit=true;
  digitalWrite(STBY,any ? HIGH:LOW);
}

// -----------------------------------------------------------------------------
// KHỞI TẠO
// -----------------------------------------------------------------------------
void setup() {
  pinMode(STBY,OUTPUT); digitalWrite(STBY,LOW);   // tắt driver trước tiên
  Serial.begin(115200);

  bool failed=false;
  for(int i=0;i<4;++i) {
    pinMode(IN1[i],OUTPUT); pinMode(IN2[i],OUTPUT);
    digitalWrite(IN1[i],LOW); digitalWrite(IN2[i],LOW);
    if(!ledcAttach(PWM[i],20000,8)) { failed=true; break; }   // 20 kHz, 8 bit
    ledcWrite(PWM[i],255);
  }
  if(failed) { Serial.println("ERROR,PWM_INIT"); return; }   // STBY vẫn LOW

  // Watchdog phần cứng: core 3.x thường đã khởi tạo TWDT, nên thử cấu hình
  // lại trước; nếu chưa có thì khởi tạo mới. Sau đó đăng ký task loop().
  esp_task_wdt_config_t wdt={ .timeout_ms=WDT_MS, .idle_core_mask=0, .trigger_panic=true };
  if(esp_task_wdt_reconfigure(&wdt)!=ESP_OK) esp_task_wdt_init(&wdt);
  esp_task_wdt_add(NULL);

  pwmReady=true;
  lastControlUs=micros();
  identity();
  char info[64];
  snprintf(info,sizeof(info),"INFO,FW_V2,GAIN,%d,%d,%d,%d",
           GAIN_PERMILLE[0],GAIN_PERMILLE[1],GAIN_PERMILLE[2],GAIN_PERMILLE[3]);
  Serial.println(info);
}

// -----------------------------------------------------------------------------
// VÒNG LẶP CHÍNH
// -----------------------------------------------------------------------------
void loop() {
  if(!pwmReady) return;
  esp_task_wdt_reset();                              // 1) báo watchdog còn sống

  // 2) ĐỌC SERIAL: tối đa 64 byte mỗi vòng.
  for(int n=0;n<64 && Serial.available();++n) {
    char c=Serial.read();
    if(c=='\r') continue;
    if(c=='\n') {
      if(!discard && rxLen) { rx[rxLen]=0; parse(rx); }
      rxLen=0; discard=false;
    } else if(!discard) {
      if(c<32 || c>126 || rxLen>=sizeof(rx)-1) { discard=true; rxLen=0; invalidate(); }
      else rx[rxLen++]=c;
    }
  }

  // 3) WATCHDOG LỆNH: quá TIMEOUT_MS không có lệnh hợp lệ → xóa lệnh.
  //    Xóa validCommand ở đây chính là phần sửa lỗi tràn millis().
  uint32_t now=millis();
  if(validCommand && uint32_t(now-lastCommand)>=TIMEOUT_MS) invalidate();
  timedOut=!validCommand;

  // 4) CHU KỲ ĐIỀU KHIỂN 2 ms: ramp đồng bộ → GAIN → ghi chân.
  uint32_t us=micros(), dtUs=us-lastControlUs;
  if(dtUs>=CONTROL_US) {
    lastControlUs=us;
    if(dtUs>20000) dtUs=20000;                       // chặn bước quá lớn sau khi bị trễ
    static const int zero[4]={0,0,0,0};
    rampTo(timedOut ? zero : target, RAMP_PWM_PER_S*dtUs*1e-6f);
    for(int i=0;i<4;++i) reported[i]=int(lroundf(ramped[i]));
    writeMotors();
  }

  // 5) PHẢN HỒI mỗi FEEDBACK_MS (không chặn nếu bộ đệm truyền đầy).
  if(uint32_t(now-lastFeedback)>=FEEDBACK_MS) {
    lastFeedback=now; char out[128];
    int n=snprintf(out,sizeof(out),"T,%lu,%ld,%d,%d,%d,%d,%d\n",
      (unsigned long)now,lastSeq,reported[0],reported[1],reported[2],reported[3],int(timedOut));
    if(n>0 && n<int(sizeof(out)) && Serial.availableForWrite()>=n)
      Serial.write((const uint8_t*)out,n);
  }
}
