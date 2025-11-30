#include "stmpu6050.h"
#include <Servo.h>

// =================================================================
// ===== KHAI BÁO PHẦN CỨNG & BIẾN TOÀN CỤC =========================
// =================================================================

// --- Khai báo đối tượng ---
Servo sensorServo;
SMPU6050 mpu6050;

// --- Định nghĩa chân kết nối (Hardware Pins) ---
#define ENABLE_PIN 8 //D8                 //PORTB 0
#define STEP_3_PIN 7 //D7                 //PORTD 7
#define STEP_2_PIN 6 //D6                 //PORTD 6
#define STEP_1_PIN 5 //D5                 //PORTD 5
#define DIR_3_PIN  4 //D4                 //PORTD 4
#define DIR_2_PIN  3 //D3                 //PORTD 3
#define DIR_1_PIN  2 //D2                 //PORTD 2
#define MS3_PIN    9 //D9                 //PORTB 1 //các chân MS3 cua 2 MOtor1 và MS3 Motor2 nối chung
#define MS2_PIN    10 //D10                //PORTB 2 //các chân MS2 cua 2 MOtor1 và MS2 Motor2 nối chung
#define MS1_PIN    11  //D11                //PORTB 3 //các chân MS1 cua 2 MOtor1 và MS1 Motor2 nối chung
#define TRIG_PIN   12 // vào
#define ECHO_PIN   13 // ra
#define SERVO_PIN  A0

// --- Hằng số Servo ---
const int SERVO_MOVE_INTERVAL = 5;

// --- Hằng số an toàn ---
const float GOC_NGUY_HIEM = 3.0; // Vượt quá góc này, robot sẽ phanh
const float GOC_NGA = 50.0;      // Vượt quá góc này, robot sẽ tự ngắt
const float GIA_TOC_MOT_BUOC = 0.35; // Lượng Vgo tăng trong mỗi bước
const int KHOANG_THOI_GIAN_TANG_TOC = 500; // Cứ 500ms thì tăng tốc 1 lần

// =================================================================
// ===== BIẾN CHO MÁY TRẠNG THÁI & CẢM BIẾN =========================
// =================================================================

// --- Máy trạng thái né vật cản ---
enum ObstacleState {
  NO_OBS,
  OBS_DETECTED,
  SCANNING_LEFT,
  SCANNING_RIGHT,
  DECIDING,
  TURNING_LEFT,
  TURNING_RIGHT,
  DUNG,
  LUI,
  WAIT,
  WAIT_LUI,
  WAIT_THANG,
  POST_TURN_FORWARD,
  TANG_TOC,
  STABILIZE,
  PHANH_AN_TOAN,
  ROBOT_NGA 
};
ObstacleState obsState = NO_OBS;

// --- Các biến trạng thái & thời gian ---
unsigned long lastObstacleCheck = 0;
unsigned long actionStartTime = 0;
unsigned long khoiDongThoiGian = 0;
unsigned long thoiGianThoatOnDinh = 0;
unsigned long delayphanh = 0;

// --- Biến cho Servo (Non-blocking) ---
int servoCurrentPos = 90;
int servoTargetPos = 90;
unsigned long lastServoMoveTime = 0;

// --- Biến lưu khoảng cách ---
int frontDist = 0, leftDist = 0, rightDist = 0;


// =================================================================
// ===== BIẾN CHO PID & ĐỘNG CƠ ====================================
// =================================================================

volatile int Count_timer1, Count_timer2, Count_timer3; //đếm các lần TIMER xuất hiện trong chu kỳ xung STEP
volatile int32_t Step1, Step2, Step3; // tương tự đếm xung trong encoder
int8_t Dir_M1, Dir_M2, Dir_M3; // khai báo chiều 
int16_t Count_TOP1, Count_BOT1, Count_TOP2, Count_BOT2, Count_TOP3, Count_BOT3; //vị trí cuối của phần cao và cuối phần thấp trong 1 chu kỳ xung STEP

// --- Biến PID ---
float Input_L, Input_R, I_L, I_R, Input_lastL, Input_lastR, Output_L, Output_R;
float Kp = 22, Ki = 7, Kd = 1;
float Offset = -1.5;

// --- Biến điều khiển tốc độ ---
float Vgo = 0;
float Vgo_L = 0, Vgo_R = 0;

// --- Biến Motor ---
float M_L, M_R, Motor_L, Motor_R; 
float nghien = 0.1;
unsigned long loop_timer;


// =================================================================
// ===== CÁC HÀM KHỞI TẠO & ĐIỀU KHIỂN CƠ BẢN =======================
// =================================================================

void pin_INI() {
  pinMode(ENABLE_PIN, OUTPUT);
  pinMode(STEP_1_PIN, OUTPUT);
  pinMode(STEP_2_PIN, OUTPUT);
  pinMode(STEP_3_PIN, OUTPUT);
  pinMode(DIR_1_PIN, OUTPUT);
  pinMode(DIR_2_PIN, OUTPUT);
  pinMode(DIR_3_PIN, OUTPUT);
  pinMode(MS1_PIN, OUTPUT);
  pinMode(MS2_PIN, OUTPUT);
  pinMode(MS3_PIN, OUTPUT);
  digitalWrite(ENABLE_PIN, LOW);
  digitalWrite(MS1_PIN, HIGH);
  digitalWrite(MS2_PIN, HIGH);
  digitalWrite(MS3_PIN, HIGH);
}

int getDistance() {
  long duration;
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  duration = pulseIn(ECHO_PIN, HIGH, 5000);
  int distance = duration * 0.034 / 2;
  return (distance == 0) ? 400 : distance;
}

void timer_INI() {
    /*fo=16.000.000/8=2.000.000 Hz
    To=1/fo=1/2.000.000 s=0.5us
    timer=40*0.5=20us */
 TCCR2A = 0;               //Make sure that the TCCR2A register is set to zero
  TCCR2B = 0;               //Make sure that the TCCR2A register is set to zero
  TCCR2B |= (1 << CS21);    //Set the CS21 bit in the TCCRB register to set the prescaler to 8
  OCR2A = 39;               //The compare register is set to 39 => 20us / (1s / (16.000.000Hz / 8)) - 1
  TCCR2A |= (1 << WGM21);   //Set counter 2 to CTC (clear timer on compare) mode Chế độ CTC bộ đếm được xóa về 0 khi giá trị bộ đếm (TCNT0) khớp với OCR0A
  TIMSK2 |= (1 << OCIE2A);  //Set the interupt enable bit OCIE2A in the TIMSK2 register
}

ISR(TIMER2_COMPA_vect) {
  if (Dir_M1 != 0) {  //khi đếm thì mới ngắt 
    Count_timer1++; // mỗi dòng ngắt tăng 1 số đếm lên 
    if (Count_timer1 <= Count_TOP1) PORTD |= 0b00100000; //nếu là nhịp nằm trong phần cao trong xung STEP 
    else PORTD &= 0b11011111; //nếu là nhịp nằm trong phần thấp của xung STEP
    if (Count_timer1 > Count_BOT1) {
      Count_timer1 = 0; //nếu là nhịp cuối của 1 xung STEP
      if (Dir_M1 > 0) Step1++; else Step1--;
    }
  }
  if (Dir_M2 != 0) {
    Count_timer2++;
    if (Count_timer2 <= Count_TOP2) PORTD |= 0b01000000;
    else PORTD &= 0b10111111;
    if (Count_timer2 > Count_BOT2) {
      Count_timer2 = 0;
      if (Dir_M2 > 0) Step2++; else Step2--;
    }
  }
  if (Dir_M3 != 0) {
    Count_timer3++;
    if (Count_timer3 <= Count_TOP3) PORTD |= 0b10000000;
    else PORTD &= 0b01111111;
    if (Count_timer3 > Count_BOT3) {
      Count_timer3 = 0;
      if (Dir_M3 > 0) Step3++; else Step3--;
    }
  }
}
//     HÀM TỐC ĐỘ DI CHUYỂN MOTOR1
void Speed_L(int16_t x) {
  if (x < 0) {
    Dir_M1 = -1;
    PORTD &= 0b11111011;
  } else if (x > 0) {
    Dir_M1 = 1;
    PORTD |= 0b00000100;
  } else Dir_M1 = 0;
  Count_BOT1 = abs(x);
  Count_TOP1 = Count_BOT1 / 2;
}
//     HÀM TỐC ĐỘ DI CHUYỂN MOTOR2
void Speed_R(int16_t x) {
  if (x < 0) {
    Dir_M3 = -1;
    PORTD &= 0b11101111;
  } else if (x > 0) {
    Dir_M3 = 1;
    PORTD |= 0b00010000;
  } else Dir_M3 = 0;
  Count_BOT3 = abs(x);
  Count_TOP3 = Count_BOT3 / 2;
}

void updateServoPosition() {
  if (millis() - lastServoMoveTime > 5) { // SERVO_MOVE_INTERVAL
    if (servoCurrentPos < servoTargetPos) {
      servoCurrentPos++;
      sensorServo.write(servoCurrentPos);
    } else if (servoCurrentPos > servoTargetPos) {
      servoCurrentPos--;
      sensorServo.write(servoCurrentPos);
    }
    lastServoMoveTime = millis();
  }
}

// =================================================================
// ===== BỘ NÃO XỬ LÝ TRÁNH VẬT CẢN (STATE MACHINE) =================
// =================================================================
void handleObstacleAvoidance(float currentAngleY) {
  unsigned long currentTime = millis();
  
  if (obsState == ROBOT_NGA) {
    Vgo = 0;
    Vgo_L = 0;
    Vgo_R = 0;
    digitalWrite(ENABLE_PIN, HIGH);
    return;
  }
  
  switch (obsState) {
    case NO_OBS:
      if ((obsState != PHANH_AN_TOAN) &&
          (obsState != STABILIZE) &&
          (obsState != OBS_DETECTED) &&
          (millis() - khoiDongThoiGian > 3500) &&
          (millis() - delayphanh > 1500) && // tránh chồng phanh
          (abs(currentAngleY) > GOC_NGUY_HIEM) &&
          (currentTime - thoiGianThoatOnDinh > 1000)) // Chỉ phanh nếu đã ổn định được hơn 1000ms
      {
          Serial.println("!!! PHANH AN TOAN KICH HOAT !!!");
          Vgo =  -2.5;
          Vgo_L=  0;
          Vgo_R=  0;
          obsState = PHANH_AN_TOAN;
          actionStartTime = currentTime;
      }
      else if (currentTime - lastObstacleCheck > 250) {
          lastObstacleCheck = currentTime;
          frontDist = getDistance();
          if (frontDist > 25) {
              Vgo = 0.95;               
              Vgo_L = 0;
              Vgo_R = 0;
          } else {
              obsState = DUNG;
              actionStartTime = currentTime;
          }
      }
      break;


    case OBS_DETECTED:
      Vgo=     0;
      Vgo_L=  0;
      Vgo_R=  0;
      servoTargetPos = 180;
      obsState = SCANNING_LEFT;
      actionStartTime = millis();
      break;

    case SCANNING_LEFT:
      Vgo= 0;
      if (servoCurrentPos == 180) {
        leftDist = getDistance();
        servoTargetPos = 0;
        obsState = SCANNING_RIGHT;
      }
      break;

    case SCANNING_RIGHT:
      Vgo= -1.5;
      if (servoCurrentPos == 0) {
        rightDist = getDistance();
        servoTargetPos = 90;
        obsState = WAIT;
        actionStartTime = millis();
      }
      break;

    case WAIT:
      if (currentTime - actionStartTime > 1000) {
        obsState = DECIDING;
        actionStartTime = currentTime;
      }
      break;

    case DUNG:
      Vgo = -1.5;
      if (currentTime - actionStartTime > 1200) {
        obsState = WAIT_LUI;
        actionStartTime = currentTime;
      }
      break;

    case WAIT_LUI:
      Vgo = 0;
      if (currentTime - actionStartTime > 1000) {
        obsState = LUI;
        actionStartTime = currentTime;
      }
      break; 

    case LUI:
      Vgo = -2.5;
      Vgo_L = 0;
      Vgo_R = 0;
      if (currentTime - actionStartTime > 1500) {
        obsState = OBS_DETECTED;
        actionStartTime = currentTime;
      }
      break;

    case DECIDING:
      if (leftDist > rightDist) {
        obsState = TURNING_LEFT;
      } else {
        obsState = TURNING_RIGHT;
      }
      actionStartTime = currentTime;
      break;

    case TURNING_LEFT:
      Vgo_R = 0;
      Vgo_L = 0.05;
      if (currentTime - actionStartTime > 2500) {
        obsState = POST_TURN_FORWARD;
        actionStartTime = currentTime;
      }
      break;

    case TURNING_RIGHT:
      Vgo_R = 0.05;
      Vgo_L = 0;
      if (currentTime - actionStartTime > 2500) {
        obsState = POST_TURN_FORWARD;
        actionStartTime = currentTime;
      }
      break;

    case POST_TURN_FORWARD:
      Vgo =   0;
      Vgo_L = 0.05;
      Vgo_R = 0.05;
      if (currentTime - actionStartTime > 300) {
        obsState = STABILIZE;
        actionStartTime = currentTime;
      }
      break;

    case STABILIZE:
      Vgo = 0;
      Vgo_L = 0;
      Vgo_R = 0;
      I_L = 0;
      I_R = 0;
      if (currentTime - actionStartTime > 50) {
        thoiGianThoatOnDinh = currentTime;
        //obsState = TANG_TOC;
        obsState = NO_OBS;
        actionStartTime = currentTime;
      }
      break;

    case PHANH_AN_TOAN:
          Vgo =  -1.5;
          Vgo_L=  0;
          Vgo_R=  0;
      if (currentTime - actionStartTime > 900) { 
        Serial.println("Da phanh xong. ");
        delayphanh = currentTime;
        obsState = WAIT_THANG;
        //obsState = NO_OBS;
        //obsState = TANG_TOC;
        actionStartTime = currentTime;
      }
      break;

      case WAIT_THANG:
      Vgo = 0;
      Vgo_L = 0;
      Vgo_R = 0;
      if (currentTime - actionStartTime > 500) {
        Vgo= 0.3;
        //obsState = NO_OBS;
        obsState = TANG_TOC;
        actionStartTime = currentTime;
      }
      break; 

    case TANG_TOC:
      if (currentTime - actionStartTime > KHOANG_THOI_GIAN_TANG_TOC) {
        Vgo += GIA_TOC_MOT_BUOC;
        actionStartTime = currentTime;
      }
      if (Vgo >= 0.9) 
      {
        Vgo = 0.9;
        obsState = NO_OBS;
      }
      break; 
  }
}

// =================================================================
// ===== HÀM SETUP & LOOP CHÍNH ====================================
// =================================================================

void setup() {
  Serial.begin(9600);
  Serial.println("=== KHOI DONG HE THONG ROBOT TU CAN BANG ===");
  mpu6050.init(0x68);
  pin_INI();
  timer_INI();
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  sensorServo.attach(SERVO_PIN);
  sensorServo.write(servoCurrentPos);
  Serial.println("=> HE THONG SAN SANG!");
  delay(500);
  loop_timer = micros() + 4000;
  khoiDongThoiGian = millis();
}

void loop() {
  updateServoPosition();
  float AngleY = mpu6050.getYAngle();

  static unsigned long timerInGoc = 0;
  if (millis() - timerInGoc > 100) { // Cứ 100ms mới in 1 lần để không làm chậm robot
    Serial.print("Goc hien tai: ");
    Serial.println(AngleY);
    timerInGoc = millis();
  }
  
  if (abs(AngleY) > GOC_NGA && obsState != ROBOT_NGA) {
    Serial.println("!!! ROBOT BI NGA! NGAT HE THONG !!!");
    obsState = ROBOT_NGA;
  }
  
  handleObstacleAvoidance(AngleY);

  // ===== BỘ ĐIỀU KHIỂN PID =====

    //Dùng PID cho MOTOR_L
  Input_L = AngleY + Offset - Vgo - Vgo_L; //Vgo<0  chạy lui,Vgo >0 chạy tới
  I_L += Input_L * Ki; // tích phần 
  I_L = constrain(I_L, -400, 400);

  Output_L = Kp * Input_L + I_L + Kd * (Input_L - Input_lastL);
  Input_lastL = Input_L; //Lưu làm độ lệch trước cho vòng loop sau

  //Khống chế OUTPUT theo sự phi tuyến MOTOR_L
  if (Output_L > -nghien && Output_L < nghien) Output_L = 0;
  Output_L = constrain(Output_L, -400, 400);

 //Dùng PID cho MOTOR_R
  Input_R = AngleY + Offset - Vgo - Vgo_R; //Vgo<0  chạy lui,Vgo >0 chạy tới
  I_R += Input_R * Ki;
  I_R = constrain(I_R, -400, 400);

  Output_R = Kp * Input_R + I_R + Kd * (Input_R - Input_lastR);
  Input_lastR = Input_R;

   //Khống chế OUTPUT theo sự phi tuyến MOTOR_R
  if (Output_R > -nghien && Output_R < nghien) Output_R = 0;
  Output_R = constrain(Output_R, -400, 400);


  // ===== BÙ PHI TUYẾN TÍNH CHO ĐỘNG CƠ =====

    //Khắc phục sự phi tuyến của MOTOR_L
  if (Output_L > 0) M_L = 405 - (1 / (Output_L + 9)) * 5500;
  else if (Output_L < 0) M_L = -405 - (1 / (Output_L - 9)) * 5500;
  else M_L = 0;

  //Khắc phục sự phi tuyến của MOTOR_R
  if (Output_R > 0) M_R = 405 - (1 / (Output_R + 9)) * 5500;//Output_R = 1    ----> M_R = -145
  //                                                        Output_R = 4.58 ----> M_R = 0
  //                                                        Output_R = 10   ----> M_R = 115.52
  //                                                        Output_R = 400  ----> M_R = 391.55
  else if (Output_R < 0) M_R = -405 - (1 / (Output_R - 9)) * 5500;
  else M_R = 0;

  //Làm ngược giá trị truyền vào hàm Speed_L()
  if (M_L > 0) Motor_L = 400 - M_L;
  else if (M_L < 0) Motor_L = -400 - M_L;
  else Motor_L = 0;

   //Làm ngược giá trị truyền vào hàm Speed_R()
  if (M_R > 0) Motor_R = 400 - M_R;
  else if (M_R < 0) Motor_R = -400 - M_R;
  else Motor_R = 0;

  // ===== GỬI TÍN HIỆU XUNG ĐẾN ĐỘNG CƠ =====
  
  //cho 2 MOTOR chạy
  Speed_L(Motor_L);
  Speed_R(Motor_R);

  // Đảm bảo chu kỳ loop là 4000 micro-giây (250Hz)
  while (loop_timer > micros());
  loop_timer += 4000;
}

