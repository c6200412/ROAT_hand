/*
 * hand_servo.ino —— 实体机械手舵机固件（烧进单片机，Arduino/ESP32 通用）
 *
 * 作用：接收电脑发来的串口数据，驱动 5 路舵机。
 *
 * 电脑端（virtual_hand.py）每帧发送一行：
 *     "拇指,食指,中指,无名指,小指\n"   例如 "90,120,45,100,60\n"
 *     每个数 0~180（舵机角度）
 *
 * 硬件接线：
 *   PCA9685        Arduino Uno      ESP32
 *   VCC(5V)        5V               VIN/5V
 *   GND            GND              GND
 *   SDA            A4               21
 *   SCL            A5               22
 *   舵机电源：V+ / GND 接外部 5V 2A 以上（不要用开发板 5V 脚带舵机）
 *
 * 依赖库：Arduino IDE → 工具 → 管理库 → 搜索安装 "Adafruit PWM Servo Driver Library"
 * 上传：选好板子和串口，点上传即可。
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

#define NUM_SERVOS 5          // 舵机数量：5 指各 1 个。若每指 2 舵机改成 10
#define SERVOMIN  150         // 0°  对应的 PWM 脉宽计数（可标定）
#define SERVOMAX  600         // 180° 对应的 PWM 脉宽计数（可标定）

int angles[NUM_SERVOS];
int idx = 0;
bool haveValue = false;
int value = 0;

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setPWMFreq(50);          // 舵机标准 50Hz

  // 上电默认全部到中间 90°，避免乱甩
  for (int i = 0; i < NUM_SERVOS; i++) angles[i] = 90;
  applyAngles();
}

void loop() {
  // 逐字符解析串口数据：数字累积，逗号换舵机，换行则整体刷新
  while (Serial.available()) {
    char c = Serial.read();

    if (c >= '0' && c <= '9') {
      value = value * 10 + (c - '0');
      haveValue = true;
    } else if (c == ',' || c == '\n') {
      if (haveValue && idx < NUM_SERVOS) {
        angles[idx] = constrain(value, 0, 180);
        idx++;
      }
      value = 0;
      haveValue = false;
      if (c == '\n') {
        applyAngles();
        idx = 0;
      }
    }
  }
}

void applyAngles() {
  for (int i = 0; i < NUM_SERVOS; i++) {
    int pulse = map(angles[i], 0, 180, SERVOMIN, SERVOMAX);
    pwm.setPWM(i, 0, pulse);
  }
}
