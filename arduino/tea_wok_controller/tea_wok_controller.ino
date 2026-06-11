/**
 * 炒茶锅温控固件 — Arduino Nano
 * 功能: K型热电偶测温 + PID控温 + 串口指令通信
 *
 * 引脚连接:
 *   D2 → MAX6675-1 SO   (锅壁热电偶)
 *   D3 → MAX6675-1 CS
 *   D4 → MAX6675-1 SCK
 *   D5 → MAX6675-2 SO   (茶叶红外模组, MLX90614 走 I2C 时可省略)
 *   D6 → MAX6675-2 CS
 *   D7 → MAX6675-2 SCK
 *   D9 → SSR 控制 (PWM)
 *   A4/SDA → MLX90614 SDA (可选)
 *   A5/SCL → MLX90614 SCL (可选)
 *
 * 串口指令:
 *   "T:250"   → 设置目标温度 250°C
 *   "STOP"    → 停止加热, 输出归零
 *   "STATUS"  → 返回当前温度, 目标温度, PID 输出
 *   "PID:31.6,0.80,350" → 动态调整 PID 参数
 */

#include <SPI.h>
#include <QuickPID.h>
#include "MAX6675_Thermocouple.h"

// ── 引脚定义 ──
#define SSR_PIN       9
#define TC1_SCK       4
#define TC1_CS        3
#define TC1_SO        2
#define TC2_SCK       7
#define TC2_CS        6
#define TC2_SO        5

// ── PID 参数 (Ziegler-Nichols 初始值, 需根据实际锅体调优) ──
float Kp = 31.6, Ki = 0.80, Kd = 350.0;
float setpoint = 250.0;   // 目标温度 °C
float input = 25.0;       // 当前温度 °C
float output = 0.0;       // PID 输出 (0-255 PWM)

QuickPID pid(&input, &output, &setpoint);
bool pidEnabled = false;

// ── 传感器 ──
MAX6675_Thermocouple tc1(TC1_SCK, TC1_CS, TC1_SO);  // 锅壁
MAX6675_Thermocouple tc2(TC2_SCK, TC2_CS, TC2_SO);  // 备用

// ── 安全限值 ──
const float MAX_TEMP = 350.0;   // 超温保护
float stageTemp[8] = {280, 280, 260, 240, 220, 200, 180, 0};
int currentStage = 0;
unsigned long stageStart = 0;
const unsigned long STAGE_DURATION = 60000; // 每阶段默认 60 秒

// ── 串口缓冲 ──
String cmdBuffer = "";

void setup() {
  Serial.begin(115200);
  pinMode(SSR_PIN, OUTPUT);
  digitalWrite(SSR_PIN, LOW);

  // 启动 SPI
  SPI.begin();

  // 配置 PID
  pid.SetMode(QuickPID::MANUAL);
  pid.SetOutputLimits(0, 255);
  pid.SetTunings(Kp, Ki, Kd);
  pid.SetSampleTimeUs(200000);  // 200ms 采样周期

  Serial.println("READY");
  Serial.println("  T:<temp>   - 设置目标温度");
  Serial.println("  STOP       - 紧急停止");
  Serial.println("  STATUS     - 查询状态");
  Serial.println("  PID:<p>,<i>,<d> - 调整PID");
  Serial.println("  CURVE      - 启动预设温度曲线");
}

void loop() {
  // ── 读取温度 ──
  float t1 = tc1.readCelsius();
  if (!isnan(t1) && t1 > 0 && t1 < 500) {
    input = t1;
  }

  // ── 超温保护 ──
  if (input > MAX_TEMP) {
    emergencyStop("OVERTEMP");
  }

  // ── 传感器断线保护 ──
  if (isnan(input) || input < -10) {
    emergencyStop("SENSOR_FAULT");
  }

  // ── PID 计算 ──
  if (pidEnabled) {
    pid.Compute();
    analogWrite(SSR_PIN, (int)output);
  }

  // ── 温度曲线推进 ──
  if (pidEnabled && stageStart > 0) {
    if (millis() - stageStart > STAGE_DURATION) {
      advanceStage();
    }
  }

  // ── 串口指令处理 ──
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      processCommand(cmdBuffer);
      cmdBuffer = "";
    } else {
      cmdBuffer += c;
    }
  }

  // ── 每秒输出状态 ──
  static unsigned long lastReport = 0;
  if (millis() - lastReport > 1000) {
    reportStatus();
    lastReport = millis();
  }
}

void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "STOP") {
    emergencyStop("USER_STOP");
  }
  else if (cmd == "STATUS") {
    reportStatus();
  }
  else if (cmd == "CURVE") {
    startCurve();
  }
  else if (cmd.startsWith("T:")) {
    float t = cmd.substring(2).toFloat();
    if (t > 0 && t <= MAX_TEMP) {
      setpoint = t;
      if (!pidEnabled) {
        pid.SetMode(QuickPID::AUTOMATIC);
        pidEnabled = true;
      }
      Serial.print("SETPOINT:");
      Serial.println(setpoint);
    }
  }
  else if (cmd.startsWith("PID:")) {
    // 格式: "PID:31.6,0.80,350"
    int i1 = cmd.indexOf(':') + 1;
    int i2 = cmd.indexOf(',', i1);
    int i3 = cmd.indexOf(',', i2 + 1);
    Kp = cmd.substring(i1, i2).toFloat();
    Ki = cmd.substring(i2 + 1, i3).toFloat();
    Kd = cmd.substring(i3 + 1).toFloat();
    pid.SetTunings(Kp, Ki, Kd);
    Serial.print("PID_OK:");
    Serial.print(Kp); Serial.print(",");
    Serial.print(Ki); Serial.print(",");
    Serial.println(Kd);
  }
  else if (cmd.startsWith("STAGE:")) {
    int stage = cmd.substring(6).toInt();
    if (stage >= 0 && stage < 8) {
      setpoint = stageTemp[stage];
      currentStage = stage;
      stageStart = millis();
      Serial.print("STAGE:");
      Serial.print(stage);
      Serial.print(",TEMP:");
      Serial.println(setpoint);
    }
  }
  else {
    Serial.print("UNKNOWN:");
    Serial.println(cmd);
  }
}

void advanceStage() {
  if (currentStage < 7 && stageTemp[currentStage + 1] > 0) {
    currentStage++;
    setpoint = stageTemp[currentStage];
    stageStart = millis();
    Serial.print("AUTO_ADVANCE:STAGE=");
    Serial.print(currentStage);
    Serial.print(",TEMP=");
    Serial.println(setpoint);
  } else {
    // 曲线结束
    emergencyStop("CURVE_COMPLETE");
  }
}

void startCurve() {
  currentStage = 0;
  setpoint = stageTemp[0];
  stageStart = millis();
  pid.SetMode(QuickPID::AUTOMATIC);
  pidEnabled = true;
  Serial.print("CURVE_START:");
  Serial.println(setpoint);
}

void emergencyStop(String reason) {
  pid.SetMode(QuickPID::MANUAL);
  pidEnabled = false;
  output = 0;
  digitalWrite(SSR_PIN, LOW);
  stageStart = 0;
  Serial.print("EMERGENCY:");
  Serial.println(reason);
}

void reportStatus() {
  Serial.print("STATUS:");
  Serial.print("T=");  Serial.print(input, 1);
  Serial.print(",SP="); Serial.print(setpoint, 1);
  Serial.print(",OUT="); Serial.print((int)output);
  Serial.print(",STAGE="); Serial.print(currentStage);
  Serial.print(",PID="); Serial.print(pidEnabled ? "ON" : "OFF");
  Serial.println();
}
