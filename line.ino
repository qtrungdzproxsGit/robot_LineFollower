#define ARDUINO_USB_CDC_ON_BOOT 1

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include "USB.h"

// ============================================================
// DEBUG
// ============================================================
#define DEBUG 1
#define DEBUG_ANGLE 0


    // ================== CHÂN MOTOR ==================
    #define ENA 4   
    #define ENB 5  

    #define MOTOR_R_1 6 //15
    #define MOTOR_R_2 7  //16
    #define MOTOR_L_1 15  //6
    #define MOTOR_L_2 16 //7

    // ================== CẢM BIẾN ==================
    const uint8_t SENSORS_PIN[] = {9,10,11,12,13};


    // ================== PID ==================
    float Kp = 0.8;
    float Ki = 0.0005;
    float Kd = 0.04;

    float P = 0;
    float I = 0;
    float D = 0;
    float PIDValue = 0;
    float error = 0;
    float lastError = 0;

    // ================== TỐC ĐỘ ==================
    const uint8_t maxspeeda = 175;
    const uint8_t maxspeedb = 175;  
    const uint8_t currentspeed = 170;

    const uint8_t minspeeda = 165;
    const uint8_t minspeedb = 165;

    // ================== LEDC (ESP32 core v3) ==================
    const int freq       = 30000;
    const int resolution = 8;

    // ================== TRẠNG THÁI ==================
    int  isRunning = 1;
    bool stoped    = false;

    // ================== KHAI BÁO HÀM ==================
    void read_sensors();
    void caculate_pid();
    void motor_control();
    void set_motor(int speedA, int speedB);
    void stop_motor();

    // ==========================================================
    void setup()
    {
    #if DEBUG
      Serial.begin(115200);
      Serial.println("=== Line Follower Start ===");
    #endif

      pinMode(ENA, OUTPUT);
      pinMode(ENB, OUTPUT);
      pinMode(MOTOR_R_1, OUTPUT);
      pinMode(MOTOR_R_2, OUTPUT);
      pinMode(MOTOR_L_1, OUTPUT);
      pinMode(MOTOR_L_2, OUTPUT);

      ledcAttach(ENA, freq, resolution);
      ledcAttach(ENB, freq, resolution);

      for (auto sensorPin : SENSORS_PIN)
        pinMode(sensorPin, INPUT);

      // Chiều mặc định: tiến
      digitalWrite(MOTOR_R_1, HIGH);
      digitalWrite(MOTOR_R_2, LOW);
      digitalWrite(MOTOR_L_1, HIGH);
      digitalWrite(MOTOR_L_2, LOW);

      stop_motor();
    }

    // ==========================================================
    void loop()
    {
      while (isRunning)
      {
        read_sensors();
        caculate_pid();
        motor_control();
        delay(5);
      }

      // Thực hiện 1 lần: lùi nhẹ qua vạch dừng rồi dừng hẳn
      if (!stoped)
      {
        digitalWrite(MOTOR_R_1, LOW);
        digitalWrite(MOTOR_R_2, HIGH);
        digitalWrite(MOTOR_L_1, LOW);
        digitalWrite(MOTOR_L_2, HIGH);
        ledcWrite(ENA, currentspeed);
        ledcWrite(ENB, currentspeed);
        delay(100);
        stoped = true;
      }

      stop_motor();
    }

    // ==========================================================
    void read_sensors()
    {
      String sensorArray = "";
      int sumSensor = 0;

      for (auto sensorPin : SENSORS_PIN)
      {
        int val = digitalRead(sensorPin);
        sensorArray += (char)(val + 48);
        sumSensor += val;
      }

    #if DEBUG
      Serial.print("Sensor: ");
      Serial.println(sensorArray);
    #endif

      if      (sensorArray == "11110") error =  4;
      else if (sensorArray == "11100") error =  3;
      else if (sensorArray == "11101") error =  2;
      else if (sensorArray == "11001") error =  1;
      else if (sensorArray == "11011") error =  0;
      else if (sensorArray == "10011") error = -1;
      else if (sensorArray == "10111") error = -2;
      else if (sensorArray == "00111") error = -3;
      else if (sensorArray == "01111") error = -4;
      else if (sensorArray == "11111")
      {
        if (error > 0) error =  5;
        else           error = -5;
      }
      else if (sensorArray == "00000" || sensorArray == "01110" || sensorArray == "01010"|| sensorArray == "00010"|| sensorArray == "01000"|| sensorArray == "00001"|| sensorArray == "10000")
      {
        isRunning = 0;
      }
    }

    // ==========================================================
    void caculate_pid()
    {
      P = error;

      if (abs(error) < 5)
      {
        I = I + Ki * error;
        I = constrain(I, -100, 100);  // anti-windup
      }

      // Reset I khi error đổi dấu → tránh overshoot
      if ((error > 0 && lastError < 0) || (error < 0 && lastError > 0))
        I = 0;

      D = error - lastError;

      PIDValue = Kp * P + I + Kd * D;

    #if DEBUG
      Serial.print("Err: "); Serial.print(error);
      Serial.print(" | PID: "); Serial.println(PIDValue);
    #endif

      lastError = error;
    }

    // ==========================================================
    void set_motor(int speedA, int speedB)
    {
      // speedA: bánh phải (ENA)
      // speedB: bánh trái (ENB)

      if (error == 5)
      {
        // Mất line bên phải → đảo chiều bánh phải
        digitalWrite(MOTOR_R_1, LOW);
        digitalWrite(MOTOR_R_2, HIGH);
        speedA = maxspeeda;
      }
      else
      {
        digitalWrite(MOTOR_R_1, HIGH);
        digitalWrite(MOTOR_R_2, LOW);
      }

      if (error == -5)
      {
        // Mất line bên trái → đảo chiều bánh trái
        digitalWrite(MOTOR_L_1, LOW);
        digitalWrite(MOTOR_L_2, HIGH);
        speedB = maxspeedb;
      }
      else
      {
        digitalWrite(MOTOR_L_1, HIGH);
        digitalWrite(MOTOR_L_2, LOW);
      }
      ledcWrite(ENA, constrain(speedA, 0, maxspeeda));
      ledcWrite(ENB, constrain(speedB, 0, maxspeedb));
    }

    // ==========================================================
    void motor_control()
    {
      if (error == 0)
      {
        set_motor(currentspeed, currentspeed);
      }
      else if (error < 0)
      {
        // Line bên trái → tăng bánh phải, giảm bánh trái
        set_motor(maxspeeda + PIDValue, minspeedb-20);
      }
      else
      {
        // Line bên phải → giảm bánh phải, tăng bánh trái
        set_motor(minspeeda-20, maxspeedb + PIDValue);
      }
    }

    // ==========================================================
    void stop_motor()
    {
      ledcWrite(ENA, 0);
      ledcWrite(ENB, 0);

      digitalWrite(MOTOR_R_1, LOW);
      digitalWrite(MOTOR_R_2, LOW);
      digitalWrite(MOTOR_L_1, LOW);
      digitalWrite(MOTOR_L_2, LOW);
    }
