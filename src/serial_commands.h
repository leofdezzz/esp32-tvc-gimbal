#pragma once

#include "gimbal_controller.h"
#include "mpu6050_handler.h"

class SerialCommands {
 public:
  SerialCommands(GimbalController& gimbal, Mpu6050Handler& imu)
      : gimbal_(gimbal), imu_(imu) {}

  void poll() {
    while (Serial.available() > 0) {
      const char c = static_cast<char>(Serial.read());
      if (c == '\n' || c == '\r') {
        if (buffer_.length() > 0) {
          handleLine(buffer_);
          buffer_ = "";
        }
      } else {
        buffer_ += c;
      }
    }
  }

  bool telemetryEnabled() const { return telemetryEnabled_; }

 private:
  void handleLine(String line) {
    line.trim();
    line.toUpperCase();
    if (line.length() == 0) {
      return;
    }

    if (line == "HELP" || line == "?") {
      printHelp();
      return;
    }

    if (line == "CENTER" || line == "C") {
      gimbal_.center();
      Serial.println(F("OK CENTER"));
      return;
    }

    if (line == "ZERO" || line == "Z") {
      imu_.captureZeroReference();
      gimbal_.center();
      Serial.println(F("OK ZERO"));
      return;
    }

    if (line == "STATUS" || line == "S") {
      printStatus();
      return;
    }

    if (line == "TELEM ON") {
      telemetryEnabled_ = true;
      Serial.println(F("OK TELEM ON"));
      return;
    }

    if (line == "TELEM OFF") {
      telemetryEnabled_ = false;
      Serial.println(F("OK TELEM OFF"));
      return;
    }

    if (line.startsWith("P")) {
      const float pitch = line.substring(1).toFloat();
      gimbal_.setTargets(pitch, gimbal_.targetYaw());
      Serial.printf("OK PITCH %.2f\n", pitch);
      return;
    }

    if (line.startsWith("Y")) {
      const float yaw = line.substring(1).toFloat();
      gimbal_.setTargets(gimbal_.targetPitch(), yaw);
      Serial.printf("OK YAW %.2f\n", yaw);
      return;
    }

    if (line.startsWith("G ")) {
      int spaceIndex = line.indexOf(' ', 2);
      if (spaceIndex < 0) {
        Serial.println(F("ERR formato: G pitch yaw"));
        return;
      }
      const float pitch = line.substring(2, spaceIndex).toFloat();
      const float yaw = line.substring(spaceIndex + 1).toFloat();
      gimbal_.setTargets(pitch, yaw);
      Serial.printf("OK GIMBAL %.2f %.2f\n", pitch, yaw);
      return;
    }

    Serial.println(F("ERR comando desconocido. Escribe HELP"));
  }

  void printHelp() const {
    Serial.println(F("Comandos TVC:"));
    Serial.println(F("  P<grados>      -> pitch objetivo (ej: P12.5)"));
    Serial.println(F("  Y<grados>      -> yaw objetivo (ej: Y-8)"));
    Serial.println(F("  G pitch yaw    -> ambos ejes (ej: G 10 -5)"));
    Serial.println(F("  CENTER / C     -> vector de empuje a 0,0"));
    Serial.println(F("  ZERO / Z       -> referencia IMU en posición actual"));
    Serial.println(F("  STATUS / S     -> telemetría puntual"));
    Serial.println(F("  TELEM ON|OFF   -> stream para Serial Plotter"));
  }

  void printStatus() const {
    Serial.printf("target_pitch=%.2f target_yaw=%.2f meas_pitch=%.2f meas_yaw=%.2f cmd_pitch=%.2f cmd_yaw=%.2f\n",
                  gimbal_.targetPitch(), gimbal_.targetYaw(), imu_.pitch(), imu_.yaw(),
                  gimbal_.lastPitchCommand(), gimbal_.lastYawCommand());
  }

  GimbalController& gimbal_;
  Mpu6050Handler& imu_;
  String buffer_;
  bool telemetryEnabled_ = false;
};
