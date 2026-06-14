#include <Arduino.h>

#include "config.h"
#include "gimbal_controller.h"
#include "mpu6050_handler.h"
#include "serial_commands.h"

namespace {

constexpr uint32_t kControlPeriodUs =
    static_cast<uint32_t>(1000000.0f / CONTROL_HZ);

Mpu6050Handler imu;
GimbalController gimbal;
SerialCommands commands(gimbal, imu);

uint32_t lastControlUs = 0;
uint32_t lastTelemetryMs = 0;

void printBanner() {
  Serial.println();
  Serial.println(F("=== ESP32-C3 Simulador TVC (motor solido) ==="));
  Serial.printf("Deflexion maxima: +/-%.1f deg\n", MAX_DEFLECTION_DEG);
  Serial.println(F("Gimbal: yaw externo (GPIO3) + pitch interno (GPIO2)"));
  Serial.println(F("IMU en plataforma: +Y=tubo, +X=lateral, +Z=arriba"));
  Serial.println(F("Escribe HELP para comandos Serial"));
  Serial.println();
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(500);
  printBanner();

  if (!imu.begin()) {
    Serial.println(F("ERROR: MPU6050 no detectado. Revisa SDA/SCL y alimentacion."));
    while (true) {
      delay(1000);
    }
  }

  gimbal.begin();
  imu.resetOrientation();

  Serial.println(F("Sistema listo. Centra el tubo, envia ZERO, luego P/Y/G."));
  lastControlUs = micros();
}

void loop() {
  commands.poll();

  const uint32_t nowUs = micros();
  const float dt = (nowUs - lastControlUs) / 1000000.0f;

  if (dt * 1000000.0f >= kControlPeriodUs) {
    lastControlUs = nowUs;

    if (imu.update(dt)) {
      gimbal.update(imu.pitch(), imu.yaw(), dt);
    } else {
      Serial.println(F("WARN: lectura IMU fallida"));
    }
  }

  if (commands.telemetryEnabled()) {
    const uint32_t nowMs = millis();
    if (nowMs - lastTelemetryMs >= 50) {
      lastTelemetryMs = nowMs;
      Serial.printf("target_pitch:%.2f,target_yaw:%.2f,meas_pitch:%.2f,meas_yaw:%.2f,cmd_pitch:%.2f,cmd_yaw:%.2f\n",
                      gimbal.targetPitch(), gimbal.targetYaw(), imu.pitch(), imu.yaw(),
                      gimbal.lastPitchCommand(), gimbal.lastYawCommand());
    }
  }
}
