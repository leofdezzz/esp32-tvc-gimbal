#pragma once

// --- Placa: ESP32-C3 Mini ---
// I2C (MPU6050). En la mayoria de C3 Mini: SDA=8, SCL=9.
constexpr int PIN_I2C_SDA = 8;
constexpr int PIN_I2C_SCL = 9;

// Servos MG90S (evitar GPIO reservados / strapping del C3)
constexpr int PIN_SERVO_PITCH = 2;  // eje interno
constexpr int PIN_SERVO_YAW = 3;    // eje externo

// Pulso PWM para MG90S
constexpr int SERVO_MIN_US = 500;
constexpr int SERVO_MAX_US = 2500;

constexpr float SERVO_CENTER_DEG = 90.0f;
constexpr float MAX_DEFLECTION_DEG = 35.0f;

// --- Montaje mecanico (elegido) ---
// Chasis fijo
//   └─ Servo YAW (externo, gira sobre Z)
//        └─ Servo PITCH (interno, inclina sobre X)
//             └─ Plataforma + tubo-motor + MPU6050
//
// Orientacion IMU con tubo recto:
//   +Y = eje del tubo (empuje)
//   +X = perpendicular al tubo (lateral)
//   +Z = hacia arriba (plataforma nivelada)
constexpr bool OUTER_AXIS_IS_YAW = true;

// Control
constexpr float CONTROL_HZ = 100.0f;
constexpr float IMU_ALPHA = 0.98f;

// PID — ajustar en banco si hay overshoot o respuesta lenta
constexpr float PID_PITCH_KP = 2.0f;
constexpr float PID_PITCH_KI = 0.4f;
constexpr float PID_PITCH_KD = 0.08f;

constexpr float PID_YAW_KP = 2.0f;
constexpr float PID_YAW_KI = 0.4f;
constexpr float PID_YAW_KD = 0.08f;

constexpr float PID_INTEGRAL_MAX = 15.0f;
constexpr float PID_OUTPUT_MAX = MAX_DEFLECTION_DEG;
