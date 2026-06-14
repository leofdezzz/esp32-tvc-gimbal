# ESP32 TVC Gimbal

Simulador de **Thrust Vector Control (TVC)** con gimbal de dos ejes para motor sólido, basado en **ESP32-C3 Mini**.

## Hardware

- **MCU:** ESP32-C3 Mini
- **IMU:** MPU6050 (I2C: SDA=GPIO8, SCL=GPIO9)
- **Servos:** 2× MG90S
  - Pitch (eje interno): GPIO2
  - Yaw (eje externo): GPIO3

### Montaje mecánico

```
Chasis fijo
 └─ Servo YAW (externo, gira sobre Z)
      └─ Servo PITCH (interno, inclina sobre X)
           └─ Plataforma + tubo-motor + MPU6050
```

Orientación IMU con tubo recto: **+Y** = eje del tubo, **+X** = lateral, **+Z** = arriba.

## Firmware

Control en lazo cerrado a 100 Hz con filtro complementario (IMU) y PID independiente por eje. Deflexión máxima: ±35°.

### Comandos Serial (115200 baud)

| Comando | Descripción |
|---------|-------------|
| `P<grados>` | Pitch objetivo (ej: `P12.5`) |
| `Y<grados>` | Yaw objetivo (ej: `Y-8`) |
| `G pitch yaw` | Ambos ejes (ej: `G 10 -5`) |
| `CENTER` / `C` | Vector de empuje a 0,0 |
| `ZERO` / `Z` | Referencia IMU en posición actual |
| `STATUS` / `S` | Telemetría puntual |
| `TELEM ON\|OFF` | Stream para Serial Plotter |
| `HELP` / `?` | Lista de comandos |

## Compilación

Requiere [PlatformIO](https://platformio.org/):

```bash
pio run -t upload
pio device monitor
```

## Calibración

1. Centra el tubo físicamente.
2. Envía `ZERO` por Serial.
3. Prueba con `P`, `Y` o `G` y ajusta ganancias PID en `src/config.h` si hay overshoot o respuesta lenta.
