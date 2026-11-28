# ESP32 Micromouse Flood-Fill Maze Solver

Modular PlatformIO (ESP32 Arduino) firmware for solving a grid maze using:
- **MCU:** ESP32 DevKit (30/38-pin)
- **Motors:** 2× GA12-N20 DC Geared Motor 6VDC 300 RPM with magnetic quadrature encoders
- **Wheels:** 2× GA12-N20 44 mm Rubber Wheels (`138.23 mm` circumference)
- **Driver:** TB6612FNG Dual H-Bridge
- **Laser Sensors:** 3× VL53L0X ToF (Left, Front, Right) on I2C with dedicated `XSHUT` pins

---

## 1. Wiring Table

### TB6612FNG Motor Driver ↔ ESP32
| TB6612FNG Pin | ESP32 Pin | Notes |
|---|---|---|
| `VM` | Battery `+` (6V–7.4V) | **Do NOT exceed 8.4V** for 6V N20 motors (TB6612FNG max is 15V) |
| `VCC` | `3.3V` | Logic supply (matches ESP32 3.3V I/O) |
| `GND` | `GND` | Common ground with ESP32, battery, encoders, and sensors |
| `STBY` | `GPIO 13` | `HIGH` enables driver |
| `PWMA` / `AIN1` / `AIN2` | `GPIO 25` / `26` / `27` | Left Motor (`AO1`, `AO2`) |
| `PWMB` / `BIN1` / `BIN2` | `GPIO 14` / `32` / `33` | Right Motor (`BO1`, `BO2`) |

### GA12-N20 Quadrature Encoders ↔ ESP32
> [!CAUTION]
> Power the N20 encoder boards from **3.3V** (NOT 5V) so the A/B quadrature outputs stay within ESP32's 3.3V GPIO limit!

| Encoder Signal | ESP32 Pin |
|---|---|
| Left `A` / `B` | `GPIO 18` / `GPIO 19` |
| Right `A` / `B` | `GPIO 23` / `GPIO 5` |
| Encoder `VCC` / `GND` | `3.3V` / `GND` |

### 3× VL53L0X Laser Sensors ↔ ESP32
| Sensor | `VCC` / `GND` | `SDA` / `SCL` | `XSHUT` | Assigned I2C Addr |
|---|---|---|---|---|
| Left VL53L0X | `3.3V` / `GND` | `GPIO 21` / `GPIO 22` | `GPIO 16` | `0x30` |
| Front VL53L0X | `3.3V` / `GND` | `GPIO 21` / `GPIO 22` | `GPIO 15` | `0x31` |
| Right VL53L0X | `3.3V` / `GND` | `GPIO 21` / `GPIO 22` | `GPIO 4` | `0x32` |

---

## 2. Calibration Workflow (Serial Monitor @ 115200 baud)

Open the PlatformIO Serial Monitor and run these commands in order before placing the robot in the maze:

1. **`t` (Motor Polarity):** Spins Left then Right for 0.5s. If either wheel spins backward, flip `LEFT_MOTOR_INVERT` or `RIGHT_MOTOR_INVERT` in [`include/config.h`](include/config.h).
2. **`e` (Encoder CPR & Direction):** Push the robot forward by hand and rotate 1 wheel exactly 1 full revolution.
   - Forward motion must produce **positive** ticks on both Left and Right (flip `LEFT_ENC_INVERT` / `RIGHT_ENC_INVERT` if negative).
   - 1 full wheel revolution should read ~`1400` ticks (7 PPR × 4 × 50:1). If it reads ~`600` ticks, set `ENCODER_PPR_MOTOR = 3.0f` in `include/config.h`.
3. **`l` (Laser ToF Check):** Verify Left, Front, and Right readings in mm and `(W)` wall detection flags inside a maze cell. Adjust `WALL_DETECT_FRONT_MM`, `WALL_DETECT_SIDE_MM`, and `TARGET_SIDE_WALL_MM` if your cell size is not `180 mm`.
4. **`2` / `3` (90° Turn Calibration):** Measure `TRACK_WIDTH_MM` (center-to-center distance between tires) and update `include/config.h`. Run `2` (Right 90°) and `3` (Left 90°); fine-tune `TURN_SCALE_FACTOR` if the robot consistently over- or under-rotates.
5. **`1` (1-Cell Straight Test):** Drives 1 cell (`CELL_SIZE_MM`). Verify it stops cleanly centered in the next cell.
6. **`s` (Search Run) → `f` (Speed Run):** Place at `(0,0)` facing North, send `s` (or press the onboard **BOOT** button) to map the maze and return to start, then send `f` (or press **BOOT** again) for the high-speed run.

---

## 3. Building & Flashing (PlatformIO)

```bash
cd Code/Chang_1/esp32_maze_solver
pio run -t upload
pio device monitor -b 115200
```

Run host unit tests for the Flood-Fill solver:
```bash
pio test -e native
```

