# Step 1: DC Motor + Encoder + 3× VL53L0X Laser Test

Focused PlatformIO project to verify your **GA12-N20 6VDC 300 RPM** motors + quadrature encoders + **TB6612FNG** driver alongside all **3× VL53L0X** laser sensors before moving to maze navigation.

The pinout matches `../esp32_maze_solver/` so you do not need to rewire anything later.

---

## 1. Wiring Table

| Component | Signal | ESP32 GPIO | Power / Notes |
|---|---|---|---|
| **TB6612FNG** | `VM` | — | **6.0V** from Buck converter (do **not** exceed `7.4V` for 6V N20) |
| | `VCC` / `GND` | `3V3` / `GND` | `3.3V` logic / common ground with all modules |
| | `STBY` | `GPIO 13` | `HIGH` = enabled |
| | `PWMA` / `AIN1` / `AIN2` | `25` / `26` / `27` | Left Motor — Channel A (`AO1`, `AO2`) |
| | `PWMB` / `BIN1` / `BIN2` | `14` / `32` / `33` | Right Motor — Channel B (`BO1`, `BO2`) |
| **Encoders** | Left (A) `Ch1` / `Ch2` | `GPIO 18` / `19` | **Power encoder `VCC` at `3.3V`** (not 5V!) |
| | Right (B) `Ch1` / `Ch2` | `GPIO 23` / `5` | `GND` to common ground |
| **3× VL53L0X** | `SDA` / `SCL` | `GPIO 21` / `22` | `3.3V` / `GND` |
| | `XSHUT` Left / Front / Right | `16` / `15` / `4` | Assigned `0x30` / `0x31` / `0x32` (leave `GPIO1` unconnected) |

---

## 2. PlatformIO Environments (`115200` baud)

| Environment | Source | Purpose | Upload & Monitor |
|---|---|---|---|
| `test_tof` *(default)* | `src/test_tof_only.cpp` | 4-step XSHUT/I2C diagnostics & 3× VL53L0X test | `pio run -e test_tof -t upload && pio device monitor -b 115200` |
| `test_motor` | `src/test_motor_only.cpp` | 2× Motor + Encoder + sync test (`quaySoVong`, `diThangMm`) | `pio run -e test_motor -t upload && pio device monitor -b 115200` |
| `esp32dev` | `src/main.cpp` | Combined Motor + Encoder + 3× VL53L0X test | `pio run -e esp32dev -t upload && pio device monitor -b 115200` |

---

## 3. Serial Monitor Commands (`115200` baud)

### `test_tof` (`src/test_tof_only.cpp`)
- `t` / `r` — Re-run 4-step XSHUT/I2C diagnostics & re-init sensors
- `s` — Scan I2C bus (`0x08..0x77`)
- `1` / `4` — Switch I2C clock (`100 kHz` / `400 kHz`) and re-init
- `v` — Toggle continuous telemetry stream
- `c` — Print 1-shot reading (`L`, `F`, `R` in mm & wall flag `<= 120 mm`)

### `test_motor` (`src/test_motor_only.cpp`)
- `R <n>` / `L <n>` / `B <n>` — Rotate Right / Left / Both motors `<n>` revolutions and auto-brake
- `m <mm>` — Drive straight `<mm>` with 2-wheel sync (e.g., `m 180` = 1 maze cell)
- `w` / `s` / `x` — Continuous forward / reverse / **emergency brake**
- `a` / `b` / `d` — Select Left (A), Right (B), or Both (A+B) for `w`/`s`
- `+` / `-` or `pwm <val>` — Adjust PWM (`60..185`)
- `z` — Reset both encoders to `0`
- `p 3` / `p 7` — Switch encoder PPR (`3 PPR = 600 ticks/rev`, `7 PPR = 1400 ticks/rev`)
- `v` — Toggle continuous telemetry

### `esp32dev` (`src/main.cpp`)
- `w` / `s` / `x` — Run forward / reverse / active brake
- `+` / `-` — Increase / decrease PWM by 20 (`60..185`)
- `1` — Run **1 full wheel revolution** (`138.2 mm`) and auto-stop using the encoder
- `r` — Reset encoder ticks to `0`
- `a` / `b` / `d` — Select Motor A only (default), Motor B only, or Both A+B

### Verifying Encoder CPR (7 PPR vs 3 PPR)
1. Reset the encoder (`z` in `test_motor` or `r` in `esp32dev`).
2. Rotate the wheel **1 full turn by hand** (or send `R 1` / `1`).
3. If it reads `~1400` ticks, `ENCODER_PPR_MOTOR = 7.0f` is exact. If it reads `~600` ticks, use `p 3` (in `test_motor`) or change `ENCODER_PPR_MOTOR` to `3.0f` in [`src/main.cpp`](src/main.cpp).
