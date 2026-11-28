# Robot Tự Hành Robocon 2026 — Chặng 1 (ESP32 Maze Solver)

Dự án robot tham gia cuộc thi **Robocon 2026 – “Trường Sơn Huyền Thoại – Mùa Hoa Khải Hoàn”** (Khoa Điện – Điện tử, Trường ĐH Quốc tế – ĐHQG TP.HCM).

Repository này hệ thống hóa toàn bộ **tài liệu thiết kế**, **sơ đồ nối dây**, và **mã nguồn firmware ESP32 (PlatformIO)** cho **Xe 1 (Robot tự hành – Chặng 1: Vượt mê cung)**.

> [!NOTE]
> **Phân biệt 2 giai đoạn phần cứng trong repo:**
> - **Bản Prototype đang test & hiệu chỉnh (`Code/Chang_1/`):** Sử dụng **ESP32 DevKit** + **2× Motor GA12-N20 6V 300 RPM** (kèm encoder từ tính) + bánh cao su `44 mm` + driver **TB6612FNG** + **3× Laser ToF VL53L0X**.
> - **Phương án nâng cấp thi đấu (`Plan/`):** Cấu hình **Combo 1** (Xe 1 tự động dùng 2× JGA25-370 12V + Dual DRV8871 + pin LiPo 4S 16V + mảng dò line 8 mắt + siêu âm US-100; Xe 2 thủ công 4WD JGB37-520 + Dual BTS7960).

---

## 1. Sơ Đồ Tổng Quan Hệ Thống

### 1.1. Kiến trúc Phần cứng & Nguồn điện

```mermaid
flowchart LR
    subgraph PWR["Khối Nguồn (GND Chung)"]
        BATT["Adapter 12V / Pin 2S LiPo"] --> BUCK["Mạch Buck (Chỉnh 6.0V)"]
        BUCK -->|"VM (6.0V)"| TB["Driver TB6612FNG"]
        USB["USB Laptop (VIN để trống)"] --> ESP["ESP32 DevKit (3.3V Logic)"]
        ESP -->|"3.3V"| TB
        ESP -->|"3.3V"| ENC["2x Encoder (A/B)"]
        ESP -->|"3.3V"| TOF["3x Laser VL53L0X"]
    end

    subgraph SIG["Giao Tiếp Tín Hiệu"]
        TOF -->|"I2C: SDA 21, SCL 22 + XSHUT: 16, 15, 4"| ESP
        ESP -->|"STBY 13 | A: 25,26,27 | B: 14,32,33"| TB
        TB -->|"AO1/AO2 & BO1/BO2"| MOT["2x Motor GA12-N20 (6V 300RPM)"]
        MOT --- ENC
        ENC -->|"Ngắt 4x: A(18,19) | B(23,5)"| ESP
    end
```

### 1.2. Kiến trúc Phần mềm & Lộ trình chạy thử

```mermaid
flowchart TD
    S1["Giai đoạn 1: esp32_step1_motor_laser (Test phần cứng từng phần)"]
    S1 --> E1["1. env: test_tof — Quét I2C, gán XSHUT (0x30/0x31/0x32), đo 3x VL53L0X"]
    E1 --> E2["2. env: test_motor — Test 2x Motor + Encoder, đồng bộ 2 bánh, kiểm tra PPR (3 vs 7)"]
    E2 --> E3["3. env: esp32dev — Chạy tích hợp Motor + Encoder + 3x VL53L0X"]

    E3 --> S2["Giai đoạn 2: esp32_maze_solver (Giải mê cung Flood-Fill)"]
    S2 --> CAL["4. Hiệu chỉnh CLI: t (chiều motor) -> e (encoder) -> l (laser) -> 2/3 (quay 90°) -> 1 (đi 1 ô)"]
    CAL --> SEARCH["5. Search Run (Lệnh 's' hoặc nút BOOT): Flood-Fill + PID bám tường tìm đích và quay về (0,0)"]
    SEARCH --> SPEED["6. Speed Run (Lệnh 'f' hoặc nút BOOT): Chạy tốc độ cao theo đường ngắn nhất đã lưu"]
```

### 1.3. Sơ đồ nối dây trực quan

![Sơ đồ nối dây chuẩn ESP32](Schematic/schematic_esp32_wiring.png)

> 💡 **Mẹo:** Mở file tương tác [Schematic/schematic_esp32_wiring.html](Schematic/schematic_esp32_wiring.html) bằng trình duyệt (Chrome/Edge) sau khi clone repo để bấm lọc từng nhóm dây (**3× VL53L0X**, **TB6612FNG + Motor**, **2× Encoder**, **Nguồn & GND**).

---

## 2. Cấu Trúc Thư Mục

```text
Xe/
├── README.md                                  # Tài liệu tổng quan & hướng dẫn sử dụng (file này)
├── .gitignore                                 # Bỏ qua thư mục build (.pio/), cấu hình máy (.vscode/)
├── Plan/                                      # Hồ sơ thiết kế & luật thi Robocon 2026
│   ├── Thiet_Ke_Robot_Robocon_2026.md         # Bản thiết kế chi tiết Combo 1 (Xe 1 & Xe 2)
│   ├── Thiet_Ke_Robot_Robocon_2026_Combo1.docx
│   ├── Xe 1.docx
│   └── Điều lệ & Rulebook Robocon 2026.pdf
├── Schematic/                                 # Sơ đồ nối dây đồng bộ 100% với code
│   ├── schematic_esp32_wiring.png             # Ảnh sơ đồ nối dây
│   └── schematic_esp32_wiring.html            # Sơ đồ web tương tác (có bộ lọc từng cụm)
└── Code/
    └── Chang_1/
        ├── esp32_step1_motor_laser/           # Bước 1: Test phần cứng độc lập & tích hợp
        │   ├── platformio.ini                 # 3 env: test_tof, test_motor, esp32dev
        │   ├── README.md
        │   └── src/
        │       ├── test_tof_only.cpp          # Test & chẩn đoán 3x VL53L0X
        │       ├── test_motor_only.cpp        # Test 2x Motor + Encoder + đồng bộ 2 bánh
        │       └── main.cpp                   # Test tích hợp Motor + Encoder + Laser
        └── esp32_maze_solver/                 # Bước 2: Firmware giải mê cung Flood-Fill
            ├── platformio.ini                 # 2 env: esp32dev, native (unit test)
            ├── README.md
            ├── include/
            │   ├── config.h                   # Toàn bộ chân GPIO, thông số xe & PID
            │   ├── MotorDriver.h
            │   ├── Encoders.h
            │   ├── LaserSensors.h
            │   ├── MotionController.h
            │   └── MazeSolver.h
            ├── src/
            │   ├── main.cpp                   # State machine & Serial CLI
            │   ├── MotorDriver.cpp            # Điều khiển TB6612FNG (PWM 20 kHz)
            │   ├── Encoders.cpp               # Đọc encoder 4x bằng ngắt phần cứng
            │   ├── LaserSensors.cpp           # Khởi tạo XSHUT & lọc EMA 3x VL53L0X
            │   ├── MotionController.cpp       # Điều khiển thẳng, bám tường, quay góc PID
            │   └── MazeSolver.cpp             # Thuật toán Flood-Fill 8x8 & tối ưu Speed Run
            └── test/
                └── test_maze_solver/test_main.cpp  # Unit test thuật toán trên máy tính
```

---

## 3. Bảng Nối Dây Chuẩn (Pinout) & An Toàn Nguồn

Toàn bộ các file trong `Code/Chang_1/` dùng chung **một sơ đồ chân duy nhất** nên bạn chỉ cần đấu dây 1 lần, không cần tháo lắp lại khi chuyển từ bước test sang chạy mê cung.

| Cụm linh kiện | Tín hiệu / Chân | ESP32 GPIO | Nguồn & Ghi chú |
|---|---|---|---|
| **TB6612FNG** | `VM` | — | **Chỉ nhận `6.0V` từ mạch Buck** (tối đa `7.4V` cho motor 6V, **không nối vào ESP32**) |
| | `VCC` / `GND` | `3V3` / `GND` | Logic `3.3V`, nối **GND chung** toàn mạch |
| | `STBY` | `GPIO 13` | `HIGH` = cho phép driver hoạt động |
| | `PWMA` / `AIN1` / `AIN2` | `25` / `26` / `27` | Kênh A — Motor **Trái** (`AO1`, `AO2`) |
| | `PWMB` / `BIN1` / `BIN2` | `14` / `32` / `33` | Kênh B — Motor **Phải** (`BO1`, `BO2`) |
| **2× Encoder (GA12-N20)** | `VCC` / `GND` | `3V3` / `GND` | **Bắt buộc cấp `3.3V` (KHÔNG cấp 5V/6V!)** |
| | Motor Trái (A): `C1` / `C2` | `GPIO 18` / `19` | Ngắt Quadrature 4× |
| | Motor Phải (B): `C1` / `C2` | `GPIO 23` / `5` | Ngắt Quadrature 4× |
| **3× Laser VL53L0X** | `VCC` / `GND` | `3V3` / `GND` | Chung bus nguồn `3.3V` và `GND` |
| | `SDA` / `SCL` | `GPIO 21` / `22` | Chung bus I2C cho cả 3 cảm biến |
| | `XSHUT` Left | `GPIO 16` | Địa chỉ I2C được gán: `0x30` |
| | `XSHUT` Front | `GPIO 15` | Địa chỉ I2C được gán: `0x31` |
| | `XSHUT` Right | `GPIO 4` | Địa chỉ I2C được gán: `0x32` (**chân `GPIO1` trên mạch tím để trống**) |
| **Giao diện ESP32** | Nút `BOOT` / LED onboard | `GPIO 0` / `GPIO 2` | Dùng trong `esp32_maze_solver` |

> [!CAUTION]
> **5 LƯU Ý AN TOÀN BẮT BUỘC TRƯỚC KHI CẤP NGUỒN:**
> 1. Dùng đồng hồ vạn năng đo xác nhận ngõ ra mạch Buck đúng **`6.0V`** trước khi cắm vào chân `VM` của TB6612FNG.
> 2. Khi cắm cáp USB vào laptop để nạp code / xem Serial, chân **`VIN` trên ESP32 phải ĐỂ TRỐNG**.
> 3. Cấp **`3.3V`** (từ chân `3V3` của ESP32) cho `VCC` của TB6612FNG, `2× Encoder` và `3× VL53L0X`. Tuyệt đối không cấp `5V` vào encoder hay cảm biến.
> 4. Nối thông **GND chung** giữa: `Buck OUT-` ↔ `ESP32 GND` ↔ `TB6612FNG GND` ↔ `2× Encoder GND` ↔ `3× VL53L0X GND`.
> 5. **Kê hổng 2 bánh xe khỏi mặt bàn** trước khi bật nguồn `6.0V` và thử lệnh chạy motor.

---

## 4. Hướng Dẫn Cài Đặt & Sử Dụng Cho Thành Viên Nhóm

### Bước 1: Cài đặt công cụ trên máy tính

1. Cài đặt **Git**, **VS Code**, và extension **PlatformIO IDE** trong VS Code.
2. Cài driver USB-UART cho ESP32 nếu máy chưa nhận cổng COM (thường là **CP2102** hoặc **CH340**).
3. Clone repository về máy:
   ```bash
   git clone https://github.com/TranJakson/EE-Racing.git
   cd EE-Racing
   ```

> [!IMPORTANT]
> Khi mở bằng VS Code / PlatformIO, **hãy mở trực tiếp thư mục chứa file `platformio.ini`** (`Code/Chang_1/esp32_step1_motor_laser` hoặc `Code/Chang_1/esp32_maze_solver`), không mở thư mục gốc `Xe/` làm project PlatformIO để tránh lỗi nhận diện environment.

---

### Bước 2: Test phần cứng từng phần (`Code/Chang_1/esp32_step1_motor_laser`)

Mở thư mục `Code/Chang_1/esp32_step1_motor_laser` trong VS Code (hoặc `cd` vào thư mục này trong terminal PlatformIO). Trong `platformio.ini` có **3 môi trường (environment)** tương ứng với 3 bài test:

| Environment | File nguồn | Mục đích | Lệnh nạp & mở Serial (`115200` baud) |
|---|---|---|---|
| `test_tof` *(mặc định)* | `src/test_tof_only.cpp` | Chẩn đoán XSHUT/I2C & đọc 3× VL53L0X | `pio run -e test_tof -t upload && pio device monitor -b 115200` |
| `test_motor` | `src/test_motor_only.cpp` | Test 2× Motor + Encoder + đồng bộ 2 bánh | `pio run -e test_motor -t upload && pio device monitor -b 115200` |
| `esp32dev` | `src/main.cpp` | Test tích hợp Motor + Encoder + 3× Laser | `pio run -e esp32dev -t upload && pio device monitor -b 115200` |

*(Trong VS Code, bạn cũng có thể chọn tên env ở thanh trạng thái dưới cùng `Switch PlatformIO Project Environment` rồi bấm nút **Upload** `→` và **Serial Monitor** `🔌`.)*

#### A. Lệnh Serial trong `test_tof` (Test 3× Laser VL53L0X)
- `t` hoặc `r`: Chạy lại 4 bước chẩn đoán XSHUT + quét I2C & khởi tạo lại 3 cảm biến (`0x30`, `0x31`, `0x32`).
- `s`: Quét địa chỉ I2C đang phản hồi trên bus.
- `1` / `4`: Đổi tốc độ I2C sang `100 kHz` (ổn định trên breadboard) / `400 kHz` (tốc độ cao) và khởi tạo lại.
- `v`: Tạm dừng / bật lại chế độ in liên tục mỗi `200 ms`.
- `c`: Đọc và in khoảng cách 1 lần duy nhất (`L`, `F`, `R` theo `mm` và cờ tường `W` nếu `<= 120 mm`).
- `h`: Hiện lại menu hướng dẫn.

#### B. Lệnh Serial trong `test_motor` (Test Motor + Encoder độc lập)
*Lưu ý: Gõ lệnh và nhấn **Enter** (`monitor_eol = LF`). Riêng phím **`x`** có tác dụng phanh khẩn cấp ngay lập tức.*
- `R 10` / `L 5` / `B 3`: Cho Motor **Phải** (`R`), **Trái** (`L`), hoặc **Cả hai** (`B`) quay đúng số vòng chỉ định rồi tự giảm tốc và phanh dừng (số âm như `R -2` để quay ngược).
- `m 180`: Cho cả 2 bánh chạy thẳng đúng `180 mm` (1 ô mê cung) có bù đồng bộ 2 bánh (`SYNC_KP = 0.60`).
- `w` / `s` / `x`: Chạy liên tục tiến / lùi / **phanh khẩn cấp**.
- `a` / `b` / `d`: Chọn motor cho lệnh `w`/`s`: `a` = Trái (A), `b` = Phải (B), `d` = Cả hai (A+B).
- `+` / `-` hoặc `pwm 140`: Tăng/giảm PWM từng nấc `20` hoặc đặt trực tiếp trong khoảng `60..185`.
- `z`: Reset cả 2 bộ đếm encoder về `0`.
- `p 3` / `p 7`: Đổi nhanh hệ số encoder (`3 PPR = 600 ticks/vòng`, `7 PPR = 1400 ticks/vòng` bánh xe).
- `v`: Bật/tắt in telemetry liên tục (mặc định chỉ in khi bánh đang quay).

#### C. Lệnh Serial trong `esp32dev` (Test tích hợp Motor + Encoder + Laser)
- `w` / `s` / `x`: Tiến / Lùi / Phanh dừng.
- `+` / `-`: Tăng/giảm PWM `20` (`60..185`).
- `1`: Chạy đúng **1 vòng bánh xe** (`138.2 mm`) và tự dừng bằng encoder.
- `r`: Reset encoder về `0`.
- `a` / `b` / `d`: Chọn Motor A (mặc định) / Motor B / Cả hai (A+B).
- `h`: Hiện menu.

#### Cách kiểm tra nhanh CPR của Encoder (`7 PPR` vs `3 PPR`)
1. Reset encoder về `0` (`z` ở `test_motor` hoặc `r` ở `esp32dev`).
2. Xoay tay bánh xe đúng **1 vòng tròn (360°)** (hoặc gửi lệnh `R 1` / `1`).
3. Nếu đọc được khoảng **`~1400` ticks** → `7 PPR` là chính xác. Nếu đọc được khoảng **`~600` ticks** → sửa `ENCODER_PPR_MOTOR = 3.0f` trong `include/config.h` (và `src/main.cpp`).
4. Nếu bánh quay tiến nhưng ticks bị âm → đổi `ENC_*_INVERT = true`. Nếu motor quay ngược chiều → đổi `MOTOR_*_INVERT = true`.

---

### Bước 3: Chạy Giải Mê Cung Flood-Fill (`Code/Chang_1/esp32_maze_solver`)

Mở thư mục `Code/Chang_1/esp32_maze_solver` trong VS Code, nạp code và mở Serial Monitor:

```bash
cd Code/Chang_1/esp32_maze_solver
pio run -t upload
pio device monitor -b 115200
```

#### Quy trình hiệu chỉnh bắt buộc trước khi thả vào mê cung
Gửi lần lượt các lệnh sau qua Serial Monitor (`115200` baud):
1. **`t` (Kiểm tra chiều Motor):** Quay bánh Trái `0.5s` rồi bánh Phải `0.5s`. Nếu bánh nào quay lùi, đổi `LEFT_MOTOR_INVERT` hoặc `RIGHT_MOTOR_INVERT` thành `true` trong [`include/config.h`](Code/Chang_1/esp32_maze_solver/include/config.h).
2. **`e` (Kiểm tra Encoder):** Đẩy xe tiến tới bằng tay; cả 2 encoder phải tăng số **dương** (nếu âm thì đảo `LEFT_ENC_INVERT` / `RIGHT_ENC_INVERT`). Kiểm tra 1 vòng bánh ≈ `1400` ticks (hoặc `600` ticks).
3. **`l` (Kiểm tra 3× VL53L0X):** Đặt xe vào giữa ô mê cung, kiểm tra khoảng cách `L`, `F`, `R` và cờ tường `(W)`. Điều chỉnh `WALL_DETECT_FRONT_MM`, `WALL_DETECT_SIDE_MM`, `TARGET_SIDE_WALL_MM` trong `config.h` nếu kích thước ô khác `180 mm`.
4. **`2` / `3` / `4` (Hiệu chỉnh góc quay):** Đo thực tế khoảng cách tâm 2 bánh xe và cập nhật `TRACK_WIDTH_MM` trong `config.h` (mặc định `100.0 mm`). Thử quay phải 90° (`2`), quay trái 90° (`3`), quay 180° (`4`); tinh chỉnh `TURN_SCALE_FACTOR` nếu xe quay bị thiếu hoặc lố góc.
5. **`1` (Chạy thẳng 1 ô):** Xe chạy thẳng `CELL_SIZE_MM` (`180 mm`) và dừng. Kiểm tra xe dừng đúng tâm ô kế tiếp.

#### Chạy giải mê cung (Search Run → Speed Run)
- Đặt xe ở ô xuất phát `(0, 0)` hướng **Bắc (North)**.
- **Search Run:** Gửi lệnh `s` qua Serial **hoặc** bấm nút **BOOT (`GPIO 0`)** trên board ESP32. Xe sẽ dùng thuật toán **Flood-Fill** dò đường tới đích trung tâm `(3,3)..(4,4)`, tự động tìm đường quay về `(0,0)` và xoay mặt về hướng Bắc.
- **Speed Run:** Sau khi quay về `(0,0)` (đèn LED xanh dương trên board nháy nhanh báo `STATE_READY_SPEED_RUN`), gửi lệnh `f` **hoặc** bấm nút **BOOT** lần nữa để xe chạy tốc độ cao (`SPEED_RUN_PWM = 175`) theo đường ngắn nhất đã lưu.
- **Lệnh khác:** `m` (in bản đồ ASCII & khoảng cách Flood-Fill), `r` (reset bản đồ về `(0,0)`), `h` (hiện menu).

#### Ý nghĩa đèn LED trạng thái (`GPIO 2` trên ESP32)
- **Nháy chậm (`~700 ms`):** `STATE_IDLE` — Đang chờ lệnh hoặc chờ bấm nút `BOOT`.
- **Nháy nhanh (`~200 ms`):** `STATE_READY_SPEED_RUN` — Đã dò xong bản đồ, sẵn sàng Speed Run.
- **Sáng liên tục:** Đang thực hiện `Search Run` hoặc `Speed Run`.

#### Chạy Unit Test thuật toán Flood-Fill trên máy tính (không cần cắm ESP32)
```bash
cd Code/Chang_1/esp32_maze_solver
pio test -e native
```

---

## 5. Xử Lý Lỗi Thường Gặp (Troubleshooting)

| Hiện tượng | Nguyên nhân thường gặp | Cách khắc phục |
|---|---|---|
| `[PROBE] ... NOT FOUND` hoặc báo `VL53L1X` | Lỏng dây I2C/XSHUT, cắm nhầm chân `GPIO1` trên mạch tím, hoặc mua nhầm module VL53L1X | Kiểm tra lại `SDA=21`, `SCL=22`, `XSHUT L=16 / F=15 / R=4`; để trống `GPIO1`; hạ I2C xuống `100 kHz` (bấm `1` trong `test_tof`) |
| `[WARN] Van thay thiet bi du XSHUT=LOW` | Dây `XSHUT` chưa cắm đúng GPIO hoặc bị chạm nguồn `3.3V` | Kiểm tra lại dây `XSHUT` của cả 3 cảm biến theo bảng chân |
| Motor không quay hoặc quay giật cục | Quên nối **GND chung**, chưa cấp `6.0V` vào `VM`, hoặc `STBY` chưa nối `GPIO 13` | Đo lại `VM = 6.0V`, kiểm tra `GND` nối thông giữa Buck – ESP32 – TB6612FNG |
| Encoder không nhảy số / báo `STALL_TIMEOUT` | Cấp nhầm `5V` làm hỏng Hall hoặc lỏng dây `C1/C2` / quên cấp `3.3V` cho encoder | Kiểm tra `VCC` encoder nối `3V3`, kiểm tra dây `18/19` (Trái) và `23/5` (Phải) |
| Bánh chạy đúng 1 vòng nhưng báo sai số vòng | Sai hệ số `PPR` (`3 PPR` vs `7 PPR`) | Xoay tay 1 vòng để kiểm tra số ticks (`~600` hay `~1400`), đổi `p 3` hoặc `p 7` |
| Không nạp được code (`Failed to connect to ESP32`) | Cổng COM đang bị Serial Monitor chiếm, thiếu driver, hoặc board chưa vào chế độ nạp | Đóng Serial Monitor trước khi Upload; giữ nút **BOOT** trên ESP32 khi thấy dòng `Connecting...` |

