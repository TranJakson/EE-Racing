# HỒ SƠ THIẾT KẾ CHI TIẾT: COMBO 1 – TỐI ƯU CHIẾN THUẬT ALL-IN KHẢI HOÀN
**Dự án:** Robot Cuộc thi Robocon 2026 – *“Trường Sơn Huyền Thoại – Mùa Hoa Khải Hoàn”*  
**Đơn vị tổ chức:** Khoa Điện – Điện tử, Trường ĐH Quốc tế – ĐHQG TP.HCM  
**Mục tiêu thiết kế:** Tập trung 100% vào **Chiến thắng tuyệt đối Khải Hoàn** trong thời gian ngắn nhất ($\le 40\text{ giây}$), triệt tiêu rủi ro hỏng hóc cơ khí, tối ưu lực kéo leo dốc và tranh chấp hợp lệ.

---

## MỤC LỤC
1. [Chiến Lược Tác Chiến: Speedrun Khải Hoàn & Phân Tích Sa Bàn](#1-chiến-lược-tác-chiến-speedrun-khải-hoàn--phân-tích-sa-bàn)
2. [Xe 1 (Robot Tự Động – Ý Tưởng 1.1): Vượt Mê Cung & Dò Line Siêu Ổn Định](#2-xe-1-robot-tự-động--ý-tưởng-11-vượt-mê-cung--dò-line-siêu-ổn-định)
3. [Xe 2 (Robot Thủ Công – Ý Tưởng 2.2): 4WD Mũi Nêm Vát & Càng Chữ V Leo Dốc Ramp](#3-xe-2-robot-thủ-công--ý-tưởng-22-4wd-mũi-nêm-vát--càng-chữ-v-leo-dốc-ramp)
4. [Cơ Chế Bàn Giao Hoa Trọng Lực (Gravity Docking) Siêu Tốc (2 Giây)](#4-cơ-chế-bàn-giao-hoa-trọng-lực-gravity-docking-siêu-tốc-2-giây)
5. [Sơ Đồ Kết Nối Điện & Quản Lý Nguồn 16V (Pin LiPo 4S)](#5-sơ-đồ-kết-nối-điện--quản-lý-nguồn-16v-pin-lipo-4s)
6. [Bộ Thông Số Chuẩn Hóa Phục Vụ Dựng 3D & Mô Phỏng Vật Lý (YAML)](#6-bộ-thông-số-chuẩn-hóa-phục-vụ-dựng-3d--mô-phỏng-vật-lý-yaml)

---

## 1. CHIẾN LƯỢC TÁC CHIẾN: SPEEDRUN KHẢI HOÀN & PHÂN TÍCH SA BÀN

```
+========================================================================================================+
|                                    TỔNG THỂ HÀNH TRÌNH SPEEDRUN                                       |
|                                                                                                        |
| [XUẤT PHÁT] ---> [CHẶNG 1: MÊ CUNG] ---> [CHẶNG 2: LINE] ---> [FINISH ZONE]                             |
| (Xe 1 mang hoa)   (Cầu, Dốc, Hầm)         (Ziczac, Nét đứt)    (Dừng 100% & Bật Đèn Đỏ)                |
|                                                                      |                                 |
|                                                     [BÀN GIAO HOA 2s]                                  |
|                                                     (Xe 2 rút hoa)   |                                 |
|                                                                      v                                 |
| [THẮNG TUYỆT ĐỐI] <--- [CẮM HOA VÀO CÚP] <--- [TẦNG LỬNG] <--- [LEO DỐC RAMP] (Xe 2 bứt tốc 4WD)       |
+========================================================================================================+
```

### 1.1. Tại sao Combo 1 có tỷ lệ vô địch cao nhất?
1. **Thắng tuyệt đối không phụ thuộc điểm số:** Theo Điều 27 & 29 Rulebook, khi Hoa Khải Hoàn được đặt hợp lệ vào Đài Khải Hoàn, trận đấu kết thúc ngay lập tức. Mọi điểm số đối phương tích lũy ở Chặng 3 (10đ, 15đ, 25đ) đều bị vô hiệu hóa.
2. **Khai thác con dốc (Ramp) sa bàn:** Sa bàn thiết kế một con dốc thoai thoải dẫn thẳng lên tầng lửng (*Upper Terrace*) phía sau dãy bục điểm, nơi đặt cúp Khải Hoàn. Xe 2 phi thẳng lên dốc thì đài Khải Hoàn nằm ngang tầm sàn, **loại bỏ hoàn toàn nhu cầu làm cánh tay vươn cao $35\text{cm}$ hay thang nâng phức tạp**.
3. **Cơ khí tối giản = Độ tin cậy tối đa:** Không có khớp trượt, không có xích kéo, không có cơ cấu đa bậc tự do dễ kẹt hay gãy khi va chạm.
4. **Thời gian hoàn thành ước tính (Timeline thực tế):**
   * $0 - 15\text{s}$: Xe 1 vượt mê cung, leo dốc, chui hầm (Chặng 1).
   * $15 - 28\text{s}$: Xe 1 bám line thẳng, vượt vạch đứt, ziczac và dừng tại Finish Zone (Chặng 2).
   * $28 - 30\text{s}$: Xe 2 tiếp cận, luồn càng chữ V nhấc Hoa Khải Hoàn ($2\text{s}$).
   * $30 - 37\text{s}$: Xe 2 đạp ga tối đa, ủi qua chướng ngại vật/chân dốc, leo Ramp lên tầng lửng cắm hoa.
   * **Tổng thời gian: $\approx 35 - 38\text{ giây}$** (trong tổng quỹ thời gian $180\text{ giây}$).

---

## 2. XE 1 (ROBOT TỰ ĐỘNG – Ý TƯỞNG 1.1): VƯỢT MÊ CUNG & DÒ LINE SIÊU ỔN ĐỊNH

> **Vai trò:** Vận chuyển Hoa Khải Hoàn an toàn từ vạch xuất phát, tự hành vượt Chặng 1 và Chặng 2, dừng khựng chuẩn xác tại Finish Zone để bàn giao hoa.

```text
               MẶT BẰNG XE 1 (120 x 120 mm)
               
                 [US-100 Siêu Âm Ngẩng 10°]
                 [ToF Trước VL53L0X (0°)]
               +---------------------------+
               |   [LED 1W]     [LED 1W]   |
               |     [Mảng Line 8 Mắt]     |
[ToF Trái] <---|                           |---> [ToF Phải]
(VL53L0X)      | [Bánh Ø43]     [Bánh Ø43] |     (VL53L0X)
               |  (JGA25)         (JGA25)  |
               |    [Pack LiPo 4S 16V]     |
               |     [Buck 5V] [ESP32]     |
               |      [Dual DRV8871]       |
               |   [Bi Lăn Caster Sau]     |
               | [Đài Giữ Hoa Khe Chữ U]   |
               +---------------------------+
```

### 2.1. Khung xe (Chassis) & Kích thước
* **Kích thước bao:** **$120\text{ mm} \times 120\text{ mm} \times 85\text{ mm}$** (Dài $\times$ Rộng $\times$ Cao). 
  * *Lợi thế:* Nhỏ hơn một nửa so với giới hạn $250\text{ mm}$ của BTC. Bề rộng lọt lòng chỉ $12\text{ cm}$ cho phép xe chạy giữa làn mê cung rộng $\sim 30 - 40\text{ cm}$ với biên an toàn mỗi bên $> 10\text{ cm}$, không bao giờ quẹt đuôi vào vách.
* **Cấu hình truyền động:** 2WD vi sai trung tâm + 02 bi lăn thép (*Ball Caster $\varnothing 12\text{ mm}$*) đặt trước và sau.
* **Bánh xe chủ động:** 02 bánh cao su đúc mềm $\varnothing 43\text{ mm}$, bề rộng lốp $18\text{ mm}$, đùm nhôm siết ốc chí D-shaft $4\text{ mm}$. Khoảng cách 2 vệt bánh (*Track Width*): **$108\text{ mm}$**.
* **Khoảng sáng gầm (Ground Clearance):** **$12\text{ mm}$**. Mũi xe và đuôi xe được vát xéo góc thoát **$30^\circ$** $\rightarrow$ Leo dốc cầu $15^\circ - 20^\circ$ mượt mà, không cạ bụng.
* **Vật liệu:** Tấm đáy phíp sợi thủy tinh FR4 hai lớp dày $2.0\text{ mm}$ (vừa chịu lực vừa làm mạch in tích hợp đường nguồn lớn) + trụ đồng lục giác M3. Khối lượng khung: $\approx 210\text{ g}$. Tổng khối lượng toàn xe (gồm pin): $\approx \mathbf{1.0\text{ kg}}$.

### 2.2. Động cơ (Motor): 2x JGA25-370 Kim Loại Có Encoder (12V)
* **Thông số kỹ thuật định lượng:**
  * Điện áp danh định: $12\text{V}$ (chạy qua Driver nguồn $16\text{V}$ khống chế PWM max $75\%$).
  * Hộp giảm tốc kim loại: Tỉ số truyền $1:34$ (hoặc $1:45$).
  * Đĩa Encoder: Hall từ tính 11 xung/vòng (PPR) trên trục motor $\rightarrow$ Sau hộp số đạt $11 \times 34 = 374\text{ xung/vòng}$ bánh xe.
* **Mô-men xoắn (Torque):**
  * Mô-men định mức: **$2.5\text{ kg}\cdot\text{cm}$** ($0.245\text{ N}\cdot\text{m}$) / motor $\rightarrow$ Tổng 2 motor đạt **$5.0\text{ kg}\cdot\text{cm}$**.
  * Mô-men kẹt (Stall Torque): **$6.5\text{ kg}\cdot\text{cm}$** ($0.637\text{ N}\cdot\text{m}$) / motor.
  * *Tính toán lực kéo khi leo dốc $20^\circ$:* Xe $1.0\text{ kg}$, $F_{keo\_can} = P \cdot \sin(20^\circ) + F_{ms} \approx 1.0 \times 9.81 \times 0.342 + 0.8\text{ N} \approx 4.15\text{ N}$. Cần mô-men: $T = F \times R = 4.15 \times 0.0215 \approx 0.089\text{ N}\cdot\text{m} \approx 0.91\text{ kg}\cdot\text{cm}$. Với tổng mô-men $5.0\text{ kg}\cdot\text{cm}$, hệ số an toàn **$S_f = 5.5$**, xe leo dốc cầu Chặng 1 cực khỏe mà không hề sụt tốc độ.
* **Tốc độ vòng xoay (RPM):** **$380\text{ RPM}$** không tải tại 12V. Vận tốc lý thuyết: $v = \pi \times 0.043 \times \frac{380}{60} \approx 0.85\text{ m/s}$. Tốc độ hành trình tối ưu khi bám line: **$0.55 - 0.65\text{ m/s}$**.
* **Dòng điện tiêu thụ:**
  * Dòng không tải: $0.08\text{ A}$ / motor.
  * Dòng tải định mức: **$0.45\text{ A}$** / motor (tổng 2 motor $\approx 0.9\text{ A}$).
  * Dòng kẹt (Stall Current): **$2.2\text{ A}$** / motor.
* **Khối lượng motor:** **$95\text{ g}$** / motor $\times 2 = \mathbf{190\text{ g}}$.

### 2.3. Mạch Driver Động Cơ: 02x Module DRV8871 (Chịu 45V)
* **Tại sao bắt buộc chọn DRV8871?** Pin LiPo 4S sạc đầy đạt **$16.8\text{V}$**. Mạch TB6612FNG chỉ chịu tối đa $15\text{V}$ (cháy nổ ngay). Mạch L298N sụt áp $2\text{V}$, tỏa nhiệt lớn làm pin nhanh cạn.
* **Thông số DRV8871:**
  * Điện áp hoạt động: $6.5\text{V} - 45\text{V}$ (chạy $16.8\text{V}$ cực kỳ an toàn, có biên dự phòng áp dội ngược lớn).
  * Dòng điện: Định mức $2.0\text{ A}$, đỉnh **$3.6\text{ A}$**, nội trở MOSFET thấp ($R_{DS(on)} = 365\text{ m}\Omega$).
  * Tần số điều xung PWM: Lên đến $100\text{ kHz}$ (êm ái, đáp ứng tức thời).
  * Kích thước board: $20\text{ mm} \times 25\text{ mm}$, tích hợp sẵn cảm biến ngắt quá dòng và quá nhiệt.

### 2.4. Hệ thống nguồn 16V & Mạch hạ áp
* **Pin:** 01 Pack **LiPo 4S 14.8V – 1300mAh đến 1500mAh – 45C/75C** (dòng xả liên tục tới $60\text{A}$, nặng $\approx 150\text{ g}$).
* **Phân phối nguồn:**
  * Đường động lực: $16\text{V}$ trực tiếp vào chân VM của 2 module DRV8871.
  * Đường điều khiển: Mạch Buck DC-DC **MP1584EN** (hoặc XL4015) hạ áp $16\text{V} \rightarrow \mathbf{5.0\text{V} / 3\text{A}}$ cấp nguồn cho vi điều khiển ESP32 / STM32F103, 3 cảm biến ToF, 1 cảm biến siêu âm, mảng dò line và đèn LED.

### 2.5. Thuật toán điều khiển $\rightarrow$ Cảm biến & Đèn sáng
* **Hệ thống cảm biến:**
  * **01 Siêu âm US-100 (hoặc HC-SR04P 3.3-5V):** Đặt ở mũi xe, ngẩng lên $+10^\circ$, tầm quét $2\text{ cm} - 2.5\text{ m}$ để phát hiện sớm vách chắn cao và nóc hầm.
  * **03 Laser ToF VL53L0X (hoặc VL53L1X):** Phát tia laser hồng ngoại $940\text{ nm}$, đo khoảng cách theo thời gian bay của photon. Bố trí: **1 Trước ($0^\circ$), 1 Trái ($+90^\circ$), 1 Phải ($-90^\circ$)**. Không bị nhiễu góc nghiêng như siêu âm, đo chính xác từng mm để giữ xe luôn chạy giữa làn mê cung.
  * **01 Mảng dò line 8 mắt (QTR-8A hoặc TCRT5000 8 kênh):** Bố trí thành hàng ngang sát đất ($5 - 8\text{ mm}$) ngay dưới mũi xe, bề rộng quét $75\text{ mm}$.
  * **02 Encoder kênh A-B:** Đọc vận tốc và quãng đường thực tế từng bánh.
* **Hệ thống Đèn sáng:**
  * **02 LED siêu sáng trắng 1W (High-CRI):** Gắn chúc xuống sàn $60^\circ$ ngay trước thanh dò line $\rightarrow$ Triệt tiêu hoàn toàn hiện tượng sụt độ tương phản khi xe chui vào hầm tối hoặc bị sấp bóng đèn hội trường.
  * **01 LED RGB WS2812B báo trạng thái:** Xanh dương = Chạy mê cung; Xanh lá = Bám line; Đỏ = Đã dừng Finish Zone, sẵn sàng bàn giao hoa.
* **Thuật toán chi tiết:**
  1. *Chặng 1 (Mê cung):* Thuật toán **PID bám tường trung tâm (Center Wall-Following)**:
     $$e_{maze} = D_{left} - D_{right}$$
     Nếu cả 2 bên đều có tường: $u = K_p \cdot e_{maze} + K_d \cdot \frac{de}{dt}$ điều khiển vi sai 2 bánh giữ $e_{maze} \approx 0$.
     Khi gặp ngã rẽ (ToF Trước $< 12\text{ cm}$): Xe tự động quay $90^\circ$ tại chỗ bằng khóa xung Encoder theo **Quy tắc bàn tay phải (Right-Hand Rule)**.
  2. *Chuyển tiếp Chặng 1 $\rightarrow$ 2:* Mảng line 8 mắt quét được dải màu đen ngang (*Start Zone*) liên tục $> 60\text{ ms}$ $\rightarrow$ Chuyển cờ trạng thái `STATE_LINE`.
  3. *Chặng 2 (Dò line ziczac & vạch đứt):*
     * Vị trí line tính bằng trọng số: $Pos = \frac{\sum_{i=1}^{8} (i \times 1000 \times S_i)}{\sum S_i}$ với $e = Pos - 4500$.
     * Điều khiển động cơ qua **PID**: $V_L = V_{base} + u$, $V_R = V_{base} - u$.
     * *Vượt vạch đứt:* Khi $8/8$ mắt đều đọc nền trắng (mất line đột ngột), kích hoạt **Dead-Reckoning**: Giữ nguyên góc lái hiện tại, chạy thẳng bằng khóa tỉ số 2 Encoder một đoạn đúng $12\text{ cm}$ để bắt lại đoạn line tiếp theo.
     * *Nhận diện đích Finish Zone:* Khi $8/8$ mắt đồng loạt đọc màu ĐEN kéo dài $> 100\text{ ms}$ $\rightarrow$ Kích hoạt **Active Braking** (ngắn mạch 2 cực motor qua driver) dừng khựng xe lại, bật đèn LED Đỏ xác nhận.

---

## 3. XE 2 (ROBOT THỦ CÔNG – Ý TƯỞNG 2.2): 4WD MŨI NÊM VÁT & CÀNG CHỮ V LEO DỐC RAMP

> **Vai trò:** Khi Xe 1 hoàn thành và dừng lại $\rightarrow$ Xe 2 lao tới đưa càng chữ V đón lấy Hoa Khải Hoàn $\rightarrow$ Bứt tốc 4WD leo dốc Ramp lên tầng lửng $\rightarrow$ Đặt hoa vào cúp Khải Hoàn để **thắng tuyệt đối**. Trong trường hợp đối phương tranh chấp ở chân dốc, mũi nêm vát thép sẽ húc luồn gầm vô hiệu hóa lực bám đối thủ.

```text
               MẶT BẰNG XE 2 (150 x 130 mm)

                     [Mũi Nêm Vát Thép 30°]
                     \____________________/
                   +------------------------+
  [Bánh Cao Su Gai]| [Càng Đón Hoa Chữ V]   |[Bánh Cao Su Gai]
   (Ø65mm bám sàn) |  (Servo DS3218 Nâng)   | (Ø65mm bám sàn)
                   |  Khung Thép/Nhôm 2.5mm |
   [PG28/JGB37]    |                        |  [PG28/JGB37]
   (Momen 5kg.cm)  |  [02x Driver BTS7960]  |  (Momen 5kg.cm)
                   |  (Chịu 27V, Dòng 43A)  |
                   |   [Pack Pin LiPo 4S]   |
                   |   (Nằm bệt sát đáy xe) |
   [PG28/JGB37]    |   [ESP32 / RC Receiver]|  [PG28/JGB37]
  [Bánh Cao Su Gai]|   [Buck 5V] [Buck 7.4V]| [Bánh Cao Su Gai]
                   +------------------------+
                   [US-100 Siêu Âm Mặt Sau]
```

### 3.1. Khung xe (Chassis) & Kết cấu Mũi Nêm Vát Thép
* **Kích thước bao:** **$150\text{ mm} \times 130\text{ mm} \times 110\text{ mm}$** (Dài $\times$ Rộng $\times$ Cao). 
* **Thiết kế Mũi Nêm Vát Thép ($30^\circ$ Wedge Bumper – Tuyệt kỹ tranh chấp hợp lệ):**
  * Tấm thép chấn/nhôm hợp kim $1.5\text{ mm}$ vát nghiêng góc **$30^\circ$** gắn cố định ở đầu xe. Mép dưới lưỡi nêm cách mặt sân chỉ **$2.5\text{ mm}$**.
  * **Cơ chế áp đảo vật lý:** Khi hai xe lao vào đối đầu nhau ở chân dốc Ramp, mũi nêm của Xe 2 sẽ **chui tọt vào đáy gầm xe đối phương**, đội bổng 2 bánh trước của đối phương lên không trung. Khi đối phương bị nhấc hổng bánh, lực ma sát bánh xe của họ bằng $0$ (quay tít vô hại), Xe 2 chỉ việc đạp ga ủi đối thủ dạt sang một bên để mở đường leo dốc! *Hành vi này hoàn toàn hợp lệ theo Điều 26 (tranh chấp tự nhiên theo quán tính, không hề dùng cơ cấu kẹp khóa giữ xe bạn).*
* **Hệ thống dẫn động:** **4WD (4 bánh xe chủ động độc lập)**.
  * Bánh xe: 04 bánh cao su đặc có gai mềm chống trượt đường kính **$\varnothing 65\text{ mm}$**, bản rộng $26\text{ mm}$, hệ số ma sát với sàn bạt/sơn **$\mu \approx 0.85$** (bám gấp đôi bánh Mecanum trơn).
* **Vật liệu & Khối lượng:** Khung nhôm hộp dày $2.5\text{ mm}$, đế pin hạ bệt sát đáy tạo trọng tâm siêu thấp ($z_{com} = 38\text{ mm}$). Khối lượng toàn xe đạt **$\approx 1.85 - 2.0\text{ kg}$** (khối lượng lớn giúp tăng cực đại áp lực vuông góc $N$, tối đa hóa lực đẩy ma sát $F_{ms} = \mu \cdot N \approx 16.5\text{ N}$).

### 3.2. Động cơ (Motor): 04x JGB37-520 (hoặc PG28-395) Bánh Răng Thép
* **Thông số kỹ thuật:**
  * Loại motor: 04 Motor DC giảm tốc bánh răng hành tinh/thép **JGB37-520 12V** (tỉ số truyền $1:45$).
  * **Mô-men xoắn (Torque):**
    * Định mức: **$5.0\text{ kg}\cdot\text{cm}$** ($0.49\text{ N}\cdot\text{m}$) / motor $\rightarrow$ **Tổng 4 bánh đạt $20.0\text{ kg}\cdot\text{cm}$** ($1.96\text{ N}\cdot\text{m}$).
    * Mô-men kẹt cực đại: $> 12.0\text{ kg}\cdot\text{cm}$ / motor $\rightarrow$ **Tổng lực đẩy kẹt đạt tới $\sim 48\text{ kg}\cdot\text{cm}$**.
    * Lực kéo tiếp tuyến tại bánh xe: $F_{day} = \frac{1.96\text{ N}\cdot\text{m}}{0.0325\text{ m}} \approx \mathbf{60.3\text{ N}}$ (tương đương sức ủi một vật thể nặng $6\text{ kg}$). Mọi đối thủ dùng motor nhẹ N20 hoặc bánh Mecanum đều bị ủi bay!
  * **Tốc độ vòng xoay (RPM):** **$220\text{ RPM}$** tại 12V $\rightarrow$ Vận tốc tịnh tiến: $v = \pi \times 0.065 \times \frac{220}{60} \approx \mathbf{0.75\text{ m/s}}$. Xe vượt qua chiều dài con dốc $1.5\text{ m}$ chỉ trong chưa đầy **$2.0\text{ giây}$**.
  * **Dòng điện tiêu thụ:** Dòng không tải $0.15\text{ A}$ | Dòng tải định mức **$0.8\text{ A}$** / motor (tổng 4 motor $\approx 3.2\text{ A}$) | Dòng kẹt đối đầu cực đại **$4.5\text{ A}$** / motor (tổng $\approx 18\text{ A}$).
  * **Cân nặng:** $150\text{ g}$ / motor $\times 4 = \mathbf{600\text{ g}}$.

### 3.3. Mạch Driver Động Cơ: 02x Module BTS7960 (IBT-2) Cực Khỏe
* **Thông số chịu tải:**
  * Điện áp hoạt động: $6\text{V} - \mathbf{27\text{V}}$ (hoàn toàn bền bỉ ở $16.8\text{V}$).
  * Dòng điện tải danh định: **$43\text{ A}$** liên tục (tích hợp khối nhôm tản nhiệt dày).
  * Điều khiển: 01 module lái 2 bánh Trái (nối song song), 01 module lái 2 bánh Phải (nối song song) theo kiểu **Skid-Steer (Xe tăng)**. Không bao giờ lo cháy driver dù kẹt bánh ủi đối phương kịch liệt.

### 3.4. Hệ thống nguồn 16V & Hạ áp công suất cao
* **Pin:** 01 Pack **LiPo 4S 14.8V – 2600mAh – 50C** (hoặc pack đóng 8 cell 18650 Li-ion **Sony VTC6 4S2P**, dòng xả $60\text{A}$, dung lượng $6000\text{mAh}$).
* **Phân phối nguồn:**
  * Đường động lực: $16\text{V}$ vào 2 driver BTS7960 qua cầu chì nhiệt $30\text{ A}$.
  * Mạch Buck 1: $16\text{V} \rightarrow \mathbf{5.0\text{V} / 3\text{A}}$ nuôi ESP32 và mạch thu sóng tay cầm không dây.
  * Mạch Buck 2: $16\text{V} \rightarrow \mathbf{7.4\text{V} / 5\text{A}}$ cấp nguồn riêng cho Servo nhấc càng hoa DS3218.

### 3.5. Cơ cấu Càng Chữ V, Cảm biến & Đèn sáng
* **Cơ cấu càng đón và thả Hoa:**
  * Càng chữ V mở rộng bằng nhôm $2\text{ mm}$ gắn ở độ cao cách sàn $65\text{ mm}$.
  * Dẫn động bằng 01 Servo cốt kim loại **DS3218 ($20\text{ kg}\cdot\text{cm}$ ở 7.4V)**: Hành trình chỉ cần nâng lên $50\text{ mm}$ để rút hoa khỏi Xe 1, và khi tới đài Khải Hoàn, servo chỉ cần chúi càng xuống $30^\circ$ để thả hoa rơi vào cúp. Cơ cấu cực kỳ đơn giản, không thể kẹt!
* **Cảm biến hỗ trợ lái:**
  * **01 Cảm biến hồng ngoại tiệm cận (IR Proximity TCRT5000 / E18-D80NK):** Gắn ở đáy họng càng chữ V. Khi càng chữ V lồng ngập vào cuống Hoa Khải Hoàn $\rightarrow$ Cảm biến đóng tiếp điểm, gửi phản hồi rung về tay cầm hoặc bật đèn sáng rực.
  * **01 Cảm biến siêu âm US-100:** Gắn phía sau hỗ trợ căn lùi xe.
* **Hệ thống Đèn sáng:**
  * **02 Đèn LED pha 3W:** Rọi thẳng về phía trước soi sáng đường lên dốc Ramp và vị trí Đài Khải Hoàn.
  * **01 Dải LED chớp màu:** Nháy xanh báo hiệu đã bắt được hoa thành công.

---

## 4. CƠ CHẾ BÀN GIAO HOA TRỌNG LỰC (GRAVITY DOCKING) SIÊU TỐC (2 GIÂY)

> **Mục tiêu:** Không bắt người lái phải căn kẹp từng milimet. Hoạt động theo nguyên tắc tự định tâm bằng hình học (*Mechanical Self-Centering*).

```text
BƯỚC 1: XE 1 DỪNG VÀ GIỮ HOA BẰNG TỪ TÍNH     BƯỚC 2: XE 2 LAO ĐẾN LUỒN CÀNG CHỮ V
         [Hoa Khải Hoàn]                                     [Càng Chữ V Xe 2]
               ||                                                \         /
               || (Cuống Hoa Ø15mm)                               \_______/
          +----+----+                                                 ||
          |  ( N/S )| (Nam châm mini 5N)                              ||
    ======+=========+====== (Đuôi Xe 1)                               v
                                                   Luồn vào dưới đài hoa (dung sai ±20mm)

BƯỚC 3: NHẤC CÀNG VÀ BỨT TỐC (2 GIÂY)
    Xe 2 nâng càng 50mm -> Lực nhấc thắng lực hút nam châm -> Hoa trượt gọn vào lòng càng Xe 2!
    Đèn LED chớp xanh -> Xe 2 nhấn ga Turbo phi thẳng lên Ramp cắm hoa vào Cúp!
```

1. **Trên đuôi Xe 1:**
   * Đài giữ hoa có dạng ống trụ hở phía sau hình chữ U. 
   * Dưới đáy đài có 1 viên nam châm đất hiếm Neodymium mini lực hút nhẹ ($\sim 5\text{ N}$) hút dính nhẹ đế sắt dưới cuống hoa. Khi xe chạy lắc lư, vượt cầu, chui hầm, hoa không bao giờ bị rơi.
2. **Trên mũi Xe 2:**
   * Lắp 01 càng nĩa dạng **chữ V loe rộng miệng** (góc loe $45^\circ$, độ mở miệng $70\text{ mm}$).
   * Độ loe miệng này tạo ra dung sai lệch tâm cực lớn ($\pm 25\text{ mm}$): Người lái dù chạy hơi lệch tâm vẫn luồn trúng cuống hoa!
3. **Thao tác bàn giao:**
   * Xe 1 dừng lại Finish Zone $\rightarrow$ Bật đèn Đỏ.
   * Người lái Xe 2 điều khiển xe lao thẳng tới, cắm phập càng chữ V vào cuống hoa của Xe 1.
   * Nhấn nút nâng trên tay cầm $\rightarrow$ Servo DS3218 nhấc càng lên $50\text{ mm}$. Lực nâng của servo ($20\text{ kg}\cdot\text{cm}$) thắng nhẹ lực hút nam châm $5\text{ N}$, bốc bổng bông hoa sang Xe 2.
   * Cảm biến IR ở đáy càng xác nhận $\rightarrow$ Toàn bộ thao tác chỉ mất **$1.5 - 2\text{ giây}$**!

---

## 5. SƠ ĐỒ KẾT NỐI ĐIỆN & QUẢN LÝ NGUỒN 16V (PIN LIPO 4S)

### 5.1. Sơ đồ đấu nối Xe 1 (Robot Tự Động)
```text
[Pin LiPo 4S 14.8V-16.8V] 
   |
   +---> [Công Tắc Nguồn 15A] ---> [Cầu Chì 10A]
                                       |
          +----------------------------+----------------------------+
          | (16V Nguồn Động Lực)                                    | (16V Vào Buck)
          v                                                         v
   [Dual Driver DRV8871]                                   [Buck MP1584EN]
      |              |                                              |
      v              v                                              v (5.0V / 3A Cực Ổn Định)
  [JGA25 Trái]   [JGA25 Phải]                       +---------------+---------------+
                                                    |               |               |
                                                    v               v               v
                                              [ESP32 / MCU]    [3x ToF VL53]   [2x LED 1W]
                                                    |          [1x US-100]     [1x WS2812B]
                                                    |          [Mảng Line 8M]
                                                    +--------->[Encoder Đọc Vận Tốc]
```

### 5.2. Sơ đồ đấu nối Xe 2 (Robot Thủ Công 4WD Mũi Nêm)
```text
[Pin LiPo 4S 14.8V-16.8V / Li-ion 4S2P]
   |
   +---> [Cầu Dao Chịu Dòng 30A] ---> [Cầu Chì 25A]
                                          |
          +-------------------------------+-------------------------------+
          | (16V Động Lực Trực Tiếp)      | (16V Vào Buck 1)              | (16V Vào Buck 2)
          v                               v                               v
   [02x BTS7960 (IBT-2)]           [Buck LM2596/XL4015]            [Buck XL4016 Công Suất]
      |               |                   | (5.0V / 3A)                   | (7.4V / 5A)
      v               v                   v                               v
[2x Motor Trái] [2x Motor Phải]    [ESP32 / RC Receiver]           [Servo DS3218 Nhấc Càng]
 (JGB37-520)     (JGB37-520)       [Cảm Biến IR Càng Hoa]          [02x Đèn LED Pha 3W]
                                   [01x Siêu Âm Lùi]
```

---

## 6. BỘ THÔNG SỐ CHUẨN HÓA PHỤC VỤ DỰNG 3D & MÔ PHỎNG VẬT LÝ (YAML)

*Dưới đây là file cấu hình YAML chuẩn hóa toàn diện cho Combo 1. Bạn có thể sao chép trực tiếp để import vào môi trường mô phỏng (Gazebo / Webots / CoppeliaSim / URDF) hoặc làm dữ liệu đầu vào cho phần mềm thiết kế 3D (SolidWorks, Inventor):*

```yaml
simulation_metadata:
  competition: "Robocon_2026_TruongSonHuyenThoai"
  arena:
    dimensions_m: { length: 12.0, width: 4.5 }
    ramp_slope_deg: 18.5
    ramp_length_m: 1.60
    upper_terrace_height_m: 0.35
    tunnel_height_clearance_m: 0.22
    friction_coefficient_ground: 0.80
  power_bus:
    nominal_voltage_V: 14.8
    full_charge_voltage_V: 16.8
    cutoff_voltage_V: 13.2

combo_1_optimal_khai_hoan:
  robot_1_autonomous_idea_1_1:
    chassis:
      geometry: "box_with_angled_bevels"
      length_mm: 120.0
      width_mm: 120.0
      height_mm: 85.0
      ground_clearance_mm: 12.0
      approach_angle_deg: 30.0
      departure_angle_deg: 30.0
      total_mass_kg: 1.00
      center_of_mass_mm: { x: 0.0, y: 0.0, z: 32.0 }
      moment_of_inertia_kg_m2: { Ixx: 0.0018, Iyy: 0.0018, Izz: 0.0028 }

    drivetrain:
      type: "differential_2wd_mid_with_dual_casters"
      track_width_mm: 108.0
      driven_wheels:
        count: 2
        diameter_mm: 43.0
        width_mm: 18.0
        tire_material: "soft_neoprene_rubber"
        friction_coefficient_mu: 0.78
      support_casters:
        count: 2
        type: "stainless_steel_ball_caster"
        ball_diameter_mm: 12.0
        positions_mm:
          front_caster: [45.0, 0.0, -21.5]
          rear_caster:  [-45.0, 0.0, -21.5]

    actuators_drive:
      model: "JGA25-370_12V_metal_gear"
      count: 2
      gear_ratio: "1:34"
      rated_torque_Nm: 0.245 # 2.5 kg.cm
      stall_torque_Nm: 0.637 # 6.5 kg.cm
      no_load_rpm_12V: 380.0
      rated_current_A: 0.45
      stall_current_A: 2.20
      mass_each_g: 95.0
      encoder: { type: "magnetic_hall", ppr_motor: 11, ppr_wheel: 374 }

    motor_driver:
      model: "DRV8871_dual_modules"
      h_bridge_count: 2
      max_input_voltage_V: 45.0
      continuous_current_A: 2.0
      peak_current_A: 3.6
      pwm_carrier_freq_kHz: 20.0
      software_pwm_limit_ratio: 0.75 # Khống chế áp hiệu dụng ~12V

    sensors_and_lighting:
      ultrasonic:
        - name: "front_obstacle_ceiling_sensor"
          model: "US-100"
          position_mm: [58.0, 0.0, 60.0]
          orientation_deg: { yaw: 0.0, pitch: 10.0, roll: 0.0 }
          range_m: [0.02, 2.5]
          field_of_view_deg: 25.0
      ir_laser_tof:
        - name: "tof_front"
          model: "VL53L0X"
          position_mm: [60.0, 0.0, 35.0]
          orientation_deg: { yaw: 0.0, pitch: 0.0, roll: 0.0 }
          range_m: [0.03, 1.20]
        - name: "tof_left"
          model: "VL53L0X"
          position_mm: [15.0, 60.0, 35.0]
          orientation_deg: { yaw: 90.0, pitch: 0.0, roll: 0.0 }
          range_m: [0.03, 1.20]
        - name: "tof_right"
          model: "VL53L0X"
          position_mm: [15.0, -60.0, 35.0]
          orientation_deg: { yaw: -90.0, pitch: 0.0, roll: 0.0 }
          range_m: [0.03, 1.20]
      line_tracking_array:
        model: "QTR-8A_or_TCRT5000_8ch"
        channel_count: 8
        array_span_mm: 75.0
        pitch_between_sensors_mm: 9.5
        position_mm: [55.0, 0.0, 7.0] # 7mm cách mặt sân
      lighting:
        head_line_illuminator: { type: "2x_1W_HighCRI_White_LED", beam_angle_deg: 60.0 }
        status_indicator: { type: "1x_WS2812B_RGB" }

    flower_carrier_dock:
      type: "passive_U_slot_magnetic_dock"
      position_mm: [-48.0, 0.0, 70.0]
      retention_magnet: { type: "Neodymium_N35_disc", pull_force_N: 5.0 }

  robot_2_manual_idea_2_2:
    chassis:
      geometry: "wedge_front_skid_steer"
      length_mm: 150.0
      width_mm: 130.0
      height_mm: 110.0
      ground_clearance_mm: 14.0
      wedge_blade:
        front_lip_clearance_mm: 2.5
        wedge_angle_deg: 30.0
        blade_width_mm: 125.0
        material: "hard_aluminum_alloy_or_spring_steel"
      total_mass_kg: 1.90
      center_of_mass_mm: { x: 12.0, y: 0.0, z: 38.0 } # Dồn nhẹ về trước tăng độ đè nêm
      moment_of_inertia_kg_m2: { Ixx: 0.0035, Iyy: 0.0038, Izz: 0.0062 }

    drivetrain:
      type: "skid_steer_4wd"
      track_width_mm: 115.0
      wheelbase_mm: 95.0
      wheels:
        count: 4
        diameter_mm: 65.0
        width_mm: 26.0
        tire_material: "deep_tread_high_friction_rubber"
        friction_coefficient_mu: 0.85

    actuators_drive:
      model: "JGB37-520_12V_planetary_metal"
      count: 4
      gear_ratio: "1:45"
      rated_torque_Nm: 0.490 # 5.0 kg.cm
      stall_torque_Nm: 1.176 # 12.0 kg.cm
      no_load_rpm_12V: 220.0
      rated_current_A: 0.80
      stall_current_A: 4.50
      total_stall_force_tangential_N: 60.3
      mass_each_g: 150.0

    motor_driver:
      model: "BTS7960_IBT2_dual_boards"
      h_bridge_count: 2
      wiring: "left_motors_parallel_right_motors_parallel"
      max_input_voltage_V: 27.0
      continuous_current_A: 43.0
      heat_sink: "integrated_thick_aluminum"
      braking: "active_dynamic_braking_hill_hold"

    flower_grab_mechanism:
      type: "tilting_V_fork_gravity_dock"
      fork_open_mouth_width_mm: 70.0
      fork_base_slot_width_mm: 16.0
      tilt_actuator:
        model: "DS3218_metal_servo"
        stall_torque_kgcm: 20.0
        operating_voltage_V: 7.4
        angular_stroke_deg: 50.0
        vertical_lift_mm: 50.0

    sensors_and_telemetry:
      proximity_dock_sensor:
        model: "TCRT5000_or_E18_D80NK"
        target: "detects_flower_seated_in_fork"
        position_mm: [68.0, 0.0, 65.0]
      rear_parking_sonar:
        model: "US-100"
        position_mm: [-72.0, 0.0, 60.0]
        orientation_deg: { yaw: 180.0, pitch: 0.0, roll: 0.0 }
      lighting:
        ramp_headlights: { type: "2x_HighPower_3W_White_LED" }
        dock_confirmed_led: { type: "1x_Green_Strobe_LED" }
```

---

## 7. KẾT LUẬN & HƯỚNG DẪN BẮT ĐẦU MÔ PHỎNG

1. **Khâu Dựng Hình 3D (CAD):**
   * Sử dụng thông số `dimensions_mm`, `wheel diameter`, `track_width_mm` và góc vát `30°` ở Mục 6 để tạo khối thân xe.
   * Chú ý vị trí khay pin LiPo 4S phải đặt bệt sát đáy sàn xe để tâm trọng trường $z_{com}$ nằm trong khoảng $25 - 38\text{ mm}$ chống lật khi leo dốc $18.5^\circ$.
2. **Khâu Mô Phỏng Động Học & Va Chạm (Physics Simulation):**
   * Nhập hệ số ma sát $\mu = 0.85$ cho 4 bánh xe cao su của Xe 2 và thông số lực cản/lực nêm $30^\circ$ của mũi cản trước.
   * Áp dụng thuật toán PID dò line và dead-reckoning cho Xe 1 để chạy thử sa bàn ảo.
3. **Thứ Tự Mua Sắm Linh Kiện Thực Tế Khuyên Dùng:**
   * **Động cơ:** 2x JGA25-370 có encoder (Xe 1), 4x JGB37-520 (Xe 2).
   * **Driver:** 2x DRV8871 (Xe 1), 2x BTS7960 (Xe 2).
   * **Nguồn:** 2 Pack Pin LiPo 4S ($1300\text{mAh}$ cho Xe 1, $2600\text{mAh}$ cho Xe 2) + Mạch hạ áp Buck XL4015 / MP1584.
   * **Cảm biến:** 3x ToF VL53L0X, 2x US-100, 1x QTR-8A, 1x Servo DS3218.
