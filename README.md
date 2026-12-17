# Hệ thống Điều khiển Từ xa & Giám sát Telemetry Hai chiều cho Mô hình Xe (STM32 + nRF24L01+PA+LNA)

Đồ án môn học **Hệ thống nhúng và Thiết kế giao tiếp nhúng** — Trường Điện - Điện tử, Đại học Bách khoa Hà Nội.

Hệ thống gồm tay điều khiển cầm tay (**TX**) và mô hình xe 4 bánh dẫn động vi sai (**RX**) sử dụng cặp vi điều khiển **STM32F103C8T6**, giao tiếp không dây hai chiều ở băng tần 2,4 GHz (**nRF24L01+PA+LNA**), tích hợp vòng điều khiển ổn định hướng cục bộ **PID 100 Hz** bằng cảm biến quán tính **MPU6050**, giám sát tỉ lệ mất gói tin (**PLR**) trực quan trên màn hình màu **TFT 2,2" ILI9341** và cơ chế an toàn **Failsafe** hai phía.

![Kiến trúc tổng thể hệ thống](images/hinh_4_1_kien_truc.png)

---

## 1. Tính năng nổi bật

- **Điều khiển mượt độ phân giải 12-bit (4096 mức):** Đọc 2 Joystick PS2 với vùng chết ±180 quanh tâm 2048; chuyển nhanh 3 nấc giới hạn tốc độ cố định (**50% / 75% / 100%**) bằng nút nhấn `JOY2_SW`.
- **Truyền thông RF hai chiều dùng ACK Payload (33,3 Hz):** Gửi gói lệnh nhị phân `TxCommand_t` (**9 byte**) mỗi 30 ms và nhận ngay gói phản hồi `RxTelemetry_t` (**7 byte**: góc Yaw 0,1°, tốc độ, uptime, trạng thái MPU/LIM, pin) ngay trong gói ACK mà không cần đảo chế độ thu–phát.
- **Giám sát chất lượng liên kết (PLR) & Giao diện TFT không nhấp nháy:** Tính tỉ lệ mất gói cửa sổ trượt 100 gói độ phức tạp $O(1)$, hiển thị mã màu cảnh báo (**Xanh ≤ 5%**, **Vàng 6–20%**, **Đỏ > 20%**) trên màn TFT 320×240 tách lớp tĩnh/động (6,7 Hz).
- **Ổn định quỹ đạo cục bộ 100 Hz (MPU6050):** Hiệu chuẩn tĩnh 500 mẫu, lọc EMA ($\alpha = 0,35$), deadband ±0,4°/s; chạy PID giữ hướng khi đi thẳng và điều khiển vận tốc góc khi rẽ; tự động hạ cấp lái mở vòng nếu lỗi kết nối IMU.
- **An toàn Failsafe hai phía:** RX tự dừng 4 động cơ và reset PID sau **350 ms** mất sóng (kẹp bước thời gian `dtSec ∈ [0,001; 0,05] s` chống giật bánh khi có sóng lại); TX cảnh báo `RF:LOST` sau **300 ms**.

---

## 2. Cấu hình phần cứng & Phân chân (Pinout)

### Danh sách linh kiện chính
- **Vi điều khiển:** 2× STM32F103C8T6 Blue Pill (72 MHz, 64 KB Flash, 20 KB SRAM)
- **Truyền thông RF:** 2× nRF24L01+PA+LNA kèm đế ổn áp AMS1117-3,3 V riêng
- **Cảm biến & Hiển thị:** 1× IMU MPU6050 (I2C 400 kHz, `0x68`), 1× TFT 2,2" ILI9341 (SPI, 320×240)
- **Chấp hành & Nhập lệnh:** 2× Cầu H kép L298N, 4× Động cơ giảm tốc vàng DC 5 V, 2× Joystick PS2
- **Nguồn nuôi:** Pin Li-ion 18650 ghép **3S** (11,1–12,6 V) + 2× Mạch hạ áp **XL4015** (TX: 5,0 V; RX: 7,0–7,5 V bù sụt áp L298N)

### Bảng phân chân TX (Tay điều khiển)
| Ngoại vi | Chân ngoại vi | Chân STM32 (TX) | Nguồn | Ghi chú |
| :--- | :--- | :---: | :---: | :--- |
| **TFT 2,2" ILI9341** | SCK / MISO / MOSI | `PA5 / PA6 / PA7` | 5 V | Bus `SPI1` độc lập |
| **TFT 2,2" ILI9341** | CS / DC / RST | `PA4 / PB0 / PB1` | — | Điều khiển & Reset cứng |
| **nRF24L01+PA+LNA** | SCK / MISO / MOSI | `PB13 / PB14 / PB15` | 3,3 V (đế riêng) | Bus `SPI2` độc lập |
| **nRF24L01+PA+LNA** | CE / CSN | `PA8 / PB12` | — | Kênh 76, 1 Mbps, `PA_LOW` |
| **Joystick 1 (Chính)** | VRx / VRy / SW | `PA0 / PA1 / PB5` | **3,3 V** | Lái, Ga, Bật/Tắt MPU |
| **Joystick 2 (Phụ)** | VRx / VRy / SW | `PA2 / PA3 / PB6` | **3,3 V** | Dự phòng, Đổi nấc tốc độ |

### Bảng phân chân RX (Xe điều khiển)
| Ngoại vi | Chân ngoại vi | Chân STM32 (RX) | Nguồn | Ghi chú |
| :--- | :--- | :---: | :---: | :--- |
| **nRF24L01+PA+LNA** | SCK / MISO / MOSI | `PA5 / PA6 / PA7` | 3,3 V (đế riêng) | Bus `SPI1` |
| **nRF24L01+PA+LNA** | CE / CSN | `PA4 / PB10` | — | Pipe 1 `"CAR01"` |
| **MPU6050 (`0x68`)** | SCL / SDA | `PB6 / PB7` | 5 V / 3,3 V | `I2C1` Fast Mode 400 kHz |
| **L298N #1 (Trái)** | ENA/IN1/IN2 — ENB/IN3/IN4 | `PA0/PB0/PB1` — `PA1/PB12/PB13` | 7,0–7,5 V | `TIM2_CH1`, `TIM2_CH2` |
| **L298N #2 (Phải)** | ENA/IN1/IN2 — ENB/IN3/IN4 | `PA2/PB14/PB15` — `PA3/PB8/PB9` | 7,0–7,5 V | `TIM2_CH3`, `TIM2_CH4` (tránh PC13–15) |

> **Lưu ý phần cứng:** Cấp đúng **3,3 V** cho 2 Joystick PS2 (chân ADC `PA0–PA3` không chịu 5 V), cấp nguồn riêng qua đế AMS1117-3,3 V cho cả 2 module RF và nối chung mass (**GND**) toàn hệ thống.

---

## 3. Giao thức truyền thông RF

- **Thông số RF:** Kênh `76` (2476 MHz — tránh Wi-Fi kênh 1/6/11), `1 Mbps`, địa chỉ `"CAR01"`, CRC phần cứng, `setRetries(5, 10)` (1500 µs × 10 lần).
- **Cấu trúc gói tin (`__attribute__((packed))`):**
  - `TxCommand_t` (**9 byte**): `joy1_x (2B)`, `joy1_y (2B)`, `joy2_x (2B)`, `joy2_y (2B)`, `buttons (1B)`.
  - `RxTelemetry_t` (**7 byte**): `battery_pct (1B)`, `speed_pct (1B)`, `uptime_sec (2B)`, `status (1B)`, `yaw_deg10 (2B, int16 = ψ × 10)`.

---

## 4. Cấu trúc thư mục

```text
├── firmware/
│   ├── tx_controller/      # Project PlatformIO cho tay cầm TX (src/main.cpp, platformio.ini)
│   └── rx_vehicle/         # Project PlatformIO cho xe 4 bánh RX (src/main.cpp, platformio.ini)
├── docs/                   # Báo cáo Word/PDF và Slide thuyết trình
├── images/                 # Sơ đồ kiến trúc, lưu đồ thuật toán, biểu đồ & ảnh thực tế
└── README.md
```

---

## 5. Hướng dẫn Build & Nạp firmware

### Yêu cầu môi trường
- **VS Code** + tiện ích mở rộng **PlatformIO IDE**
- Mạch nạp **ST-Link V2** (giao thức SWD)
- Các thư viện tự động tải qua `platformio.ini`:
  - `nrf24/RF24` (TMRh20)
  - `moononournation/GFX Library for Arduino` (chỉ dùng cho TX)

### Các bước nạp code
```bash
# 1. Clone repository
git clone [https://github.com/](https://github.com/)<ten-tai-khoan>/<ten-repo>.git
cd <ten-repo>

# 2. Build và nạp cho tay điều khiển (TX)
cd firmware/tx_controller
pio run --target upload

# 3. Build và nạp cho xe điều khiển (RX)
cd ../rx_vehicle
pio run --target upload
```

Theo dõi nhật ký đo đạc (PLR, góc Yaw, trạng thái PID) qua Serial Monitor ở tốc độ **115200 bps**:
```bash
pio device monitor -b 115200
```

---

## 6. Kết quả thực nghiệm chính

| Hạng mục kiểm thử | Mục tiêu thiết kế | Kết quả thực đo | Đánh giá |
| :--- | :--- | :--- | :---: |
| **Tầm sóng LOS / NLOS (`PA_LOW`)** | ≥ 50 m / ≥ 20 m (PLR ≤ 5%) | **50 m (PLR 4,1%)** / **20 m (PLR 4,7%)** | Đạt |
| **Ổn định hướng PID (quãng đường 5 m)** | Giảm lệch quỹ đạo đi thẳng | Giảm **84,1%** (50%) & **82,8%** (75%); Yaw < 2° | Đạt |
| **An toàn Failsafe 2 phía** | RX ≈ 350 ms; TX ≈ 300 ms | **RX: 362 ms**; **TX: 308 ms**; không giật bánh | Đạt |
| **Độ ổn định nguồn RF 3,3 V đầy tải** | Sụt áp nhỏ, không reset RF | Sụt tối đa **0,05 V** (còn 3,25 V); L298N sụt 2,32 V | Đạt |

---

## 7. Nhóm thực hiện

- **Giảng viên hướng dẫn:** Thầy Võ Lê Cường
- **Thành viên:**
  - Khuất Văn Thành – `202414951`
  - Vũ Trung Kiên – `202414925`
  - Đỗ Minh Nhật – `202414941`
  - Đào Xuân Phú – `202414943`