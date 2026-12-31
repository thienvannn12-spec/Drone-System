# Drone System · Điều khiển bay với STM32

Tay điều khiển **STM32F103C8** gửi giá trị của bốn kênh điều khiển và trạng thái của hai công tắc qua LoRa. Trên drone, **STM32F405RG** dùng dữ liệu cảm biến để điều chỉnh tư thế và gửi lệnh DShot600 cho bốn bộ điều tốc (ESC).

<p align="center">
  <a href="media/d1.jpg"><img src="media/d1.jpg" width="32%" alt="Tay điều khiển và khung drone bốn động cơ"></a>
  <a href="media/d2.jpg"><img src="media/d2.jpg" width="32%" alt="Cụm anten và mô-đun GPS trên khung drone"></a>
  <a href="media/flight-preview.gif"><img src="media/flight-preview.gif" width="32%" alt="Trích đoạn bay thử ngoài sân và trong nhà"></a>
</p>

**Tải video gốc (MP4)** &nbsp; [Phần cứng · 4 giây](https://raw.githubusercontent.com/thienvannn12-spec/Drone-System/main/media/d3.mp4) &nbsp; · &nbsp; [Bay ngoài sân · 13 giây](https://raw.githubusercontent.com/thienvannn12-spec/Drone-System/main/media/d4.mp4) &nbsp; · &nbsp; [Bay trong nhà · 40 giây](https://raw.githubusercontent.com/thienvannn12-spec/Drone-System/main/media/d5.mp4)

## Kiến trúc hệ thống

![TX gửi lệnh qua LoRa tới FC1.1. FC1.1 đọc MPU6500, BMP580 và GPS rồi xuất DShot600 qua TIM1 tới bốn ESC.](media/architecture.svg)

[**TX**](TX/Core/Src/main.c#L161) đọc bốn trục cần điều khiển bằng ADC và DMA, làm mượt bằng bộ lọc trung bình mũ (EMA) rồi giới hạn giá trị từng kênh trong khoảng 1000–2000. [**FC1.1**](FC1.1/Core/Src/main.c#L1435) nhận lệnh trực tiếp từ TX qua LoRa và đọc gói từ mô-đun thu bằng SPI1.

[**RX.1**](RX.1/Core/Src/main.c#L115) là bộ thu độc lập xuất bốn kênh PWM qua TIM2. Cấu hình vô tuyến và cấu trúc gói của RX.1 khác với cặp TX–FC1.1, nên cần đồng bộ hai phía trước khi dùng chung.

<details>
<summary><strong>Thông số LoRa và bố cục gói điều khiển</strong></summary>

| Cấu hình | [TX](TX/Core/Src/main.c#L251) và [FC1.1](FC1.1/Core/Src/main.c#L750) | [RX.1](RX.1/Core/Src/main.c#L132) |
| --- | --- | --- |
| Tần số / băng thông | 433 MHz / 500 kHz | 433 MHz / 125 kHz |
| Hệ số trải phổ / tỷ lệ mã hóa | SF7 / 4/5 | SF7 / 4/5 |
| Độ dài tiền tố (preamble) | 8 ký hiệu | 10 ký hiệu |
| Trường dữ liệu | `ch1…ch4`, `bt1`, `bt2` | `ch1…ch4`, `bt1` |

TX và FC1.1 dùng cùng cấu trúc [`DroneControl_t`](FC1.1/Core/Src/main.c#L40) dài **10 byte**. TX gửi trực tiếp cấu trúc `packed`, với các số 16 bit theo thứ tự little-endian của STM32.

| Byte | Trường | Cách FC1.1 diễn giải |
| --- | --- | --- |
| 0–1 | `ch1` | Ga, từ 1000 đến 2000 |
| 2–3 | `ch2` | Tốc độ quay quanh trục đứng (yaw), tối đa ±150°/s |
| 4–5 | `ch3` | Góc chúi/ngẩng (pitch), tối đa ±50° |
| 6–7 | `ch4` | Góc nghiêng ngang (roll), tối đa ±30° |
| 8 | `bt1` | Cho phép xuất lệnh động cơ khi thỏa điều kiện arm |
| 9 | `bt2` | Yêu cầu giữ độ cao khi dữ liệu ước lượng hợp lệ |

Các giới hạn trên áp dụng cho [giá trị đặt từ tay điều khiển](FC1.1/Core/Src/main.c#L1307). Góc và tốc độ thực tế phụ thuộc vào đáp ứng của drone.

</details>

## Vòng điều khiển bay

[FreeRTOS](FC1.1/Core/Inc/FreeRTOSConfig.h#L69) chạy với tick 1 ms. Tác vụ [`StartTask00`](FC1.1/Core/Src/main.c#L1274) có chu kỳ mục tiêu **2 ms (500 Hz)**. Thời gian giữa các mẫu được tính từ bộ đếm chu kỳ CPU.

1. **Ước lượng tư thế.** FC1.1 đọc MPU6500 qua SPI3 và DMA. [Bộ lọc notch](FC1.1/Core/Src/gyro_notch.c#L32) thay đổi tần số trung tâm theo mức ga. [Bộ lọc bổ sung](FC1.1/Core/Src/main.c#L455) kết hợp tốc độ góc với góc tính từ gia tốc kế để ước lượng roll và pitch.
2. **Điều khiển hai vòng.** Với roll và pitch, [vòng ngoài](FC1.1/Core/Src/main.c#L498) chuyển sai số góc thành tốc độ góc mục tiêu. [Cấu hình hiện tại](FC1.1/Core/Src/main.c#L200) chỉ dùng thành phần P ở vòng ngoài. Vòng PID bên trong so sánh tốc độ góc mục tiêu với số đo từ con quay hồi chuyển. Yaw dùng trực tiếp lệnh tốc độ góc.
3. **Phân bổ lệnh động cơ.** [`Motor_mix()`](FC1.1/Core/Src/main.c#L598) kết hợp ga với ba giá trị hiệu chỉnh để tạo lệnh M1–M4. [Bộ phát DShot](FC1.1/Core/Src/dshot.c) mã hóa từng lệnh thành khung 16 bit và truyền bằng DMA trên bốn kênh TIM1.

### Độ cao và vị trí

- **Giữ độ cao.** [Bộ lọc Kalman](FC1.1/Core/Src/baro.c#L209) kết hợp gia tốc thẳng đứng với độ cao suy ra từ áp suất BMP580. Bộ lọc ước lượng độ cao, vận tốc thẳng đứng và độ lệch của gia tốc kế. Khi bật `bt2` và đủ điều kiện, [`Baro_Throttle()`](FC1.1/Core/Src/baro.c#L407) lấy độ cao hiện tại làm mốc.
- **Giữ vị trí GPS đang được tích hợp.** [Bộ đọc GPS](FC1.1/Core/Src/gps.c) xử lý các bản tin NMEA GGA, RMC và GSA. [`Hold_Control()`](FC1.1/Core/Src/hold.c#L510) cần cả vị trí và góc hướng (yaw) hợp lệ. Firmware hiện chưa gọi `Hold_SetYaw()`, nên ngay cả khi GPS đã sẵn sàng, bộ điều khiển vẫn chờ dữ liệu hướng.

<details>
<summary><strong>Lịch tác vụ FreeRTOS và xử lý mất liên lạc</strong></summary>

| Tác vụ | Ưu tiên | Công việc và cách lập lịch |
| --- | --- | --- |
| [`StartTask00`](FC1.1/Core/Src/main.c#L1274) | Realtime | Chờ DMA báo có mẫu IMU, tính điều khiển và xuất DShot. Dùng `osDelayUntil` với bước 2 tick. |
| [`StartTask02`](FC1.1/Core/Src/main.c#L1423) | High | Xử lý cờ ngắt LoRa, kiểm tra các kênh và nút, theo dõi mất liên lạc. Nghỉ 1 tick sau mỗi lượt. |
| [`StartTask01`](FC1.1/Core/Src/main.c#L1356) | Normal | Đọc BMP580, xử lý GPS cách nhau ít nhất 20 ms. Nghỉ 5 tick sau mỗi lượt. |
| [`StartTask03`](FC1.1/Core/Src/main.c#L1492) | Low | Dành cho chẩn đoán. Các lệnh gửi dữ liệu định kỳ qua UART đang được tắt trong mã. |

Sau **200 lượt liên tiếp** không có gói hợp lệ, tác vụ thu gọi [`XaGaMatSong()`](FC1.1/Core/Src/main.c#L634). Nếu động cơ đang ở trạng thái arm và tín hiệu chưa phục hồi, hàm đưa ba kênh roll, pitch và yaw về giữa, giảm lệnh ga về 1000 trong **10 giây** rồi hủy trạng thái arm. Thời gian để đạt ngưỡng 200 lượt phụ thuộc vào lịch chạy thực tế của tác vụ.

</details>

<details>
<summary><strong>Chân kết nối của FC1.1</strong></summary>

| Thiết bị | Giao tiếp | Chân STM32F405RG |
| --- | --- | --- |
| LoRa | SPI1 | SCK/MISO/MOSI trên PA5/PA6/PA7, NSS trên PC4, RST trên PC5, DIO0 trên PB0 |
| MPU6500 | SPI3 + DMA | SCK/MISO/MOSI trên PC10/PC11/PC12, CS trên PD2 |
| BMP580 | I²C1, 100 kHz | SCL trên PB6, SDA trên PB7 |
| GPS | USART6, 115200 baud | TX trên PC6, RX trên PC7 |
| ESC 1–4 | TIM1 CH1–CH4 + DMA | PA8, PA9, PA10, PA11 theo thứ tự |

Tốc độ danh định của DShot là 600 kbit/s. [TIM1](FC1.1/Core/Src/main.c#L1005) dùng xung 168 MHz, hệ số chia `PSC + 1 = 1` và chu kỳ `ARR + 1 = 280` xung cho mỗi bit.

</details>

## Mở và biên dịch firmware

| Dự án | Vi điều khiển | Môi trường và tệp dự án | Cấu hình CubeMX |
| --- | --- | --- | --- |
| [TX](TX/) | STM32F103C8 · 72 MHz | Keil µVision · [TX.uvprojx](TX/MDK-ARM/TX.uvprojx) | [TX.ioc](TX/TX.ioc) |
| [RX.1](RX.1/) | STM32F103C8 · 72 MHz | Keil µVision · [RX.1.uvprojx](RX.1/MDK-ARM/RX.1.uvprojx) | [RX.1.ioc](RX.1/RX.1.ioc) |
| [FC1.1](FC1.1/) | STM32F405RG · 168 MHz | STM32CubeIDE · [FC1.1](FC1.1/.project) | [FC1.1.ioc](FC1.1/FC1.1.ioc) |

- **TX và RX.1** — Mở tệp `.uvprojx` tương ứng, chọn đúng target và chạy **Build Target**. Hai dự án dùng ARM Compiler 5.06 update 6 và gói `Keil.STM32F1xx_DFP 2.4.1`.
- **FC1.1** — Trong STM32CubeIDE, chọn **File → Import → Existing Projects into Workspace**, trỏ tới thư mục `FC1.1/` và chọn **Build Project**. Dự án dùng GNU Arm GCC và FreeRTOS qua CMSIS-RTOS2.
