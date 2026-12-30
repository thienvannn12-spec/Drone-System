# Drone System

Hệ thống điều khiển drone nhúng trên nền tảng STM32, gồm firmware cho bộ phát, bộ thu và bộ điều khiển bay.

## Ảnh sản phẩm

<div align="center">
  <img src="media/d1.jpg" width="260" alt="Bộ điều khiển cầm tay và drone" />
  <img src="media/d2.jpg" width="260" alt="Cận cảnh khung drone và anten" />
</div>

<p align="center"><em>Prototype phần cứng của dự án.</em></p>

## Video

- [Xem video demo hệ thống (MP4)](media/d3.mp4)
- [Xem video bay thử 1 (MP4)](media/d4.mp4)
- [Xem video bay thử 2 (MP4)](media/d5.mp4)

## Các thành phần

| Thành phần | Vai trò | Môi trường dự án |
| --- | --- | --- |
| TX | Bộ phát điều khiển | Keil MDK và STM32CubeMX |
| RX.1 | Bộ thu | Keil MDK và STM32CubeMX |
| FC1.1 | Bộ điều khiển bay | STM32CubeIDE và STM32CubeMX |

## Công nghệ

Firmware viết bằng C/C++, sử dụng STM32, LoRa và UART. FC1.1 tích hợp MPU6500, BMP580 và GPS M1025.

## Build

- TX: mở **TX/MDK-ARM/TX.uvprojx** bằng Keil MDK.
- RX.1: mở **RX.1/MDK-ARM/RX.1.uvprojx** bằng Keil MDK.
- FC1.1: mở thư mục **FC1.1/** bằng STM32CubeIDE; cấu hình phần cứng nằm trong **FC1.1/FC1.1.ioc**.

Chọn đúng cấu hình bo mạch và toolchain trước khi build hoặc nạp firmware.

## Trạng thái

Dự án đang trong quá trình phát triển và thử nghiệm. Các chi tiết về khả năng bay và kết quả kiểm thử sẽ được cập nhật khi được xác nhận.
