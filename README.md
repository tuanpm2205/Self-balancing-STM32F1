# Robot tự cân bằng hai bánh

Đồ án robot hai bánh tự giữ thăng bằng, dùng vi điều khiển **STM32F1**, cảm biến **MPU6050** và thuật toán **PID**.

[![Demo video](https://img.youtube.com/vi/VIDEO_ID/0.jpg)](https://youtu.be/zmBrcza1j4w)

## Nguyên lý hoạt động

1. Đọc gyro và gia tốc từ MPU6050 qua I2C.
2. Dùng **bộ lọc bổ sung** để tính góc nghiêng của robot.
3. Bộ điều khiển **PID** tính tốc độ động cơ từ góc nghiêng.
4. Xuất **PWM** điều khiển hai động cơ qua mạch cầu H.
5. Nếu robot nghiêng quá 70° thì tắt động cơ.

Vòng điều khiển chạy mỗi 10 ms (100 Hz).

## Phần cứng

- Vi điều khiển STM32F1 (72 MHz)
- Cảm biến MPU6050 (I2C)
- Mạch cầu H + 2 động cơ DC có encoder
- Pin 2× 18650

## Phần mềm

- Ngôn ngữ: C (STM32 HAL)
- IDE: STM32CubeIDE / Keil MDK
- Cấu hình ngoại vi bằng STM32CubeMX

| Ngoại vi | Công dụng |
|---|---|
| I2C1 | Giao tiếp MPU6050 |
| TIM2 | Tạo PWM cho động cơ (1 kHz) |
| TIM3 | Đọc encoder |
| TIM1 | Đo thời gian giữa hai lần lặp (dt) |

## Thông số PID

| Kp | Ki | Kd |
|---|---|---|
| 300 | 50 | 0.4 |

## Cách chạy

1. Mở project bằng STM32CubeIDE.
2. Build và nạp chương trình bằng ST-Link.
3. Đặt robot đứng thẳng, cấp nguồn và giữ yên khoảng 1 giây.

## Kiến thức áp dụng

Lập trình C nhúng, giao tiếp I2C, timer (PWM, encoder), bộ lọc bổ sung, điều khiển PID.

## Hướng phát triển

- Thêm vòng PID vị trí dùng encoder
- Điều khiển từ xa bằng NRF24L01+

Phạm Minh Tuấn
