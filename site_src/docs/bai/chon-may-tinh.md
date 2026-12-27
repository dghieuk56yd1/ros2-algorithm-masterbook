# 28.1. Chọn máy tính cho robot, và chia việc

## 28.1.1. Tại sao cần {#tai-sao-can}

Laptop chạy Nav2 nhẹ tênh. Đặt laptop lên xe thì nặng, hao pin, và mỗi lần chạy phải mở nắp. Câu hỏi thật không phải "mua con nào mạnh nhất" mà là: **việc nào chạy ở đâu**, và khi một máy chết thì xe có dừng không.

## 28.1.2. Hình dung {#hinh-dung}

Cơ thể người: não nghĩ đường đi, tủy sống lo phản xạ rụt tay. Phản xạ không chờ não. Trên robot, **vi điều khiển là tủy sống**: nó phải dừng được bánh dù não đang treo.

```mermaid
flowchart LR
    A["Laptop hoặc máy chủ<br/>RViz, ghi log, lập lịch"] -.->|"Wi-Fi, mất được"| B
    B["Máy trên xe<br/>Nav2, SLAM, camera"] -->|"USB hoặc CAN<br/>v, ω 20–50 Hz"| C["Vi điều khiển<br/>PID 100–1000 Hz, watchdog"]
    C --> D["Mạch công suất, động cơ"]
    C -->|"encoder, IMU, pin"| B
```

Quy tắc chia: **mất kết nối ở nét đứt thì xe vẫn làm việc; mất kết nối ở nét liền thì xe dừng.** Vì vậy không đặt Nav2 trên laptop rồi lái xe qua Wi-Fi, trừ lúc học.

## 28.1.3. Giải phẫu {#giai-phau}

**Bốn loại máy, bốn loại việc:**

| | Vi điều khiển (ESP32, STM32) | Raspberry Pi 4, 5 | Jetson Orin Nano Super | Mini PC x86 (N100 trở lên) |
| --- | --- | --- | --- | --- |
| Chạy | firmware, không có Linux | Linux, ROS 2 | Linux, ROS 2, GPU | Linux, ROS 2 |
| Giỏi | đúng giờ tới micro giây | rẻ, nhiều cổng, tốn ít điện | mạng nơ-ron, camera | cài gì cũng dễ, CPU khỏe |
| Dở | ít RAM, không chạy thuật toán lớn | không có GPU cho AI | cài đặt phức tạp hơn | to, không có chân GPIO |
| Công suất | dưới 1 W | cỡ 3–12 W | 7–25 W | cỡ 6–25 W |
| Hợp với | mọi robot, luôn luôn cần | Nav2 + LiDAR 2D | có camera và nhận dạng vật | Nav2 + LiDAR, học tập |

Số của Jetson lấy từ [trang của NVIDIA](https://www.nvidia.com/en-gb/autonomous-machines/embedded-systems/jetson-orin/nano-super-developer-kit.md): 6 nhân Cortex-A78AE, 8 GB RAM, 67 TOPS. Các con số công suất còn lại là cỡ thường gặp, hãy đo trên máy của bạn.

**Bẫy phiên bản, kiểm tra trước khi mua.** ROS 2 Humble cần Ubuntu 22.04, Jazzy cần 24.04:

| Máy | Ubuntu 22.04 (Humble) | Ubuntu 24.04 (Jazzy) |
| --- | --- | --- |
| Raspberry Pi 4 | có | có |
| Raspberry Pi 5 | **không khởi động được bản chính thức**, phải dùng [Docker](docker.md) | có |
| Jetson Orin | JetPack 6 | [JetPack 7.2](https://developer.nvidia.com/embedded/jetpack/downloads/archive-7.2) |
| Mini PC x86 | có | có |

(Tra ngày 27/12/2026.) Mua Pi 5 rồi mới biết không cài được Humble là chuyện xảy ra rất thường.

**Ngân sách CPU.** Cách ước lượng: đo trên laptop, rồi nhân hệ số. Bật cả hệ thống và chạy `top`, cộng cột `%CPU` của các node. Một nhân đầy là 100 %. Nhân trên Pi 4 chậm hơn nhân laptop hiện đại khoảng 4 tới 6 lần, nên tổng 60 % trên laptop thành 240–360 % trên Pi 4, vốn chỉ có 400 %. Sát giới hạn. Đo lại trên máy đích trước khi tin.

**Bốn cách giảm tải, xếp theo hiệu quả:**

1. Tắt RViz trên xe, xem từ laptop.
2. Giảm tần số: local costmap 5 Hz, controller 10 Hz thay vì 20.
3. Dùng RPP thay cho MPPI ([bài 16.6](chon-planner.md)).
4. Gom các node Nav2 vào một tiến trình (composition), khỏi chép message qua lại.

**Watchdog ở vi điều khiển** là dòng code quan trọng nhất trên cả con xe:

```cpp
// chạy trong vòng điều khiển 100 Hz của ESP32
if (millis() - last_command_ms > 300) {
  target_left = target_right = 0;      // giảm tốc về 0, không cắt điện đột ngột
}
```

Nó nằm **sau** mọi thứ có thể hỏng: Wi-Fi, Nav2, Linux, dây USB. Và nó phải kiểm tra lệnh **mới**, không chỉ kiểm tra "có byte tới": một máy tính treo có thể gửi lặp mãi lệnh cuối. [Bài 28.2](can-ethercat.md) có cách bắt trường hợp đó.

## 28.1.4. Làm từng bước {#vi-du-so}

**Bước 1. Liệt kê việc và hạn giờ của nó:**

| Việc | Tần số | Trễ một lần thì sao | Đặt ở |
| --- | --- | --- | --- |
| Đếm encoder | mỗi cạnh xung, cỡ kHz | mất xung, odometry sai vĩnh viễn | ESP32, ngắt hoặc PCNT |
| PID bánh | 100–1000 Hz | bánh giật | ESP32 |
| Watchdog | 100 Hz | xe chạy mất lái | ESP32 |
| Odometry | 50 Hz | nội suy bù được | ESP32 hoặc máy trên xe |
| Bám đường | 10–20 Hz | xe lệch vài cm | máy trên xe |
| SLAM, AMCL | 5–10 Hz | dùng tạm odometry | máy trên xe |
| Tìm đường | 1 Hz | đi đường cũ | máy trên xe |
| Nhận dạng vật | 5–30 Hz | bỏ một ảnh | Jetson, hoặc bỏ |
| Xem, ghi log | – | không sao | laptop |

Ranh giới hiện ra tự nhiên: từ 50 Hz trở lên và "trễ là hỏng" thì về vi điều khiển.

**Bước 2. Tính pin.** Xe 2 động cơ cỡ 6 W mỗi cái khi chạy, Pi 4 6 W, LiDAR 2.5 W, ESP32 0.5 W: tổng 21 W. Pin 3S 2200 mAh có \(11.1\times2.2=24.4\) Wh, dùng 80 % thì còn 19.5 Wh:

\[
t=\frac{19.5}{21}=0.93\ \text{giờ}\approx 56\ \text{phút}
\]

Thay Pi bằng Jetson chạy 15 W: tổng 30 W, còn 39 phút. AI tốn 17 phút pin mỗi lần sạc.

**Bước 3. Tính độ phân giải và tần số ngắt của encoder.** Xe này 1320 xung mỗi vòng, bánh 0.055 m, chạy 0.4 m/s: \(\frac{0.4}{2\pi\times0.055}\times1320=1528\) xung mỗi giây mỗi bánh. ESP32 kham dễ. Raspberry Pi đếm bằng Python qua GPIO thì **mất xung** ở tốc độ này.

**Bước 4. Thử rút phích.** Xe kê lên giá, bánh không chạm đất, cho chạy 0.2 m/s, rồi lần lượt: tắt Wi-Fi, `kill -9` controller, rút USB, tắt máy tính. Cả bốn lần bánh phải tự dừng trong 0.5 s. Trượt lần nào thì chưa được đặt xe xuống đất.

## 28.1.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Pi tự khởi động lại khi xe tăng tốc | Động cơ kéo sụt áp nguồn chung | Mạch hạ áp riêng cho máy tính, tụ lớn phía động cơ |
| Pi chạy nhanh lúc đầu rồi chậm dần | Quá nhiệt, tự hạ xung | Gắn quạt; `vcgencmd get_throttled` phải bằng `0x0` |
| Thẻ SD hỏng sau vài tháng | Mất điện đột ngột khi đang ghi | Dùng SSD, hoặc hệ thống chỉ đọc |
| ESP32 khởi động lại khi bật Wi-Fi | Đỉnh dòng Wi-Fi vài trăm mA | Nguồn 5 V đủ dòng, tụ 100 µF gần chân 3.3 V |
| Trên laptop chạy tốt, trên xe `Control loop missed` | Máy yếu hơn | Phần giảm tải ở trên |

## 28.1.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Bạn có sẵn Raspberry Pi 5 và sách này dùng Humble. Ba lựa chọn?</summary>

Chạy Humble trong Docker trên Ubuntu 24.04 (giữ nguyên code của sách). Hoặc cài 24.04 với Jazzy và sửa theo [bài 28.8](doi-ban-ros.md). Hoặc đổi lấy Pi 4. Đang học theo sách thì cách một ít rủi ro nhất.
</details>

<details markdown="1">
<summary>2. Có người đề xuất bỏ ESP32, để Pi điều khiển động cơ trực tiếp bằng GPIO cho gọn. Trả lời thế nào?</summary>

Linux thường có thể ngưng chương trình của bạn vài chục ms bất cứ lúc nào: PID giật, mất xung encoder. Nặng hơn: Pi treo thì chân GPIO **giữ nguyên** mức cuối, bánh tiếp tục quay. Mất luôn lớp tủy sống.
</details>

<details markdown="1">
<summary>3. Bài tập: lập bảng ở Bước 1 và tính thời gian pin cho robot của bạn.</summary>

Đo dòng thật bằng ampe kế hoặc mạch INA219 ở ba trạng thái: đứng yên, chạy đều, quay tại chỗ. Lấy trung bình theo tỉ lệ thời gian. Số ước lượng thường lạc quan hơn số đo khoảng 20–30 %.
</details>
