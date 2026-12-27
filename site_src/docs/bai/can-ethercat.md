# 28.2. CAN và EtherCAT: nói chuyện với động cơ công nghiệp

## 28.2.1. Tại sao cần {#tai-sao-can}

Serial nối được **hai** thiết bị. Xe có 4 bánh, mỗi bánh một driver, thêm mạch pin và cản trước: sáu thiết bị. Kéo sáu dây serial thì rối và nhiễu. Ô tô gặp bài toán này từ thập niên 1980 và giải bằng CAN: **hai sợi dây**, mọi thiết bị mắc chung.

Driver động cơ từ tầm trung trở lên gần như đều nói CAN. Bài này giải thích nó tới từng byte, và cho bạn chạy thử không cần phần cứng nào.

## 28.2.2. Hình dung {#hinh-dung}

Một phòng họp tối. Ai cũng nghe được mọi người. Không ai gọi tên người nhận; người nói chỉ nói **chủ đề**: "tốc độ bánh trái là...". Ai quan tâm thì ghi lại. Hai người mở miệng cùng lúc thì người có chủ đề **quan trọng hơn** nói tiếp, người kia im ngay và chờ lượt, không ai phải nói lại từ đầu.

```mermaid
flowchart LR
    PC["Máy tính<br/>CAN HAT hoặc USB-CAN"] --- B1((" ")) --- B2((" ")) --- B3((" ")) --- B4((" "))
    R1["120 Ω"] --- PC
    B1 --- D1["driver trái"]
    B2 --- D2["driver phải"]
    B3 --- D3["mạch pin"]
    B4 --- R2["120 Ω"]
```

Hai điện trở 120 Ω ở **hai đầu** dây, không hơn không kém. Đo giữa CAN_H và CAN_L khi tắt nguồn phải ra 60 Ω (hai cái mắc song song).

## 28.2.3. Giải phẫu {#giai-phau}

**Một khung CAN** có hai phần bạn quan tâm: **ID** 11 bit (chủ đề, và cũng là độ ưu tiên) và **0 tới 8 byte dữ liệu**. Mọi thứ khác (mã kiểm lỗi, xác nhận, gửi lại) do phần cứng lo.

Tám byte rất ít, nên phải đóng gói:

```python title="docs/scripts/can_lab.py"
--8<-- "docs/scripts/can_lab.py:frame"
```

Tốc độ −5.45 rad/s thành số nguyên −545, rồi thành 2 byte. Bốn quyết định trong mười dòng đó:

- **Số nguyên có tỉ lệ** thay cho `float`: 2 byte thay vì 4, bước 0.01 rad/s là đủ mịn.
- **Bão hòa** ở ±327.67. Nếu để tràn số, 330 rad/s sẽ biến thành −325: bánh **quay ngược hết cỡ**.
- **Bộ đếm** tăng một mỗi lần gửi, để bên nhận biết lệnh là mới.
- **Little endian**, ghi rõ trong chú thích. Hai bên hiểu khác nhau thì 1 rad/s thành 256.

**Tranh lượt.** Bit 0 "đè" bit 1 trên dây. Ai gửi 1 mà đọc thấy 0 thì biết có người ưu tiên hơn, và ngừng. Vì vậy **ID càng nhỏ càng ưu tiên**:

```python title="docs/scripts/can_lab.py"
--8<-- "docs/scripts/can_lab.py:arbitrate"
```

Đặt ID theo độ khẩn cấp: dừng khẩn 0x001, lệnh bánh 0x100, encoder 0x180, pin 0x300, nhịp tim 0x700.

**Bus có quá tải không?** Độ dài lớn nhất của khung \(n\) byte, tính cả bit nhồi trong trường hợp xấu nhất:

\[
B(n)=47+8n+\Big\lfloor\frac{34+8n-1}{4}\Big\rfloor\ \text{bit}
\]

```python title="docs/scripts/can_lab.py"
--8<-- "docs/scripts/can_lab.py:load"
```

Giữ dưới **50 %**. Cao hơn thì khung ưu tiên thấp phải chờ lâu, và không còn chỗ cho việc gửi lại khi có nhiễu.

**Phía driver phải làm gì khi không nghe thấy gì.** Đây là watchdog, viết cho đúng:

```python title="docs/scripts/can_lab.py"
--8<-- "docs/scripts/can_lab.py:driver"
```

Chỗ tinh tế là `counter == self.counter`: khung tới đều đặn nhưng bộ đếm không tăng nghĩa là máy tính đã **treo**, còn card CAN vẫn lặp lại khung cuối. Watchdog chỉ đếm "có khung tới" sẽ để xe chạy tiếp.

## 28.2.4. Làm từng bước {#vi-du-so}

**Bước 1. Chạy phòng thí nghiệm,** không cần phần cứng:

```bash
python3 docs/scripts/can_lab.py
```

```text
-5.45 rad/s -> df fd 07 01 -> (-5.45, 7, True)
0 bytes: 55 bits, 110 us at 500 kbit/s
4 bytes: 95 bits, 190 us at 500 kbit/s
8 bytes: 135 bits, 270 us at 500 kbit/s
125 kbit/s: 39.4 % busy
500 kbit/s: 9.9 % busy
1000 kbit/s: 4.9 % busy
arbitration: 0x101
```

Kiểm tra bằng tay: −545 viết bù hai 16 bit là 65536 − 545 = 64991 = `0xFDDF`, byte thấp trước: `df fd`. Khung 8 byte: \(47+64+\lfloor\frac{97}{4}\rfloor=47+64+24=135\) bit.

**Bước 2. CAN ảo trên Linux.** Có sẵn trong nhân, hành xử như thật:

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
sudo apt install can-utils
candump vcan0                    # terminal 1
cansend vcan0 101#DFFD0701       # terminal 2
```

**Bước 3. CAN thật.** Chỉ khác hai dòng, và tốc độ phải **giống hệt nhau** ở mọi thiết bị:

```bash
sudo ip link set can0 type can bitrate 500000
sudo ip link set up can0
ip -details -statistics link show can0
```

Dòng cuối in số lỗi và trạng thái. `ERROR-ACTIVE` là **tốt** (tên gọi gây hiểu nhầm). `BUS-OFF` nghĩa là card đã tự ngắt vì quá nhiều lỗi.

**Bước 4. Nối vào ROS 2.** Hai cách, đều đã quen:

- Node riêng bằng `python-can` hoặc `ros2_socketcan`: nhanh, hợp với pin và cảm biến.
- Driver `ros2_control` như ở [bài 8.8](ros2-control-xe.md): thay `open`, `read`, `write` cổng serial bằng socket CAN. Phần còn lại giữ nguyên. Hãng driver lớn thường có sẵn package.

**EtherCAT: khi nào CAN không đủ?**

| | CAN 1 Mbit/s | EtherCAT |
| --- | --- | --- |
| Tốc độ | 1 Mbit/s, chung cho cả bus | 100 Mbit/s |
| Chu kỳ thường dùng | 2–10 ms | 0.25–1 ms |
| Đồng bộ giữa các trục | cỡ vài trăm µs | dưới 1 µs, nhờ đồng hồ phân tán |
| Dây | 2 sợi, tới 40 m ở 1 Mbit/s | cáp mạng, nối chuỗi |
| Giá | rẻ, vi điều khiển nào cũng có | driver đắt, cần chip riêng |
| Dùng cho | AGV, xe, tay máy nhỏ | tay máy công nghiệp, máy CNC |

Chọn theo chu kỳ cần thiết. AGV chạy PID tốc độ trong driver, máy tính chỉ gửi vận tốc 50–100 Hz: CAN thừa sức. Tay máy 6 trục điều khiển lực 1 kHz từ máy tính: \(6\) trục × 2 khung × 1000 Hz × 135 bit = 1.62 Mbit/s, vượt CAN. EtherCAT, hoặc CAN FD nhiều kênh.

## 28.2.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| `BUS-OFF` ngay khi bật | Sai bitrate, hoặc CAN_H và CAN_L nối ngược | Kiểm tra bitrate mọi thiết bị, đổi dây |
| Dây ngắn thì chạy, dây dài thì lỗi | Thiếu hoặc thừa điện trở 120 Ω | Đo phải ra 60 Ω |
| Gửi mãi không ai nhận, số lỗi tăng | Chỉ có một thiết bị trên bus: không ai xác nhận | Cần ít nhất hai thiết bị bật nguồn |
| Hai driver cùng phản ứng một lệnh | Trùng ID | Đặt ID từng cái một, cắm từng cái một |
| Số đọc về sai cỡ 256 lần | Nhầm thứ tự byte | So với ví dụ trong tài liệu driver |
| Khung pin tới thất thường | ID ưu tiên thấp, bus đầy | Tính lại tải bus, giảm tần số encoder |

## 28.2.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Bốn bánh, mỗi bánh một lệnh 4 byte và một encoder 8 byte, 200 Hz, bus 500 kbit/s. Tải bao nhiêu?</summary>

\(4\times200\times(95+135)=184\,000\) bit/s, chia 500 000 được 36.8 %. Dưới 50 %, dùng được. Lên 500 Hz thì 92 %: phải tăng lên 1 Mbit/s hoặc gộp hai bánh vào một khung.
</details>

<details markdown="1">
<summary>2. Vì sao nút dừng khẩn không nên chỉ là một khung CAN ID 0x001?</summary>

Ưu tiên cao nhất vẫn là phần mềm: dây đứt, card treo, driver treo thì khung không tới. Nút dừng khẩn phải **cắt điện động cơ** bằng tiếp điểm, khung CAN chỉ để báo cho máy tính biết là đã bấm. Xem [bài 28.5](an-toan-nhieu-lop.md).
</details>

<details markdown="1">
<summary>3. Bài tập: thêm khung pin (điện áp, dòng, phần trăm) vào <code>can_lab.py</code>, kèm test.</summary>

`struct.pack("<HhB", round(volt * 100), round(amp * 100), percent)`: 5 byte. Dòng có dấu vì sạc và xả ngược chiều. Test: đi về hai chiều phải ra số cũ trong sai số 0.005, và điện áp 700 V không được biến thành số nhỏ (bão hòa).
</details>
