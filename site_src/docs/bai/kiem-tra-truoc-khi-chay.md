# 28.3. Lần đầu đặt xe thật xuống đất

## 28.3.1. Tại sao cần {#tai-sao-can}

Mô phỏng chạy đẹp. Bạn chép workspace sang xe, gõ lệnh launch, và xe phóng ngược vào chân bàn. Gần như lần nào cũng vì một chuyện vặt: dây động cơ đảo, encoder đảo, đồng hồ lệch.

Phi công không dựa vào trí nhớ. Họ có **danh sách kiểm tra**, đọc to từng dòng, và chỉ một dòng hỏng là không bay. Bài này là danh sách đó cho robot: một thứ tự bật, một chuỗi thử bánh, và một chương trình trả lời **GO** hoặc **NO-GO**.

## 28.3.2. Hình dung {#hinh-dung}

```mermaid
flowchart LR
    A["1. Nguồn,<br/>nút dừng khẩn"] --> B["2. Vi điều khiển"]
    B --> C["3. Cảm biến"]
    C --> D["4. TF, odometry"]
    D --> E["5. AMCL"]
    E --> F["6. Nav2"]
    F --> G["7. Nhiệm vụ"]
    A -.->|"mỗi mũi tên là một<br/>câu hỏi phải đạt"| B
```

Tầng sau chỉ có ý nghĩa khi tầng trước đúng. Chỉnh tham số Nav2 trong khi bánh trái quay ngược là phí cả ngày.

## 28.3.3. Giải phẫu {#giai-phau}

Ý tưởng về thứ tự bật và chuỗi thử bánh trong bài phỏng theo chương *Sim-to-Real* của [ROS 2: Zero to Robot](https://pouya-mansournia.github.io/ros2-zero-to-robot/) (Pouya Mansournia, CC BY 4.0), viết lại cho Humble và cho xe của sách, thêm phần kiểm tra tự động.

**Trước khi có điện,** mười dòng đọc bằng mắt và tay:

1. Xe **kê trên giá**, hai bánh không chạm gì.
1. Nút dừng khẩn trong tầm tay, và đã thử: bấm thì mạch động cơ mất điện.
1. Ốc bánh, dây encoder, dây LiDAR chắc; không dây nào chạm bánh.
1. Pin đo được trên 3.6 V mỗi cell.
1. Hai đầu dây nguồn không đảo cực.
1. Giới hạn dòng của driver đã đặt.
1. Watchdog có trong firmware đang nạp ([bài 28.1](chon-may-tinh.md)).
1. Không node nào đang gửi `/cmd_vel`.
1. Tốc độ tối đa trong `controllers.yaml` đặt tạm 0.1 m/s.
1. Sàn thử trống 3 m mỗi phía, không có người và thú nuôi.

**Sau khi có điện,** để máy hỏi. `preflight` đứng nghe 3 giây rồi trả lời mười câu:

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/preflight.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/preflight.py:checks"
```

Mã thoát bằng 0 chỉ khi đạt hết, nên nó ghép được vào script: `ros2 run my_robot_apps preflight && ros2 launch my_robot_bringup nav.launch.py`.

## 28.3.4. Làm từng bước {#vi-du-so}

**Bước 1. Từng bánh một, xe trên giá.** Tốc độ thấp, **một** thay đổi mỗi lần:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
```

| Hỏi | Phải thấy | Sai thì |
| --- | --- | --- |
| Bánh trái quay chiều nào? | lăn về phía trước | đổi hai dây động cơ trái |
| Bánh phải? | lăn về phía trước | đổi hai dây động cơ phải |
| Số xung hai bánh | cùng **tăng** | đổi kênh A, B của encoder bánh đó |
| `/odom` `linear.x` | xấp xỉ +0.05 | xem lại hai dòng trên |

Rồi thử `"{angular: {z: 0.5}}"`: bánh trái lùi, bánh phải tiến (quay ngược chiều kim đồng hồ nhìn từ trên).

Bánh quay đúng mà xung **giảm** là trường hợp nguy hiểm nhất: PID đọc ngược dấu, càng sửa càng sai, bánh tăng tốc tới hết cỡ. Vì vậy phải thử trên giá.

**Bước 2. Thử dừng, xe vẫn trên giá.** Cho chạy 0.1 m/s rồi lần lượt:

1. Ctrl+C chương trình gửi lệnh. Dừng trong 0.5 s.
2. `kill -9` controller. Dừng.
3. Rút USB hoặc tắt Wi-Fi. Dừng nhờ watchdog trong vi điều khiển.
4. Bấm nút dừng khẩn. Dừng **ngay**.

Trượt một dòng là chưa được xuống đất.

**Bước 3. Xuống đất, tăng dần:** 0.05, 0.10, 0.20, 0.30 m/s, mỗi mức đi 1 m. Có tiếng lạ, rung, hay lệch hướng thì dừng ở mức đó và tìm nguyên nhân.

**Bước 4. Hiệu chỉnh hai con số.** Đi thẳng 2 m, đo bằng thước; quay 5 vòng, đếm bằng vạch trên sàn. Công thức ở [bài 7.4](hieu-chinh-banh.md):

\[
r=r_{\text{cũ}}\,\frac{d_{\text{thật}}}{d_{\text{odom}}}
\]

Coi chừng áp dụng ngược. Odometry báo 5 m mà xe chỉ đi 4.8 m nghĩa là mỗi vòng bánh đi được **ít** hơn bạn tưởng, vậy bán kính thật **nhỏ** hơn: \(0.055\times\frac{4.8}{5}=0.0528\) m. Bản gốc của chuỗi thử này nhân với \(\frac{5}{4.8}\), và như vậy lần sau sai số tăng gấp đôi. Mẹo tự kiểm: sửa xong thì đi lại, sai số phải **nhỏ đi**.

**Bước 5. Chạy preflight.** Đây là kết quả khi mọi thứ đúng (trong mô phỏng, `-p use_sim_time:=true`):

```text
$ ros2 run my_robot_apps preflight
PASS  /scan at 8 Hz or more                10.0 Hz
PASS  /scan has the right time             off by at most 0.07 s
PASS  /odom at 30 Hz or more               50.0 Hz
PASS  /odom has the right time             off by at most 0.02 s
PASS  half of the LiDAR rays come back     100 %
PASS  odom -> base_footprint               found
PASS  odom -> laser_frame                  found
PASS  nobody is driving                    v=0.00 w=0.00
PASS  the robot stands still               0.000 m/s
PASS  one node at most owns /cmd_vel       none
GO
```

**Bước 6. Làm hỏng một thứ.** Chạy lại mà quên `use_sim_time`:

```text
PASS  /scan at 8 Hz or more                10.0 Hz
FAIL  /scan has the right time             off by at most 1798376671.33 s
...
NO-GO
```

LiDAR vẫn chạy đều, chỉ là **giờ** sai: đúng loại lỗi mà nhìn `ros2 topic hz` không thấy. Trên xe thật, dòng này hỏng khi đồng hồ ESP32 chưa đồng bộ ([bài 10.2](dong-bo-gio.md)) và khi hai máy tính lệch giờ nhau. Sửa bằng `chrony`.

**Bước 7. Tự bật khi có điện.** Khi đã tin, cho `systemd` bật bringup lúc khởi động máy. File mẫu và giải thích từng dòng ở [bài 1.3](tien-trinh.md). Chỉ tự bật **cảm biến và bánh**; đừng tự bật nhiệm vụ. Robot tự lăn đi khi ai đó cắm pin là tai nạn chờ sẵn.

**Bước 8. Ghi sổ.** Một dòng mỗi lần chạy: ngày, phiên bản code (`git rev-parse --short HEAD`), pin lúc đầu và cuối, chuyện lạ. Và một bag:

```bash
ros2 bag record -o ~/bags/$(date +%F-%H%M) /scan /odom /imu /tf /tf_static /cmd_vel /diagnostics /rosout
```

## 28.3.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Trên giá chạy đúng, xuống đất lệch sang một bên | Một bánh trượt, hoặc bánh mắt trâu kẹt | Đổi chỗ hai bánh: hướng lệch đổi theo thì do bánh |
| Preflight đạt hết mà RViz thấy laser xoay loạn khi quay | `laser_joint` xoay sai trong URDF | Bốn phép đo ở [bài 6.6](gazebo-cam-bien.md) |
| `half of the LiDAR rays come back` hỏng ở sảnh lớn | Phòng to hơn tầm LiDAR, hoặc nhiều kính | Không phải lỗi phần cứng. Hạ ngưỡng và ghi lý do |
| `one node at most owns /cmd_vel` in ra hai tên | Quên tắt teleop, hoặc Nav2 bật hai lần | Tắt một; hoặc dùng `twist_mux`, [bài 28.5](an-toan-nhieu-lop.md) |
| Hôm qua chạy, hôm nay không | Phần cứng lỏng, hoặc ai đó cập nhật gói | Sổ ghi chép ở Bước 8 |

## 28.3.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Vì sao preflight kiểm tra cả "robot đứng yên" lẫn "không ai đang lái"?</summary>

Vì hai điều đó độc lập. Có người gửi lệnh mà xe đứng yên: bánh kẹt hoặc mất điện, và xe sẽ **vọt đi** ngay khi có điện lại. Không ai gửi mà xe vẫn trôi: watchdog hỏng, hoặc encoder nhiễu.
</details>

<details markdown="1">
<summary>2. Quay 5 vòng thật, odometry báo 4.6 vòng. <code>wheel_separation</code> cũ 0.223. Số mới?</summary>

\(L=L_{\text{cũ}}\frac{\theta_{\text{odom}}}{\theta_{\text{thật}}}=0.223\times\frac{4.6}{5}=0.205\) m. Odometry chia cho \(L\), nên muốn góc báo lớn lên thì \(L\) phải nhỏ đi.
</details>

<details markdown="1">
<summary>3. Bài tập: thêm câu hỏi thứ mười một, "pin trên 11.1 V".</summary>

Đăng ký `/battery`, lưu message cuối vào `self.last["battery"]`. Trong `checks()`: `volts = self.last["battery"].voltage if "battery" in self.last else 0.0`, rồi `yield "battery above 11.1 V", volts > 11.1, f"{volts:.1f} V"`. Không có số đo thì **FAIL**: không biết pin còn bao nhiêu cũng là lý do để không chạy.
</details>
