# 28.5. An toàn nhiều lớp

## 28.5.1. Tại sao cần {#tai-sao-can}

Nav2 đã tránh vật cản. Vậy cần thêm gì nữa? Câu trả lời ngắn: Nav2 là phần mềm, và phần mềm chết.

Sách đã thử đúng điều đó. Xe đang chạy 0.29 m/s, giết một node trong Nav2 (`velocity_smoother`). Kết quả: **6 giây sau xe vẫn chạy 0.29 m/s**, đã đi 1.72 m, và sẽ đi tới khi đụng tường. Không có lỗi nào trong thuật toán. Chỉ là người gửi lệnh "dừng" đã không còn.

Bài này thêm ba lớp phần mềm giữa Nav2 và bánh xe, rồi làm lại thí nghiệm.

## 28.5.2. Hình dung {#hinh-dung}

Phô mai Thụy Sĩ: lát nào cũng có lỗ. Xếp nhiều lát thì lỗ hiếm khi thẳng hàng.

```mermaid
flowchart LR
    N["Nav2<br/>velocity_smoother"] -->|"cmd_vel_smoothed"| C["Lớp 1<br/>collision_monitor"]
    C -->|"cmd_vel_nav_safe"| T["Lớp 2<br/>twist_mux"]
    K["bàn phím<br/>ưu tiên 100"] --> T
    H["health_monitor<br/>khóa stop, 10 Hz"] --> T
    T -->|"cmd_vel"| D["Lớp 3<br/>diff_drive_controller<br/>hạn chờ 0.5 s"]
    D --> E["Lớp 4<br/>watchdog trong ESP32"]
    E --> P["Lớp 5<br/>nút dừng khẩn cắt điện"]
```

Quy tắc xếp lớp: **lớp sau không được phụ thuộc vào lớp trước còn sống**. Mỗi lớp coi im lặng là "dừng".

## 28.5.3. Giải phẫu {#giai-phau}

**Lớp 1: `collision_monitor`.** Đọc thẳng `/scan`, không qua costmap, không qua planner. Hai vùng đa giác gắn vào thân xe:

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/config/safety.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/config/safety.yaml:monitor"
```

Vùng chậm dài bao nhiêu là đủ? Quãng dừng khi thấy vật ở tốc độ \(v\) (m/s), phản ứng mất \(t_r\) (s), phanh \(a\) (m/s²):

\[
d=v\,t_r+\frac{v^2}{2a}
\]

Với \(v=0.3\), \(t_r=0.2\) (một vòng quét cộng xử lý), \(a=1.0\): \(d=0.06+0.045=0.105\) m. Vùng chậm bắt đầu cách mũi xe 0.48 m, dư gấp bốn. Chạy nhanh gấp đôi thì \(d=0.12+0.18=0.30\) m: quãng phanh tăng theo **bình phương**.

**Lớp 2: `twist_mux`.** Một và chỉ một node được ghi vào `/cmd_vel`. Ai được nói thì theo thứ tự ưu tiên:

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/config/safety.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/config/safety.yaml:mux"
```

Khóa `health` là chỗ hay nhất. `timeout: 0.5` làm cho nó khóa trong **hai** trường hợp: khi nhận `true`, và khi **không nhận gì** trong 0.5 s. Node giám sát ở [bài 28.4](chan-doan.md) phát mười lần mỗi giây, nên nó chết là bánh khóa.

**Lớp 3** là `cmd_vel_timeout` của [bài 8.8](ros2-control-xe.md). **Lớp 4** là [watchdog trong vi điều khiển](chon-may-tinh.md). **Lớp 5** là cái nút đỏ, và nó phải là phần cứng.

**Ba hạn chờ phải nối đuôi nhau, lớp trong ngắn hơn lớp ngoài?** Không cần. Điều cần là tổng thời gian xấu nhất nhân tốc độ vẫn nhỏ hơn khoảng trống trước mũi xe.

## 28.5.4. Làm từng bước {#vi-du-so}

**Bước 1. Bật cả chuỗi,** Nav2 xuất ra `cmd_vel_smoothed` thay cho `cmd_vel`:

```bash
ros2 launch my_robot_bringup sim.launch.py drive:=control
ros2 launch my_robot_bringup safety.launch.py
ros2 launch my_robot_bringup nav.launch.py cmd_out:=cmd_vel_smoothed rviz:=true
```

**Bước 2. Kiểm tra chỉ có một chủ:** `ros2 topic info /cmd_vel` phải in `Publisher count: 1`.

**Bước 3. Giết từng thứ khi xe đang chạy 0.3 m/s, đo quãng xe còn đi.** Hai dòng dưới là số đo thật của sách:

| Giết | Các lớp đang có | Dừng sau | Đi thêm |
| --- | --- | --- | --- |
| `velocity_smoother` | không lớp nào, plugin Gazebo | **không dừng** | 1.72 m sau 6 s, vẫn chạy |
| nguồn `/scan` | cả ba lớp phần mềm | 0.86 s | 0.20 m |

0.86 s từ đâu ra? 0.5 s để giám sát kết luận scan đã chết, 0.1 s tới nhịp timer kế tiếp, 0.3 s giảm tốc từ 0.3 về 0 ở 1 m/s². Cộng lại 0.9 s. Quãng đường 0.20 m, vẫn nằm trong nửa mét trống trước mũi.

**Bước 4. Một điều không như tài liệu gợi ý.** Khi scan chết, `collision_monitor` của Humble **bỏ qua** dữ liệu cũ hơn `source_timeout` và coi như không có vật cản. Nó không dừng xe. Lớp cứu ở thí nghiệm trên là khóa của `twist_mux`. Bản Jazzy sửa điều này: mất nguồn thì chặn. Bài học: **đừng tin một lớp an toàn mà bạn chưa tự tay giết thử**.

**Bước 5. Giành lái.** Trong lúc Nav2 đang chạy, mở teleop ghi vào `cmd_vel_key`:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_key
```

Xe theo bạn ngay. Buông phím 0.3 s, Nav2 lái tiếp. Để ý: bàn phím **không** đi qua `collision_monitor`, nên người lái đâm được vào tường. Đó là lựa chọn có chủ ý, để còn gỡ được xe khi laser thấy ma. Khóa `stop` thì chặn cả hai.

**Bước 6. Lập bảng của xe bạn.** Mỗi dòng một thứ có thể chết, cột bên cạnh là lớp nào bắt được, cột cuối là quãng đường đo được. Ô nào trống là lỗ hổng:

| Cái chết | Lớp bắt được |
| --- | --- |
| Nav2 treo | 2 (nguồn `navigation` hết hạn 0.3 s), 3 |
| LiDAR rút dây | 2 (khóa `health`) |
| `health_monitor` chết | 2 (khóa hết hạn) |
| `twist_mux` chết | 3 |
| Máy tính mất điện | 4 |
| ESP32 treo | watchdog phần cứng của chip, rồi 5 |
| MOSFET chập, bánh quay mãi | chỉ còn 5 |

Dòng cuối là lý do nút dừng khẩn không được đi qua phần mềm.

**Đừng lùi ngay khi thấy vật.** Phản xạ "gặp vật thì lùi" nghe hợp lý, nhưng phía sau xe thường không có cảm biến, và người ta hay đứng ở đó. Dừng lại trước; để cây hành vi quyết định lùi sau khi đã chờ ([bài 17.3](cay-hanh-vi.md)).

## 28.5.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Xe đứng im sau khi bật lớp an toàn | Quên `cmd_out:=cmd_vel_smoothed`, hai chuỗi không nối nhau | `ros2 topic info` từng chặng |
| Xe chạy chậm mãi trong hành lang hẹp | Vùng chậm rộng hơn hành lang | Thu hẹp bề ngang `slow_zone`, giữ chiều dài |
| Dừng vô cớ khi quay | Vùng dừng chạm tường bên cạnh | Vùng dừng chỉ hơn thân xe 4–5 cm |
| `collision_monitor` chết khi nạp tham số chép từ Jazzy | `points` và `min_points` đổi dạng giữa hai bản | [Bài 28.8](doi-ban-ros.md) |
| Khóa không nhả dù mọi thứ OK | Không ai phát `/stop` | `health_monitor` phải đang chạy |
| Lệnh cũ còn nằm lại, xe giật một cái khi nhả khóa | Nguồn vẫn gửi trong lúc khóa | Đúng thiết kế, nhưng hãy giới hạn gia tốc ở lớp 3 |

## 28.5.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Xe chạy 0.8 m/s, cùng các hạn chờ trên. LiDAR chết. Xe đi thêm bao xa, trường hợp xấu?</summary>

Chờ \(0.5+0.1=0.6\) s ở 0.8 m/s là 0.48 m, phanh \(\frac{0.8^2}{2\times1}=0.32\) m: tổng 0.80 m. Xa hơn vùng chậm. Phải rút `scan_timeout` xuống 0.25 s (LiDAR nhanh hơn) hoặc giảm tốc độ.
</details>

<details markdown="1">
<summary>2. Có người gộp cả ba lớp vào một node cho gọn. Mất gì?</summary>

Mất tính độc lập. Một lỗi làm chết node đó là mất cả ba lớp cùng lúc. Các lỗ trên lát phô mai thẳng hàng.
</details>

<details markdown="1">
<summary>3. Bài tập: đo ba dòng đầu của bảng ở Bước 6 trong mô phỏng.</summary>

Cho xe chạy tới bếp, ghi `/odom`, rồi `kill -9` đúng tiến trình (`pgrep -af twist_mux`). Tính từ bag: thời gian từ lúc giết tới lúc tốc độ dưới 0.01 m/s, và quãng đường. Làm ba lần, lấy lần xấu nhất chứ không lấy trung bình.
</details>
