# 28.4. Chẩn đoán: robot tự nói mình có khỏe không

## 28.4.1. Tại sao cần {#tai-sao-can}

Preflight trả lời một lần, trước khi chạy. Nhưng LiDAR có thể chết ở phút thứ 20. Cần một node **hỏi liên tục**, nói ra bằng ngôn ngữ chung mà mọi công cụ hiểu, và quan trọng nhất: **quyết định** xe có được phép chạy tiếp hay không.

Ngoài ra, khi có 5 robot, bạn không thể mở 5 terminal. Mỗi robot phải tự báo được một câu: khỏe, yếu, hay hỏng, và vì sao.

## 28.4.2. Hình dung {#hinh-dung}

Y tá trực đêm. Cứ 0.1 s bắt mạch một lần (scan còn tới không, odom còn tới không, pin còn bao nhiêu). Có gì xấu thì báo **ngay**. Bệnh nhân đỡ rồi thì vẫn theo dõi thêm 2 giây mới cho dậy.

```mermaid
flowchart LR
    S["/scan"] --> H["health_monitor"]
    O["/odom"] --> H
    B["/battery"] --> H
    H -->|"judge()"| L["mức: OK, SLOW, STOP"]
    L -->|"/diagnostics 1 Hz"| D["người và công cụ xem"]
    L -->|"/health"| F["đội xe, giao diện"]
    L -->|"/speed_limit"| N["Nav2 chạy chậm lại"]
    L -->|"/stop 10 Hz"| M["twist_mux khóa bánh"]
```

## 28.4.3. Giải phẫu {#giai-phau}

**Luật tách khỏi ROS,** đúng cách của [bài 3.3](cong-an-toan.md), nên test được trong một mili giây:

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/health_logic.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/health_logic.py:rules"
```

Mỗi ngưỡng có gốc của nó, không phải số đẹp:

- `scan_timeout` 0.5 s: LiDAR 10 Hz, mất 5 vòng liền mới coi là chết. Mất một hai vòng là chuyện thường của Wi-Fi.
- `volt_slow` 10.8 V: pin 3S, tức 3.6 V mỗi cell, còn khoảng 20 %. Đủ để về trạm.
- `volt_stop` 9.9 V: 3.3 V mỗi cell. Xả dưới mức này thì hỏng pin.

`judge` gom **mọi** lý do chứ không dừng ở lý do đầu tiên, rồi lấy mức xấu nhất. Người sửa cần thấy cả danh sách.

**Chốt.** Tin xấu có hiệu lực ngay, tin tốt phải giữ được 2 giây:

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/health_logic.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/health_logic.py:latch"
```

Không có chốt thì dây LiDAR chập chờn sẽ làm xe giật, dừng, giật, dừng nhiều lần mỗi giây. Chốt bắt đầu ở `STOP`: robot mới bật thì **chưa** được phép chạy, cho tới khi chứng minh được là khỏe.

**`/diagnostics`: chuẩn chung.** `diagnostic_updater` gom và phát hộ, bạn chỉ viết hàm báo cáo:

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/health_monitor.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/health_monitor.py:updater"


--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/health_monitor.py:report"
```

Vì sao có cả `/diagnostics` lẫn `/health`? `/diagnostics` cho **người**: chữ, đủ chi tiết, mọi package đều phát vào đó. `/health` cho **máy**: hằng số, tốc độ tối đa, đọc bằng một dòng code.

**Nhịp tim.** Dòng quan trọng nhất trong timer là dòng phát `stop`:

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/health_monitor.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/health_monitor.py:timer"
```

Nó phát `stop = False` **mười lần mỗi giây**, kể cả khi mọi thứ tốt. Bên nhận coi im lặng là "dừng". Nhờ vậy chính y tá chết thì xe cũng dừng. Ngược lại, thiết kế "chỉ báo khi có chuyện" sẽ im lặng đúng lúc cần nói nhất.

Còn một cái bẫy ở dòng gần cuối: với Nav2, `speed_limit = 0` nghĩa là **không giới hạn**, không phải đứng yên. Vì vậy khi `STOP`, node này không gửi giới hạn nào cả mà dùng khóa.

## 28.4.4. Làm từng bước {#vi-du-so}

**Bước 1. Chạy test của luật** (không cần robot, không cần ROS):

```bash
cd ~/my_robot_ws/src/my_robot_apps && python3 -m pytest -q test/test_health_logic.py     # 5 passed
```

**Bước 2. Bật cùng mô phỏng và đọc báo cáo:**

```bash
ros2 launch my_robot_bringup sim.launch.py drive:=control
ros2 launch my_robot_bringup safety.launch.py
ros2 topic echo --once /diagnostics
```

```text
status:
- level: "\0"
  name: 'health_monitor: drive permission'
  message: fit to drive
  hardware_id: my_robot
  values:
  - {key: 'scan age [s]', value: '0.09'}
  - {key: 'odom age [s]', value: '0.02'}
  - {key: 'battery [V]',  value: 'no gauge'}
```

`level: "\0"` là số 0 in ra dưới dạng byte, tức OK. Xem cho dễ thì dùng `ros2 run rqt_robot_monitor rqt_robot_monitor`.

**Bước 3. Giả vờ pin yếu:**

```bash
ros2 topic pub -r 5 /battery sensor_msgs/msg/BatteryState "{voltage: 10.5}"
```

```text
[health_monitor]: STOP no scan for inf s       ← vừa bật, chưa nghe thấy gì
[health_monitor]: OK
[health_monitor]: SLOW battery low: 10.5 V
```

Trong lúc Nav2 đang chạy tới bếp, tốc độ tụt từ 0.30 xuống **0.12 m/s** mà không ai đụng vào Nav2: `controller_server` tự nghe `/speed_limit`.

**Bước 4. Tắt LiDAR** bằng cách `kill` node bridge, và xem `/health` chuyển sang `level: 2` cùng lý do. Đo xe dừng sau bao lâu ở [bài sau](an-toan-nhieu-lop.md).

**Bước 5. Thêm chỗ khám khác.** Mỗi hàm `updater.add(tên, hàm)` là một dòng trong bảng. Những dòng đáng có trên xe thật:

| Dòng | Lấy từ | WARN khi | ERROR khi |
| --- | --- | --- | --- |
| Nhiệt độ CPU | `/sys/class/thermal/thermal_zone0/temp` | > 70 °C | > 80 °C |
| Ổ đĩa trống | `shutil.disk_usage("/")` | < 10 % | < 3 % |
| Lệch giờ với ESP32 | stamp của `/odom` so với giờ máy | > 50 ms | > 200 ms |
| Độ tin định vị | đường chéo covariance của `/amcl_pose` | > 0.1 m² | > 0.5 m² |

## 28.4.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Luôn báo `no scan` dù `/scan` đang chạy | QoS: LiDAR *Best Effort*, node đăng ký *Reliable* | `qos_profile_sensor_data` |
| Tuổi của scan âm hoặc hàng tỉ giây | So stamp của message với giờ của máy khác | Dùng **giờ nhận được** (`time.monotonic()`), như ở đây |
| Xe giật cục khi cảm biến chập chờn | Không có chốt | `Latch` |
| Ai cũng quen với chữ WARN màu vàng nên không đọc nữa | Ngưỡng quá nhạy | WARN mà không ai cần làm gì thì phải là OK |
| Mọi thứ OK mà robot vẫn hỏng | Chỉ đo "còn sống", không đo "còn đúng" | Thêm phép so chéo: gyro với odometry, laser với bản đồ |

## 28.4.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Vì sao "không có đồng hồ đo pin" lại không phải lỗi?</summary>

Không biết khác với xấu. Xe mô phỏng không có pin; nếu coi là lỗi thì không bao giờ chạy được. Nhưng nó được **ghi ra** (`no gauge`), để người vận hành xe thật nhận thấy là thiếu. Trong preflight của xe thật thì ngược lại, nên coi là hỏng.
</details>

<details markdown="1">
<summary>2. Đặt <code>calm = 0</code>. Test nào trong <code>test_health_logic.py</code> hỏng?</summary>

Test chốt: nó đòi ở 1.9 s vẫn phải là `STOP`. Đó là công dụng của test: ý định "phải chờ" được ghi lại dưới dạng chạy được, người sửa sau không vô tình xóa mất.
</details>

<details markdown="1">
<summary>3. Bài tập: thêm luật "bánh kẹt": có lệnh trên 0.1 m/s mà odometry dưới 0.02 m/s liên tục 1 giây.</summary>

Thêm tham số `stuck_for: float` vào `judge` (giây kẹt liên tục, tính ở node), và `if stuck_for > rules.stuck_time: found.append((STOP, ...))`. Phần đếm thời gian kẹt đã có mẫu ở [bài 3.11](bai-tap-bao-ket.md). Viết test trước.
</details>
