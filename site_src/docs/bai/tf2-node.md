# 5.3. Viết node phát và node hỏi TF

## 5.3.1. Tại sao cần {#tai-sao-can}

[Bài 5.2](tf2.md) giải thích cây khung tọa độ. Bài này viết nó ra thành code, vì hai việc sau bạn sẽ gặp ở mọi robot:

- **Phát** một cạnh: firmware đếm encoder, còn ai đó phải nói `odom → base_footprint` cho phần còn lại của hệ thống.
- **Hỏi** một phép đổi: LiDAR thấy một điểm cách 2 m trước mũi, điểm đó ở đâu trong phòng?

Khi hỏi, có một lỗi mà gần như ai cũng gặp ở lần đầu: `Lookup would require extrapolation into the future`. Cuối bài bạn sẽ tự tay tạo ra nó, rồi sửa nó.

## 5.3.2. Hình dung {#hinh-dung}

TF là một **cuốn sổ chung**. Người phát ghi từng dòng "lúc 10:00:00.033, xe ở đây". Người hỏi chép cả cuốn sổ về máy mình (đó là `Buffer`), rồi tra tại chỗ, không phải hỏi lại qua mạng.

```mermaid
flowchart LR
    S["tf2_say<br/>TransformBroadcaster"] -->|"/tf, 30 Hz"| L["TransformListener"]
    F["StaticTransformBroadcaster"] -->|"/tf_static, một lần"| L
    L --> B["Buffer<br/>nhớ 10 s"]
    B -->|"lookup_transform<br/>transform"| Q["code của bạn"]
```

## 5.3.3. Giải phẫu {#giai-phau}

**Một cạnh** là một `TransformStamped`: cha, con, giờ, và con đứng ở đâu trong cha.

```python title="docs/scripts/tf2_lab.py"
--8<-- "docs/scripts/tf2_lab.py:edge"
```

Góc yaw đổi sang quaternion bằng \(q_z=\sin\frac{\psi}{2},\ q_w=\cos\frac{\psi}{2}\), hai thành phần kia bằng 0 vì xe chỉ quay quanh trục đứng ([bài 5.1](so3-se3.md)). Quên `rotation.w` thì quaternion bằng 0, và TF2 bỏ dòng đó cùng một lời than phiền trong log.

**Phía phát.** Chiếc xe giả này chạy vòng tròn \(v=0.3\) m/s, \(\omega=0.5\) rad/s, tức bán kính \(R=\frac{v}{\omega}=0.6\) m.

```python title="docs/scripts/tf2_lab.py"
--8<-- "docs/scripts/tf2_lab.py:say"
```

Hai loại broadcaster, khác nhau ở một điểm:

| | `TransformBroadcaster` | `StaticTransformBroadcaster` |
| --- | --- | --- |
| Dùng cho | thứ chuyển động: xe, khớp | thứ bắt vít chết: LiDAR, camera |
| Topic | `/tf` | `/tf_static` |
| Gửi | đều đặn, 30 tới 100 Hz | **một lần** |
| Người tới sau | chờ dòng kế tiếp | vẫn nhận được, nhờ QoS `TRANSIENT_LOCAL` ([bài 4.2](qos.md)) |
| Hỏi tại giờ nào | chỉ trong khoảng đã ghi | giờ nào cũng được |

Trên robot thật bạn hiếm khi viết tay các cạnh cố định: `robot_state_publisher` đọc URDF và phát hộ, xem [bài 6.2](urdf-viet-tay.md). Còn cạnh `odom → base_footprint` thì gần như luôn do odometry của bạn phát.

**Phía hỏi.**

```python title="docs/scripts/tf2_lab.py"
--8<-- "docs/scripts/tf2_lab.py:ask"
```

Bốn điều đáng để ý:

- `TransformListener` tự đăng ký `/tf` và `/tf_static` rồi đổ vào `buffer`. Bạn tạo nó một lần trong `__init__`, không tạo trong callback.
- `import tf2_geometry_msgs` trông như thừa nhưng bắt buộc: nó dạy cho `buffer.transform()` cách đổi một `PointStamped`. Thiếu nó sẽ có lỗi `Type ... is not loaded or supported`.
- `buffer.transform(point, "odom")` đọc khung và **giờ** từ chính `point.header`. Bạn không phải truyền giờ, nên cũng không truyền nhầm được.
- `Time()` nghĩa là "mới nhất có thể", **không phải** "bây giờ".

## 5.3.4. Làm từng bước {#vi-du-so}

**Bước 1.** Mở hai terminal, chạy từ thư mục gốc của repo:

```bash
python3 docs/scripts/tf2_lab.py say     # terminal 1
python3 docs/scripts/tf2_lab.py ask     # terminal 2
```

```text
[tf2_ask]: the point lies at x=2.177 y=0.985 z=0.148 in odom
[tf2_ask]: the robot was at x=0.279 y=0.069, 50 ms ago
[tf2_ask]: the point lies at x=1.726 y=1.982 z=0.147 in odom
[tf2_ask]: the robot was at x=0.499 y=0.268, 34 ms ago
```

**Bước 2. Kiểm tra bằng tay cặp thứ hai.** Xe ở \((0.499,\,0.268)\). Trên vòng tròn bán kính 0.6 m, \(x=0.6\sin\psi\) nên \(\psi=\arcsin\frac{0.499}{0.6}=0.983\) rad. Điểm đo cách tâm xe \(2+0.128=2.128\) m về phía trước:

\[
x=0.499+2.128\cos 0.983=1.679,\qquad y=0.268+2.128\sin 0.983=2.039
\]

Kết quả in ra là \((1.726,\,1.982)\), lệch 7.4 cm. Không phải tính sai. Điểm được đo **100 ms trước**, còn dòng "robot was at" là chỗ xe đứng 34 ms trước: hai mốc cách nhau 66 ms. Trong 66 ms xe quay \(0.5\times0.066=0.033\) rad, và ở khoảng cách 2.13 m thì 0.033 rad là 7.0 cm. Quãng xe đi thêm 2 cm góp nốt phần còn lại. Bài học: xe đang quay thì **lệch vài chục mili giây đã thấy được bằng mắt**.

**Bước 3. Tạo ra lỗi.** Bây giờ hỏi tại `now()`:

```bash
python3 docs/scripts/tf2_lab.py ask now
```

```text
[WARN] [tf2_ask]: Lookup would require extrapolation into the future.  Requested time 1798369908.032552
but the latest data is at time 1798369907.998904, when looking up transform from frame [laser_frame] to frame [odom]
[INFO] [tf2_ask]: the robot was at x=-0.192 y=1.169, 46 ms ago
```

Đọc hai con số trong lỗi: hỏi tại `…908.032`, sổ mới ghi tới `…907.998`. Thiếu 34 ms. Hỏi `now()` **luôn** thiếu như vậy, vì dòng mới nhất bao giờ cũng thuộc về quá khứ.

**Bước 4. Chọn cách hỏi đúng.**

| Bạn muốn biết | Hỏi tại | Viết |
| --- | --- | --- |
| "Điểm cảm biến này ở đâu?" | giờ của dữ liệu | `buffer.transform(msg, "odom", timeout=Duration(seconds=0.1))` |
| "Xe đang ở đâu?" | mới nhất | `buffer.lookup_transform("map", "base_footprint", Time())` |
| "Lúc 5 giây trước xe ở đâu?" | giờ đó | `buffer.lookup_transform("odom", "base_footprint", t)`, trong vòng 10 s |

`timeout` cho phép chờ dòng còn thiếu tới nơi. Trong Python nó chỉ có tác dụng khi node có nhiều thread; [bài 5.2](tf2.md) có bảng đo cho từng trường hợp.

**Bước 5. Xem bằng công cụ có sẵn,** không cần node nào của bạn:

```bash
ros2 run tf2_ros tf2_echo odom laser_frame
ros2 topic echo --once /tf_static
ros2 run tf2_tools view_frames
```

## 5.3.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| `extrapolation into the future` | Hỏi tại `now()` | Hỏi tại giờ của dữ liệu, hoặc `Time()` nếu chỉ cần chỗ đứng mới nhất |
| Lần hỏi đầu tiên luôn lỗi `frame does not exist` | Buffer vừa tạo, chưa có dòng nào | Bình thường. Bắt `TransformException`, bỏ qua, hỏi lại ở lần sau |
| Hỏi trong callback, treo đúng bằng `timeout` rồi vẫn lỗi | Node một thread: đang chờ thì không ai nhận `/tf` | `TransformListener(buffer, node, spin_thread=True)`, hoặc đừng chờ |
| Robot nhảy qua nhảy lại trong RViz | Hai node cùng phát một khung con | `ros2 topic info -v /tf`, tắt một bên |
| Chạy mô phỏng thì mọi lần hỏi đều lỗi thời gian | Node này không bật `use_sim_time` | Bật ở mọi node, xem [bài 6.5](gazebo-the-gioi.md) |
| Kết quả hợp lệ nhưng ngược dấu | Đảo `target` và `source` | `lookup_transform(tới_khung, từ_khung, giờ)` |

## 5.3.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. LiDAR bắt vít trên xe. Ai đó phát cạnh của nó bằng <code>TransformBroadcaster</code> 1 lần một giây. Chuyện gì xảy ra khi đổi một điểm vừa đo?</summary>

Lỗi `into the future` gần như mọi lần, vì cạnh động chỉ hỏi được tới dòng mới nhất, cũ tới 1 giây. Cả chuỗi bị kéo theo cạnh chậm nhất. Đổi sang static thì hết.
</details>

<details markdown="1">
<summary>2. Trong Bước 2, nếu xe đứng yên thì sai lệch 7.4 cm còn không?</summary>

Không. Xe đứng yên thì mọi mốc giờ cho cùng một kết quả. Vì vậy lỗi thời gian **không lộ ra khi thử xe đứng yên**, chỉ lộ khi xe quay.
</details>

<details markdown="1">
<summary>3. Bài tập: cho xe giả chạy hình số 8, và in khoảng cách từ xe tới điểm (1, 0) của <code>odom</code>.</summary>

Đổi dấu \(\omega\) sau mỗi vòng: một vòng mất \(\frac{2\pi}{0.5}=12.6\) s. Phần hỏi: tra `odom ← base_footprint` bằng `Time()`, rồi `math.hypot(1 - x, 0 - y)`. Không cần đổi điểm nào, vì cả hai đã ở trong `odom`.
</details>
