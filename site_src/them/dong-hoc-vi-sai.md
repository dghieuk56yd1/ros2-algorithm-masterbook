# Làm thêm: kiểm công thức trên chiếc xe của bạn

Công thức chỉ đáng tin khi máy cho ra đúng số bạn vừa tính tay. Xe ở [[gazebo-the-gioi]] có hai bánh, và `/joint_states` báo tốc độ từng bánh.

**Bước 1. Tính trước.** Lệnh \(v=0.2\) m/s, \(\omega=0.5\) rad/s, với \(r=0.055\) m, \(L=0.223\) m:

\[
\dot\phi_l=\frac{0.2-0.5\times0.1115}{0.055}=2.623,\qquad
\dot\phi_r=\frac{0.2+0.5\times0.1115}{0.055}=4.650\ \text{rad/s}
\]

**Bước 2. Hỏi máy.** Ba terminal:

```bash
ros2 launch my_robot_bringup sim.launch.py drive:=control
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.5}}"
ros2 topic echo --once /joint_states
```

```text
name: [left_wheel_joint, right_wheel_joint]
velocity: [2.6227272727512556, 4.649999999960698]
```

Khớp tới chữ số thứ chín. Mô phỏng không biết công thức của bạn; bộ điều khiển đã tính bằng đúng công thức đó, và bánh quay đúng như nó đòi.

**Bước 3. Đoán rồi mới thử.** Với mỗi dòng dưới đây, ghi hai con số ra giấy **trước** khi gửi lệnh:

| \(v\) (m/s) | \(\omega\) (rad/s) | \(\dot\phi_l\) | \(\dot\phi_r\) | Xe làm gì |
| --- | --- | --- | --- | --- |
| 0 | 1.0 | | | |
| 0.1115 | 1.0 | | | |
| −0.1 | 0 | | | |

??? question "Đáp án"
    | \(v\) | \(\omega\) | \(\dot\phi_l\) | \(\dot\phi_r\) | Xe làm gì |
    | --- | --- | --- | --- | --- |
    | 0 | 1.0 | −2.027 | 2.027 | quay tại chỗ, ngược chiều kim đồng hồ |
    | 0.1115 | 1.0 | 0 | 4.055 | xoay quanh bánh trái, vì \(v=\omega L/2\) |
    | −0.1 | 0 | −1.818 | −1.818 | lùi thẳng |

??? question "Bài tập. Muốn xe chạy vòng tròn bán kính 0.5 m quanh cái bàn, mỗi vòng 20 giây. Gửi lệnh gì? Hai bánh quay bao nhiêu? Có vượt 10 rad/s không?"
    \(\omega=2\pi/20=0.314\) rad/s, \(v=\omega R=0.157\) m/s. Bánh trái \((0.157-0.314\times0.1115)/0.055=2.22\), bánh phải \(3.49\) rad/s. Còn xa 10 rad/s.

    Nếu xe không về đúng chỗ sau một vòng thì xem đồng hồ: 20 giây của **mô phỏng**, không phải của bạn.
