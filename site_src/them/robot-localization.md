# Làm thêm: gộp encoder với con quay trên xe mô phỏng

Ở [[hieu-chinh-banh]] ta đã cố ý khai khoảng cách hai bánh sai 5 %. Lần này **giữ nguyên lỗi đó**, và xem con quay hồi chuyển (gyro) cứu được bao nhiêu.

Con quay đo thẳng tốc độ xoay của thân xe. Nó không biết \(L\) là gì, nên \(L\) sai cũng không ảnh hưởng tới nó. Vậy chia việc: **bánh xe lo tốc độ tiến, gyro lo tốc độ quay.**

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/config/ekf.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/config/ekf.yaml"
```

Bảng 15 ô `true`, `false` trông khó hiểu nhưng chỉ nói một điều: lấy gì của ai. `odom0` chỉ có hai ô `true`, \(v_x\) và \(v_y\) (bằng 0 vì xe không trượt ngang). `imu0` chỉ có một ô, \(\omega_z\). **Không** lấy \(x,y,\theta\) của odometry: những số đó đã trộn \(L\) sai vào rồi.

**Bước 1.** Trong `controllers.yaml`: `wheel_separation_multiplier: 1.05`, và `enable_odom_tf: false`, vì giờ EKF phát `odom → base_footprint`. Quên dòng thứ hai thì hai node cùng phát một cạnh, xe nhấp nháy trong RViz.

**Bước 2.** Bật:

```bash
ros2 launch my_robot_bringup sim.launch.py drive:=control
ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_filter_node \
  -p use_sim_time:=true --params-file $(ros2 pkg prefix --share my_robot_bringup)/config/ekf.yaml
ros2 run my_robot_apps square --ros-args -p use_sim_time:=true
```

**Bước 3. So với sự thật** (`ign model -m my_robot -p`). Lái một hình vuông 1 m, chạy hai lần. Hai lần, xe đi **y hệt nhau** tới hàng 0.1 mm; chỉ có gyro là khác:

| | \(x\) (m) | \(y\) (m) | góc | cách chỗ thật |
| --- | --- | --- | --- | --- |
| Thật | 0.167 | −0.132 | 18.1° | |
| `/odom`, chỉ có bánh | 0.000 | 0.000 | 0.1° | **21 cm** |
| `/odometry/filtered`, lần 1 | 0.134 | −0.112 | 13.7° | 3.9 cm |
| `/odometry/filtered`, lần 2 | 0.203 | −0.144 | 23.4° | 3.8 cm |

Vị trí tốt hơn 5 lần. Nhưng góc vẫn sai 4° tới 5°, lần thiếu lần thừa. Ai gây ra?

**Bước 4. Truy tới cùng.** Lúc xe đứng yên trước khi chạy, `/odometry/filtered` vẫn báo đang quay, trung bình **0.0027 rad/s**. Đó là **bias** của gyro: đứng yên mà vẫn nói là quay. Mỗi lần bật, bias một khác, kể cả đổi dấu. (Trong mô phỏng, sách cố ý cho gyro bias khoảng 0.003 rad/s, xem `gazebo.xacro`; con quay rẻ tiền thật thường tệ hơn.) Nhỏ, nhưng cộng dồn 42 giây:

\[
0.0027\ \text{rad/s}\times42.3\ \text{s}=0.115\ \text{rad}=6.6°
\]

Trừ nó đi, dùng dữ liệu của lần 2:

| Bias ước lượng từ | Bias (rad/s) | Góc sau khi trừ | Sai |
| --- | --- | --- | --- |
| Không trừ | – | 23.4° | 5.3° |
| 3.9 s đứng yên lúc đầu | 0.0027 | 17.0° | 1.1° |
| 13.3 s đứng yên lúc cuối | 0.0023 | 18.0° | **0.1°** |

Đứng yên lâu hơn thì trung bình ít nhiễu hơn, bias đúng hơn. Vì vậy firmware nào cũng bắt robot **đứng im vài giây khi bật nguồn**. Đẩy xe trong lúc đó là hỏng cả buổi chạy.

**Ba kết luận mang đi:**

1. Gộp cảm biến không thay cho hiệu chỉnh. Sửa \(L\) trước ([[hieu-chinh-banh]]), rồi mới gộp. Gyro dành cho thứ không hiệu chỉnh được: bánh trượt.
2. EKF không tự trừ bias giùm bạn. `robot_localization` không có bias trong trạng thái. Hãy trừ ở firmware, hoặc dùng bộ lọc có ước lượng bias ([[eskf]]).
3. Gazebo gửi `angular_velocity_covariance` toàn số 0, và bộ lọc hiểu là "tin tuyệt đối". Cảm biến thật mà để số 0 thì cũng vậy. Hãy điền phương sai đo được lúc đứng yên.

??? question "Bài tập 1. Bias 0.0023 rad/s chưa trừ, robot chạy 10 phút. Góc trôi bao nhiêu? Ai cứu?"
    \(0.0023\times600=1.38\) rad, tức **79°**. Không bộ gộp encoder với gyro nào cứu được, vì cả hai đều chỉ đo thay đổi. Phải có thứ nhìn ra ngoài: LiDAR với bản đồ (AMCL), hoặc la bàn.

??? question "Bài tập 2. Bật thêm ô \(\omega_z\) của `odom0` thành `true`. Góc cuối sẽ nằm ở đâu?"
    Giữa hai nguồn, gần nguồn có phương sai nhỏ hơn. Ở đây gyro báo phương sai 0 nên kết quả gần như không đổi. Nếu bạn điền phương sai gyro thật (\(0.005^2=2.5\cdot10^{-5}\)) còn bánh là 0.01, thì bánh chỉ kéo được \(\frac{2.5\cdot10^{-5}}{0.01+2.5\cdot10^{-5}}\approx0.25\) %. Hai nguồn **mâu thuẫn có hệ thống** thì lấy trung bình không làm nó đúng hơn: bỏ nguồn sai.
