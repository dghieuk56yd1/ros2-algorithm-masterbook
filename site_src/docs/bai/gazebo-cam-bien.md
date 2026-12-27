# 6.6. Gazebo: LiDAR, IMU và nhiễu

## 6.6.1. Tại sao cần {#tai-sao-can}

Cảm biến hoàn hảo dạy bạn thói quen xấu. Code chạy tốt trên tia laser sạch tuyệt đối sẽ gãy ngay ngày đầu gặp LiDAR thật. Vì vậy cảm biến mô phỏng phải **sai một cách có kiểm soát**: sai cỡ nào thì bạn chọn, và bạn đo lại được.

Bài này gắn LiDAR và IMU lên xe, thêm nhiễu, rồi **đo xem nhiễu có đúng như đã khai không**. Cách đo này dùng y nguyên cho cảm biến thật.

![Xe mẫu trong Gazebo: trụ đen trên nóc là LiDAR](../images/sim-robot.jpg)

Trụ đen trên nóc là LiDAR. IMU nằm trong thân nên không thấy trong hình.

## 6.6.2. Hình dung {#hinh-dung}

Hai kiểu sai, và chúng khác nhau về bản chất:

- **Nhiễu** như người run tay: mỗi lần đo lệch một ít, lúc trái lúc phải. Lấy trung bình nhiều lần thì hết.
- **Độ lệch cố định** (bias) như cái cân chỉnh sai: lần nào cũng thừa 0.2 kg. Lấy trung bình một triệu lần vẫn thừa 0.2 kg.

## 6.6.3. Giải phẫu {#giai-phau}

**LiDAR 360 tia,** gắn vào `laser_frame`:

```xml title="docs/scripts/my_robot_ws/src/my_robot_description/urdf/gazebo.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_description/urdf/gazebo.xacro:lidar"
```

| Thẻ | Giá trị | Nghĩa |
| --- | --- | --- |
| `gazebo reference` | `laser_frame` | gắn vào link nào |
| `ignition_frame_id` | `laser_frame` | chữ ghi vào `header.frame_id`. Thiếu thì Gazebo tự đặt một tên dài kiểu `my_robot/base_footprint/lidar`, không có trong cây TF |
| `samples`, góc | 360 tia, −180° tới +179° | bước 1°. Không lấy cả −180° lẫn +180° vì đó là cùng một tia |
| `range` | 0.12 tới 8 m | giống LiDAR rẻ của repo A |
| `stddev` | 0.01 m | nhiễu 1 cm |

**IMU 100 Hz,** với cả nhiễu lẫn độ lệch cho trục \(z\) của con quay:

```xml title="docs/scripts/my_robot_ws/src/my_robot_description/urdf/gazebo.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_description/urdf/gazebo.xacro:imu"
```

Mỗi lần chạy, Gazebo rút ngẫu nhiên một độ lệch quanh 0.003 rad/s, dấu cũng ngẫu nhiên, rồi giữ nguyên tới khi tắt. Con quay thật cũng vậy: mỗi lần bật nguồn một độ lệch khác.

**Mô hình đo.** Với giá trị thật \(x\), độ lệch \(b\), nhiễu có độ lệch chuẩn \(\sigma\):

\[
z_k = x + b + n_k,\qquad n_k\sim\mathcal N(0,\sigma^2)
\]

Trung bình của \(N\) lần đo khi đứng yên có sai số ngẫu nhiên \(\frac{\sigma}{\sqrt N}\), còn \(b\) thì nằm lại nguyên vẹn.

## 6.6.4. Làm từng bước {#vi-du-so}

**Bước 1. Đo LiDAR khi xe đứng yên.** Xe được thả ở \((-2.5,\,-1.5)\), mũi hướng \(+x\). LiDAR nằm trước 0.128 m, tức ở \((-2.372,\,-1.5)\). Gom 96 vòng quét rồi tính trung bình và độ lệch chuẩn của bốn tia:

| Tia | Hướng | Trung bình đo | Tính bằng tay | \(\sigma\) đo |
| --- | --- | --- | --- | --- |
| 0 | −180°, sau lưng | 1.5770 m | tường tây ở \(x=-3.95\): \(3.95-2.372=1.578\) | 0.0105 m |
| 90 | −90°, bên phải | 0.6504 m | mép ghế dài ở \(y=-2.15\): \(2.15-1.5=0.650\) | 0.0100 m |
| 180 | 0°, trước mặt | 2.3238 m | tường giữa ở \(x=-0.05\): \(2.372-0.05=2.322\) | 0.0094 m |
| 270 | +90°, bên trái | 4.4516 m | tường bắc ở \(y=2.95\): \(2.95+1.5=4.450\) | 0.0104 m |

Bốn điều vừa được kiểm tra cùng lúc: tia số 0 chỉ **ra sau**, góc tăng **ngược chiều kim đồng hồ**, `laser_joint` đặt đúng chỗ, và \(\sigma\) đúng 1 cm như đã khai. Sai số của trung bình là \(\frac{0.01}{\sqrt{96}}=0.001\) m; cả bốn đều nằm trong khoảng 2 mm.

Làm đúng bốn phép đo này với LiDAR thật và một cái thước dây là bạn đã nghiệm thu xong cảm biến. Rất nhiều người bỏ qua, rồi mất cả tuần với một bản đồ bị lật gương.

**Bước 2. Đo con quay khi xe đứng yên.** 961 mẫu trong 10 giây:

```text
gyro n 961  mean -0.00381  std 0.00492   → drift per minute -13.09 deg
```

Nhiễu 0.0049 rad/s đúng như khai 0.005. Còn trung bình đáng lẽ bằng 0 thì ra −0.0038 rad/s: đó là độ lệch của lần chạy này. Cộng dồn một phút: \(0.0038\times60=0.229\) rad, tức **13°**. Một phút đứng yên mà robot tưởng mình đã quay 13°.

Sai số ngẫu nhiên của phép đo là \(\frac{0.0049}{\sqrt{961}}=0.00016\) rad/s, nhỏ hơn độ lệch 24 lần, nên con số −0.0038 là tin được. Đây chính là phép **hiệu chỉnh con quay lúc khởi động**: để xe yên vài giây, lấy trung bình, trừ đi. Cách làm trên vi điều khiển ở [bài 13.7](loc-huong-imu.md).

**Bước 3. Xem tia laser trên hình.** Mở RViz, *Fixed Frame* = `odom`, thêm LaserScan (*Best Effort*). Đặt *Decay Time* = 5: các vòng quét chồng lên nhau thành dải mờ dày khoảng 4 cm. Bề dày đó là ±2\(\sigma\).

**Bước 4. Tăng nhiễu lên 5 cm** trong `gazebo.xacro`, chạy lại và nhìn. Ghi nhớ hình ảnh này: ở [bài 14.9](slam-thuc-hanh.md) bạn sẽ thử vẽ bản đồ với nó.

## 6.6.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| RViz: `No transform from [my_robot/base_footprint/lidar]` | Thiếu `ignition_frame_id` | Khai tên khung như trên |
| Tia nào cũng báo 0.12 m | LiDAR nằm trong lòng vỏ xe: tia đụng ngay hình của chính nó | Nâng LiDAR lên, hoặc bỏ phần vỏ che |
| Có `/scan` nhưng mọi tia là `inf` | Không có vật nào trong 8 m, hoặc tường thấp hơn LiDAR | Đẩy một thùng tới trước mặt |
| `/scan` không ra gì, không báo lỗi | File thế giới thiếu hệ thống `Sensors` | Thêm `ignition-gazebo-sensors-system` |
| `/imu` không ra gì | Thiếu hệ thống `Imu`. Nó tách riêng với `Sensors` | Thêm `ignition-gazebo-imu-system` |
| `/scan` chậm hơn khai báo nhiều | Vẽ tia bằng CPU | Giảm `samples`, hoặc dùng máy có card đồ họa |

**Chỗ mô phỏng vẫn khác thật.** Gazebo chụp cả 360 tia **cùng một lúc**, còn LiDAR thật quét lần lượt trong 0.1 s nên hình bị méo khi xe quay ([bài 9.4](khu-meo.md)). Kính, gương, vải đen, nắng cũng không có ở đây. Chạy tốt trong Gazebo là điều kiện cần, chưa phải đủ.

## 6.6.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Muốn biết độ lệch con quay chính xác tới 0.0001 rad/s, cần để xe yên bao lâu ở 100 Hz?</summary>

\(N=\left(\frac{0.005}{0.0001}\right)^2=2500\) mẫu, tức 25 giây. Muốn chính xác gấp đôi thì phải chờ gấp bốn.
</details>

<details markdown="1">
<summary>2. LiDAR thật của bạn quay cùng chiều kim đồng hồ, còn ROS quy ước ngược chiều. Bốn phép đo ở Bước 1 lộ ra điều đó thế nào?</summary>

Tia 90 và 270 đổi chỗ cho nhau: đo được 4.45 m bên phải và 0.65 m bên trái. Tia 0 và 180 vẫn đúng, nên chỉ nhìn trước sau thì không phát hiện được. Vì vậy phải đo ở chỗ **không đối xứng**.
</details>

<details markdown="1">
<summary>3. Bài tập: thêm một cảm biến siêu âm phía sau xe, tầm 0.05–1.5 m.</summary>

Dùng lại `gpu_lidar` với một dải hẹp: 5 tia trong góc \(\pm0.13\) rad, `range` 0.05–1.5, `topic` là `rear`, gắn vào một link `sonar` mới đặt ở \(x=-0.12\), xoay `rpy="0 0 3.14159"`. Lấy giá trị nhỏ nhất trong 5 tia làm khoảng cách. Nhớ thêm một dòng vào `bridge.yaml`.
</details>
