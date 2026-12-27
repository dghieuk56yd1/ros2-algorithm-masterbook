# Bậc thang thuật toán

Trang này xếp **mọi** thuật toán chính của sách theo độ khó, từ thấp đến cao. Mã bài là thứ tự **học**; bảng ở đây là để **tra**: thuật toán này khó cỡ nào, cần biết gì trước, đọc ở đâu.

| Mức | Nghĩa là | Cần toán gì |
| --- | --- | --- |
| ★☆☆☆☆ | Viết lại được trong một buổi | Cộng trừ nhân chia, sin cos |
| ★★☆☆☆ | Hiểu trong một ngày | Đạo hàm, bình phương tối thiểu |
| ★★★☆☆ | Vài ngày, phải tự chạy code | Ma trận, xác suất, tuyến tính hóa |
| ★★★★☆ | Một đến hai tuần cho mỗi cái | Tối ưu phi tuyến, \(SO(3)\), chứng minh |
| ★★★★★ | Mức đọc bài báo | Tất cả những thứ trên cùng lúc |

Mức khó là đánh giá của người viết, không phải số đo. Dấu **(mới)** là thuật toán thêm trong lần nâng cấp tháng 12/2026.

## 1. Bảy chuỗi, đi từ dễ đến khó {#chains}

Thuật toán khó hầu như luôn là thuật toán dễ cộng thêm **một** ý. Đọc theo chuỗi thì mỗi bước chỉ phải học một thứ mới.

**Ước lượng**

1. [EMA](bai/loc-tin-hieu.md): giữ ý cũ, sửa một phần theo số mới.
2. [RLS](bai/rls.md): phần sửa đó **tự** nhỏ dần khi đã chắc.
3. [Kalman](bai/kalman.md): thứ cần ước lượng biết **di chuyển**.
4. [EKF](bai/ekf.md): di chuyển và đo đạc không tuyến tính.
5. [ESKF](bai/eskf.md): sai số sống trên \(SO(3)\).
6. [Tiền tích phân IMU](bai/tien-tich-phan.md): gom 200 mẫu thành một ràng buộc.

**Tìm đường**

1. [Wavefront](bai/wavefront.md): mọi bước giá bằng nhau.
2. [Dijkstra, A\*](bai/tim-duong-do-thi.md): bước nào cũng có giá riêng.
3. Từ A\* rẽ ra ba nhánh: [D\* Lite](bai/tim-duong-do-thi.md) (bản đồ đổi), [Hybrid A\*](bai/tim-duong-do-thi.md) (xe không quay tại chỗ), A\* theo thời gian (nhiều robot).
4. [CBS](bai/cbs.md): nhánh nhiều robot, làm cho tối ưu.

**Né vật**

1. [Bug2](bai/bug2.md): chỉ biết chỗ đang chạm.
2. [VFH+](bai/vfh.md): nhìn cả vòng LiDAR, chọn khe.
3. [DWB](bai/bam-duong.md): thử các lệnh mà động cơ làm nổi.
4. [MPPI](bai/bam-duong.md): thử hàng nghìn quỹ đạo, lấy trung bình có trọng số.
5. Nhánh an toàn: [trường thế](bai/truong-the.md) rồi [CBF](bai/cbf.md), chỉ sửa khi cần. Nhánh nhiều robot: [ORCA](bai/orca.md).

**Điều khiển**

1. [PID](bai/pid.md): nhìn sai số mà sửa.
2. Thêm một điều vào PID: [tự chỉnh](bai/ro-le.md), [biết độ trễ](bai/smith.md), hoặc [đo được tải](bai/eso.md).
3. [LQR](bai/lqr-mpc.md): nhiều trạng thái cùng lúc.
4. [MPC](bai/lqr-mpc.md) khi có ràng buộc; [iLQR](bai/ilqr.md) khi hệ phi tuyến.

**Bản đồ**

1. [Lưới log-odds](bai/luoi-chiem-cho.md): trống hay bị chiếm. Muốn chính xác hơn ô lưới: [TSDF](bai/tsdf.md).
2. [ICP, NDT](bai/khop-vong-quet.md): hai vòng quét lệch nhau bao nhiêu.
3. [EKF-SLAM](bai/ekf-slam.md): vì sao thấy lại chỗ cũ thì sửa được tất cả.
4. [Đồ thị tư thế](bai/do-thi-tu-the.md): cùng ý đó, cho hàng nghìn pose.
5. [LiDAR–IMU odometry](bai/ba-he-slam.md): thêm IMU để chạy nhanh.

**Tự hành trên bản đồ**

1. [Wavefront](bai/wavefront.md): về một chỗ.
2. [Frontier](bai/frontier.md): tới chỗ **chưa biết**. [Phủ sàn](bai/phu-san.md): đi qua **mọi** chỗ.
3. [Value iteration, Q-learning](bai/q-learning.md): khi làm một đằng ra một nẻo.

**Thị giác**

1. [Camera pinhole](bai/camera.md): điểm 3D ra điểm ảnh.
2. [PnP](bai/pnp.md): biết vật thì ra tư thế, rồi [IBVS](bai/dieu-khien-theo-anh.md) để điều khiển tay.
3. [KLT, ma trận essential](bai/hai-anh.md): không biết vật, chỉ có hai ảnh.

## 2. Mức ★☆☆☆☆: khởi động {#l1}

| Thuật toán | Đọc ở | Giải quyết việc gì | Cần trước |
| --- | --- | --- | --- |
| Động học vi sai | [Mục 7.1.2](bai/dong-hoc-vi-sai.md#dong-hoc-vi-sai-va-gioi-han-toc-do-banh) | `/cmd_vel` ra tốc độ hai bánh | – |
| Odometry cung tròn | [Bài 7.2](bai/odometry.md) | Xung encoder ra vị trí | Động học vi sai |
| Trung bình trượt, EMA, trung vị, Butterworth **(mới)** | [Bài 8.1](bai/loc-tin-hieu.md) | Làm sạch tín hiệu | – |
| BFS, wavefront **(mới)** | [Bài 11.2](bai/wavefront.md) | Đường ngắn nhất tới một đích từ mọi ô | – |
| Bug2 **(mới)** | [Bài 16.1](bai/bug2.md) | Tới đích khi không có bản đồ | – |

## 3. Mức ★★☆☆☆: nền tảng {#l2}

| Thuật toán | Đọc ở | Giải quyết việc gì | Cần trước |
| --- | --- | --- | --- |
| Đo tốc độ từ encoder | [Bài 8.3](bai/do-toc-do.md) | Tốc độ thấp mà không nhảy bậc | – |
| PID rời rạc, đặt cực | [Bài 8.4](bai/pid.md) | Bánh quay đúng tốc độ | Đo tốc độ |
| Feedforward, chống windup | [Mục 8.5.1](bai/feedforward-windup.md#windup) | Bớt ì, không lao sau khi kẹt | PID |
| Khử méo LiDAR | [Mục 9.4.1](bai/khu-meo.md#deskew) | Vòng quét méo khi xe quay | Odometry |
| RLS **(mới)** | [Bài 13.1](bai/rls.md) | Tham số trôi khi máy đang chạy | EMA |
| Biến đổi khoảng cách **(mới)** | [Bài 11.3](bai/bien-doi-khoang-cach.md) | Mọi ô cách tường bao xa | Wavefront |
| Trường thế **(mới)** | [Bài 16.2](bai/truong-the.md) | Né vật bằng phép cộng vector | Đạo hàm |
| VFH+ **(mới)** | [Bài 16.3](bai/vfh.md) | Chọn khe trong đám vật | Trường thế |
| Stanley **(mới)** | [Bài 16.4](bai/stanley.md) | Bám đường bằng bánh lái | Động học xe |
| Pure Pursuit, RPP | [Bài 16.5](bai/bam-duong.md) | Bám đường, nhìn trước | Động học vi sai |
| Phình vật cản, costmap | [Bài 15.1](bai/costmap.md) | Coi robot như một điểm | Biến đổi khoảng cách |
| Dijkstra, A\*, Weighted A\* | [Bài 15.2](bai/tim-duong-do-thi.md) | Đường rẻ nhất trên lưới có giá | Wavefront |
| Động học thuận DH, PoE | [Bài 19.1](bai/dong-hoc-thuan.md) | Góc khớp ra vị trí tay | Ma trận xoay |
| Skid-steer, Ackermann, omni, Mecanum | [Bài 7.5](bai/moi-loai-de.md) | Mọi loại đế bánh | Động học vi sai |
| Bộ lọc bù | [Bài 13.7](bai/loc-huong-imu.md) | Góc nghiêng từ IMU | EMA |
| Lưới chiếm chỗ log-odds | [Bài 11.1](bai/luoi-chiem-cho.md) | Bản đồ từ LiDAR | Xác suất |
| Tự chỉnh PID bằng rơ-le **(mới)** | [Bài 8.6](bai/ro-le.md) | \(K_p,K_i\) không cần mô hình | PID |
| DBSCAN, split-and-merge **(mới)** | [Bài 9.5](bai/dac-trung-lidar.md) | Tường, góc, cột từ LiDAR | Bình phương tối thiểu |
| PRM **(mới)** | [Bài 15.4](bai/prm.md) | Nhiều câu hỏi trên một bản đồ | A\* |

## 4. Mức ★★★☆☆: bậc trung {#l3}

| Thuật toán | Đọc ở | Giải quyết việc gì | Cần trước |
| --- | --- | --- | --- |
| Lan truyền covariance | [Bài 7.3](bai/covariance-odometry.md) | Odometry sai cỡ bao nhiêu | Đạo hàm riêng |
| Kalman | [Bài 13.3](bai/kalman.md) | Ghép dự đoán với phép đo | RLS, covariance |
| EKF | [Bài 13.4](bai/ekf.md) | Kalman cho hệ phi tuyến | Kalman |
| Mahony, Madgwick | [Bài 13.7](bai/loc-huong-imu.md) | Hướng 3D trên vi điều khiển | Bộ lọc bù, quaternion |
| Bộ lọc hạt, AMCL, KLD | [Bài 12.2](bai/amcl-toan.md), [bài 12.5](bai/mcl-tong-quat.md) | Định vị trên bản đồ có sẵn | Bayes |
| ICP | [Bài 14.1](bai/khop-vong-quet.md) | Khớp hai vòng quét | SVD |
| Jacobian, IK bằng DLS | [Bài 19.5](bai/ik-so.md) | Vị trí tay ra góc khớp | Động học thuận |
| Theta\* | [Bài 15.2](bai/tim-duong-do-thi.md) | Đường góc bất kỳ | A\* |
| RRT, RRT-Connect | [Bài 15.3](bai/lay-mau.md) | Tìm đường nhiều chiều | – |
| Hình thang, jerk, TOTG | [Bài 15.5](bai/gan-thoi-gian.md) | Gán thời gian cho đường | Đạo hàm |
| DWB | [Bài 16.5](bai/bam-duong.md) | Né vật có xét gia tốc | VFH+ |
| LQR | [Bài 22.3](bai/lqr-mpc.md) | Phản hồi tối ưu | PID, ma trận |
| Hiệu chuẩn Zhang | [Bài 21.1](bai/camera.md) | Tham số camera | Homography |
| PnP, RANSAC | [Bài 21.2](bai/pnp.md) | Tư thế vật từ một ảnh | Camera |
| IBVS, PBVS | [Bài 21.4](bai/dieu-khien-theo-anh.md) | Điều khiển tay theo ảnh | Jacobian |
| Bộ dự đoán Smith **(mới)** | [Bài 22.1](bai/smith.md) | Vòng kín có trễ | PID |
| ESO, ADRC **(mới)** | [Bài 22.2](bai/eso.md) | Bù tải không cần cảm biến | PID, bộ quan sát |
| Khám phá frontier **(mới)** | [Bài 18.1](bai/frontier.md) | Robot tự vẽ bản đồ | Wavefront, lưới chiếm chỗ |
| Cây hành vi | [Bài 17.3](bai/cay-hanh-vi.md) | Quyết định bước tiếp theo khi có lỗi | Tìm đường, bám đường |
| Phủ sàn boustrophedon **(mới)** | [Bài 18.2](bai/phu-san.md) | Hút bụi, lau nhà | Wavefront |
| Kalman + Hungarian **(mới)** | [Bài 23.1](bai/theo-doi-vat.md) | Theo dõi nhiều người | Kalman |
| TSDF **(mới)** | [Bài 11.4](bai/tsdf.md) | Mặt tường chính xác tới mm | Lưới chiếm chỗ |
| Value iteration, Q-learning **(mới)** | [Bài 18.3](bai/q-learning.md) | Quyết định khi kết quả ngẫu nhiên | Wavefront |

## 5. Mức ★★★★☆: nâng cao {#l4}

| Thuật toán | Đọc ở | Giải quyết việc gì | Cần trước |
| --- | --- | --- | --- |
| UKF | [Bài 13.6](bai/ukf.md) | Phi tuyến mạnh, không cần Jacobian | EKF |
| ESKF | [Bài 13.8](bai/eskf.md) | Hướng 3D kèm bias | EKF, \(SO(3)\) |
| GICP, NDT | [Bài 14.1](bai/khop-vong-quet.md) | Khớp quét chịu nhiễu hơn | ICP |
| FastSLAM | [Bài 14.3](bai/fastslam.md) | SLAM bằng hạt | Bộ lọc hạt |
| EKF-SLAM **(mới)** | [Bài 14.2](bai/ekf-slam.md) | Vì sao đóng vòng sửa cả bản đồ | EKF |
| Đồ thị tư thế | [Bài 14.4](bai/do-thi-tu-the.md) | SLAM quy mô lớn | Gauss–Newton, \(SE(3)\) |
| Đóng vòng, loại vòng sai | [Bài 14.5](bai/dong-vong.md) | Nhận ra chỗ cũ | Đồ thị tư thế |
| D\* Lite | [Bài 15.2](bai/tim-duong-do-thi.md) | Sửa đường khi bản đồ đổi | A\* |
| Hybrid A\*, State Lattice | [Bài 15.2](bai/tim-duong-do-thi.md) | Đường lái được | A\*, Dubins |
| RRT\*, Informed RRT\*, BIT\* | [Bài 15.3](bai/lay-mau.md) | Đường tiến tới tối ưu | RRT |
| Minimum-snap, B-spline | [Bài 15.5](bai/gan-thoi-gian.md) | Quỹ đạo mượt | QP |
| TEB, MPPI | [Bài 16.5](bai/bam-duong.md) | Tối ưu quỹ đạo tại chỗ | DWB |
| MPC | [Bài 22.3](bai/lqr-mpc.md) | Điều khiển có ràng buộc | LQR, QP |
| iLQR **(mới)** | [Bài 22.4](bai/ilqr.md) | Quỹ đạo cho hệ phi tuyến | LQR |
| Động lực học RNEA, CTC | [Bài 19.7](bai/dong-luc-hoc.md) | Mô-men khớp | Jacobian |
| Hand-eye \(AX=XB\) | [Bài 21.3](bai/hand-eye.md) | Camera gắn ở đâu trên tay | PnP, \(SO(3)\) |
| KLT, ma trận essential **(mới)** | [Bài 21.6](bai/hai-anh.md) | Chuyển động từ hai ảnh | Camera, SVD |
| CBS **(mới)** | [Bài 23.2](bai/cbs.md) | Nhiều robot, tối ưu | A\* không gian–thời gian |
| ORCA **(mới)** | [Bài 23.3](bai/orca.md) | Nhiều robot, không trung tâm | Hình học phẳng |
| CBF **(mới)** | [Bài 22.5](bai/cbf.md) | Lớp an toàn cho mọi bộ điều khiển | Trường thế, QP |
| EKF thích nghi theo trượt | [Bài 32.3](bai/ekf-thich-nghi.md) | Odometry khi bánh trượt | EKF |
| Không gian rỗng Mecanum | [Bài 33.3](bai/mecanum-hong-banh.md) | Phát hiện bánh hỏng | Động học Mecanum |

## 6. Mức ★★★★★: nghiên cứu {#l5}

| Thuật toán | Đọc ở | Giải quyết việc gì | Cần trước |
| --- | --- | --- | --- |
| Tiền tích phân IMU **(mới)** | [Bài 14.6](bai/tien-tich-phan.md) | IMU trong bộ tối ưu | ESKF, đồ thị tư thế |
| LiDAR–IMU odometry (FAST-LIO) | [Bài 14.7](bai/ba-he-slam.md) | Bản đồ 3D khi chạy nhanh | ESKF, ICP |
| NMPC trên tốc độ bánh | [Bài 32.6](bai/nmpc-banh.md) | Bám đường tới giới hạn bánh | MPC, iLQR |
| Nhận dạng hệ từ log robot | [Chương 27](chuong/27/index.md) | Mô phỏng khớp robot thật | Levenberg–Marquardt |

## 7. Chọn theo robot của bạn {#robots}

| Robot | Học trước nhất | Rồi tới |
| --- | --- | --- |
| Hút bụi, lau nhà | Wavefront, frontier, phủ sàn | AMCL, SLAM, RLS cho bánh |
| AMR trong kho | A\*, costmap, RPP | EKF, MPPI, CBS |
| Xe đi cạnh người | VFH+, theo dõi nhiều vật | ORCA, CBF |
| Tay máy gắp | IK, RRT, [MoveIt 2](chuong/20/index.md), PnP | Hand-eye, IBVS, iLQR |
| Đọc và viết bài báo về SLAM | EKF-SLAM, đồ thị tư thế | Tiền tích phân, LIO |
