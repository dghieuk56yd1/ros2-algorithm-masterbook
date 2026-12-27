# Chọn thuật toán

Tra theo **việc bạn đang cần làm**. Muốn tra theo độ khó thì xem [Bậc thang thuật toán](algorithm_ladder.md). Mỗi bảng dưới đây chỉ nói nên bắt đầu với gì; lý do nằm trong bài.

## Lọc và ước lượng {#estimate}

| Bạn có | Bạn cần | Dùng |
| --- | --- | --- |
| Tín hiệu có gai | Tín hiệu sạch, ít trễ | Trung vị 3 hoặc 5, rồi EMA ([bài 8.1](bai/loc-tin-hieu.md)) |
| Mô hình tuyến tính, tham số trôi chậm | Tham số hiện tại | RLS, \(\lambda=1-1/N\) với \(N\) là số mẫu cần nhớ ([bài 13.1](bai/rls.md)) |
| Encoder và gyro | Vị trí xe trên sàn phẳng | EKF ([bài 13.4](bai/ekf.md)) |
| IMU, máy yếu | Hướng nghiêng | Bộ lọc bù, Mahony ([bài 13.7](bai/loc-huong-imu.md)) |
| Bản đồ và LiDAR | Vị trí trên bản đồ | AMCL ([bài 12.1](bai/amcl-y-tuong.md)) |

Bảng đầy đủ theo CPU, tần số, RAM: [bài 13.9](bai/chon-bo-loc.md).

## Bản đồ và SLAM {#map}

| Bài toán | Bắt đầu với | Chuyển sang khi |
| --- | --- | --- |
| Bản đồ 2D từ LiDAR | SLAM Toolbox ([bài 14.4](bai/do-thi-tu-the.md)) | Chạy nhanh, cần 3D: LiDAR kèm IMU ([bài 14.7](bai/ba-he-slam.md)) |
| Ít mốc rõ ràng, máy yếu | EKF-SLAM ([bài 14.2](bai/ekf-slam.md)) | Trên vài trăm mốc, hoặc nhiễu góc lớn: đồ thị |
| Bề mặt chính xác | TSDF ([bài 11.4](bai/tsdf.md)) | Chỉ cần trống hay bị chiếm: lưới chiếm chỗ ([bài 11.1](bai/luoi-chiem-cho.md)) |

Bảng đầy đủ theo cảm biến: [bài 14.8](bai/chon-slam.md).

## Tìm đường, né vật, bám đường {#move}

| Bạn có | Bạn cần | Dùng |
| --- | --- | --- |
| Bản đồ lưới, mọi ô như nhau | Đường ngắn nhất tới một đích từ mọi nơi | Wavefront ([bài 11.2](bai/wavefront.md)) |
| Bản đồ lưới | Khoảng cách tới tường | Biến đổi khoảng cách, không dùng BFS ([bài 11.3](bai/bien-doi-khoang-cach.md)) |
| Bản đồ có ô đắt, ô rẻ | Đường rẻ nhất tới một đích | A\* ([bài 15.2](bai/tim-duong-do-thi.md)) |
| Không bản đồ, chỉ có cảm biến chạm | Bảo đảm tới đích | Bug2 ([bài 16.1](bai/bug2.md)) |
| Không bản đồ, có LiDAR | Đi nhanh qua đám vật | VFH+, kèm bộ phát hiện kẹt ([bài 16.3](bai/vfh.md)) |
| Xe có bánh lái, chạy chậm, trễ nhỏ | Bám đường sát | Stanley ([bài 16.4](bai/stanley.md)) |
| Xe chạy nhanh hoặc trễ lớn | Bám đường mượt | Pure Pursuit ([bài 16.5](bai/bam-duong.md)), hoặc MPC ([bài 22.3](bai/lqr-mpc.md)) |

Bảng đầy đủ theo thân robot: [bài 16.6](bai/chon-planner.md).

## Điều khiển và nhiều robot {#control}

| Bài toán | Bắt đầu với | Chuyển sang khi |
| --- | --- | --- |
| Bọc an toàn cho bộ điều khiển có sẵn | CBF ([bài 22.5](bai/cbf.md)) | Vật cản làm kẹt: bộ lập kế hoạch toàn cục |
| Quỹ đạo có động lực học | iLQR, khởi tạo từ A\* ([bài 22.4](bai/ilqr.md)) | Ràng buộc cứng: MPC giải QP; chi phí gồ ghề: MPPI |
| Vài robot, có trung tâm | CBS ([bài 23.2](bai/cbs.md)) | Trên khoảng 8 robot trong chỗ chật: bản cận tối ưu hoặc cửa sổ ngắn (WHCA\*) |
| Robot không nói chuyện với nhau | ORCA, có quy ước đi bên phải ([bài 23.3](bai/orca.md)) | Kẹt cửa hẹp: cần bộ điều phối |
| Không có mô hình, thử được hàng triệu lần | RL trong mô phỏng ([bài 18.3](bai/q-learning.md)) | Có mô hình tốt: hầu như luôn dùng MPC trước |

## Các bảng chọn khác {#other}

| Chọn gì | Ở đâu |
| --- | --- |
| QoS, executor, RMW | [Bài 4.6](bai/chon-qos-executor.md) |
| Thuật toán tay máy theo số khớp và động cơ | [Bài 19.8](bai/chon-dong-hoc.md) |
| Tay dưới 6 khớp với MoveIt 2: bỏ hướng, nới đích, hay tự tính góc | [Bài 20.4](bai/moveit-cau-hinh.md) |
| Thuật toán thị giác và giao thức | [Bài 21.7](bai/chon-thi-giac.md) |
| Gazebo, MuJoCo hay Isaac Sim | [Bài 27.6](bai/chon-mo-phong.md) |
| Có nên đổi sang bánh Mecanum | [Bài 33.8](bai/mecanum-quyet-dinh.md) |
| Máy tính trên xe, việc nào chạy ở đâu | [Bài 28.1](bai/chon-may-tinh.md) |
| Humble hay Jazzy | [Bài 28.8](bai/doi-ban-ros.md) |
| CAN, EtherCAT hay serial cho động cơ | [Bài 28.2](bai/can-ethercat.md) |
