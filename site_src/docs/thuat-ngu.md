# Thuật ngữ

104 từ hay gặp, mỗi từ một câu. Cột cuối là bài giải thích kỹ. Sách giữ nguyên tiếng Anh cho các từ mà bạn sẽ gặp y như vậy trong code và trong thông báo lỗi.


## A {#tn-a}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **ablation** | Bỏ hoặc thêm từng phần một để biết phần nào có tác dụng | [32.7](bai/ablation.md) |
| **ACM** | Bảng ghi cặp vật nào được phép chạm nhau khi MoveIt kiểm va chạm | [20.3](bai/moveit-kien-truc.md) |
| **action** | Kiểu giao tiếp cho việc dài: gửi đích, nhận tiến độ, hủy được | [3.7](bai/viet-action.md) |
| **AMCL** | Định vị bằng đám hạt trên bản đồ có sẵn, tự đổi số hạt | [12.1](bai/amcl-y-tuong.md) |
| **ATE** | Sai số vị trí trung bình trên cả quãng đường, sau khi đặt hai quỹ đạo chồng lên nhau | [Cách học, mục 3](roadmap.md#baseline) |

## B {#tn-b}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **bag** | File ghi lại message để phát lại | [2.5](bai/ros2-bag.md) |
| **bao lồi (convex hull)** | Hình lồi nhỏ nhất bọc kín một vật | [24.6](bai/mesh-coacd.md) |
| **baseline** | Cấu hình gốc, không sửa nữa, để mọi cải tiến so với nó | [Cách học, mục 3](roadmap.md#baseline) |
| **bias** | Độ lệch gần như không đổi của cảm biến; gyro đứng yên mà vẫn báo đang quay | [13.8](bai/eskf.md) |
| **bridge** | Node chuyển message giữa Gazebo và ROS 2 | [6.6](bai/gazebo-cam-bien.md) |

## C {#tn-c}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **callback** | Hàm được gọi khi có message, timer hay yêu cầu tới | [3.2](bai/pub-sub-timer.md) |
| **callback group** | Nhóm quyết định callback nào được chạy cùng lúc | [4.4](bai/executor.md) |
| **CAN** | Bus hai dây nối nhiều động cơ, có ưu tiên theo số ID | [28.2](bai/can-ethercat.md) |
| **cây hành vi (behavior tree)** | Cây quyết định bước tiếp theo từ kết quả của bước trước | [17.3](bai/cay-hanh-vi.md) |
| **CBF** | Bất đẳng thức giữ trạng thái trong vùng an toàn, sửa lệnh ít nhất có thể | [22.5](bai/cbf.md) |
| **chi-square, cổng** | Ngưỡng bỏ phép đo quá lạ so với độ bất định đang có | [13.3](bai/kalman.md) |
| **CI** | Máy tự build và chạy test mỗi khi đẩy code | [28.7](bai/ci.md) |
| **colcon** | Công cụ build nhiều package theo đúng thứ tự phụ thuộc | [2.1](bai/workspace.md) |
| **condim** | Số chiều của lực ma sát ở một điểm chạm trong MuJoCo | [25.5](bai/non-ma-sat.md) |
| **controller** | Phần tính lệnh cho khớp từ đích và số đo | [8.7](bai/ros2-control-cli.md) |
| **costmap** | Lưới ghi "đi qua ô này tốn bao nhiêu" | [15.1](bai/costmap.md) |
| **covariance (hiệp phương sai)** | Ma trận nói vị trí sai cỡ bao nhiêu, và các sai số đi cùng nhau thế nào | [7.3](bai/covariance-odometry.md) |

## D {#tn-d}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **DDS** | Tầng truyền dữ liệu dưới ROS 2 | [4.1](bai/rmw-dds.md) |
| **deskew, khử méo** | Dời từng tia về cùng một thời điểm khi xe đang chạy | [9.4](bai/khu-meo.md) |
| **Docker, ảnh, container** | Gói cả hệ điều hành nhỏ và phần mềm để máy nào cũng chạy như nhau | [28.6](bai/docker.md) |
| **domain ID** | Con số tách các hệ ROS 2 trên cùng một mạng | [1.5](bai/mang-robot.md) |
| **driver** | Phần mềm nói chuyện với một thiết bị cụ thể | [8.8](bai/ros2-control-xe.md) |

## Đ {#tn-dd}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **đóng vòng (loop closure)** | Nhận ra chỗ đã đi qua để sửa cả quỹ đạo | [14.5](bai/dong-vong.md) |

## E {#tn-e}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **EKF** | Bộ lọc Kalman cho hệ phi tuyến, thay hàm cong bằng tiếp tuyến | [13.4](bai/ekf.md) |
| **encoder** | Cảm biến đếm xung khi bánh quay | [8.3](bai/do-toc-do.md) |
| **executor** | Phần chọn callback nào chạy tiếp, trên luồng nào | [4.4](bai/executor.md) |

## F {#tn-f}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **feedforward** | Phần lệnh tính từ mô hình, không chờ sai số xuất hiện | [8.5](bai/feedforward-windup.md) |
| **footprint** | Hình chiếu của thân xe trên sàn, dùng để kiểm va chạm | [15.1](bai/costmap.md) |
| **frame, khung tọa độ** | Gốc và ba trục để đo vị trí | [5.1](bai/so3-se3.md) |
| **frontier** | Ranh giới giữa vùng đã biết và chưa biết trên bản đồ | [18.1](bai/frontier.md) |

## H {#tn-h}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **hand-eye** | Bài toán tìm camera gắn ở đâu trên tay máy | [21.3](bai/hand-eye.md) |
| **hạt (particle)** | Một giả thuyết về vị trí của xe | [12.1](bai/amcl-y-tuong.md) |
| **homography** | Phép biến một mặt phẳng thành ảnh của nó | [21.1](bai/camera.md) |

## I {#tn-i}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **ICP** | Khớp hai vòng quét bằng cách ghép điểm gần nhất rồi lặp lại | [14.1](bai/khop-vong-quet.md) |
| **ICR** | Điểm mà thân xe đang quay quanh, tại đúng thời điểm này | [32.1](bai/icr-truot.md) |
| **IK, động học nghịch** | Từ vị trí kẹp ra góc khớp | [19.5](bai/ik-so.md) |
| **IMU** | Cảm biến đo gia tốc và tốc độ quay | [13.7](bai/loc-huong-imu.md) |
| **inflation, lớp phình** | Vùng chi phí cao quanh vật cản | [15.1](bai/costmap.md) |
| **interface** | Định nghĩa kiểu dữ liệu của message, service, action | [3.6](bai/tu-dinh-nghia-interface.md) |

## J {#tn-j}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **Jacobian** | Ma trận đổi tốc độ khớp ra tốc độ kẹp; nói chung là đạo hàm của hàm nhiều biến | [19.2](bai/jacobian.md) |
| **JTC** | `joint_trajectory_controller`: nhận một chuyển động có mốc giờ, nội suy ở giữa và giữ cho mọi khớp tới cùng lúc | [20.2](bai/ros2-control-tay-may.md) |

## K {#tn-k}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **Kalman** | Lặp lại dự đoán và sửa theo phép đo, trọng số theo độ tin | [13.3](bai/kalman.md) |
| **keepout** | Vùng cấm vẽ tay trên bản đồ | [15.1](bai/costmap.md) |
| **kinodynamic** | Tìm đường có xét giới hạn vận tốc và bán kính quay | [15.2](bai/tim-duong-do-thi.md) |

## L {#tn-l}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **latency, độ trễ** | Khoảng từ lúc sự việc xảy ra tới lúc biết hoặc làm | [27.3](bai/do-tre.md) |
| **launch file** | File bật nhiều node cùng tham số | [3.8](bai/viet-launch.md) |
| **LDS, LiDAR** | Cảm biến đo khoảng cách bằng laser quay | [9.1](bai/tach-khung-lidar.md) |
| **lifecycle** | Node có trạng thái: chưa cấu hình, nghỉ, chạy | [4.5](bai/lifecycle.md) |
| **log-odds** | Cách lưu xác suất để cộng dồn bằng chứng bằng phép cộng | [11.1](bai/luoi-chiem-cho.md) |
| **LQR** | Phản hồi tối ưu cho hệ tuyến tính, chi phí bậc hai | [22.3](bai/lqr-mpc.md) |

## M {#tn-m}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **marker** | Message bảo RViz vẽ một hình: hộp, mũi tên, chữ | [6.7](bai/rviz-marker.md) |
| **Mecanum** | Bánh có con lăn chéo 45°, đi ngang được | [33.1](bai/mecanum-hinh-hoc.md) |
| **micro-ROS** | ROS 2 rút gọn cho vi điều khiển | [10.1](bai/micro-ros.md) |
| **MJCF** | Định dạng file mô hình của MuJoCo | [24.2](bai/khung-mjcf.md) |
| **MPC, NMPC** | Giải bài toán tối ưu ngắn hạn ở mỗi bước rồi chỉ dùng lệnh đầu | [22.3](bai/lqr-mpc.md) |
| **MPPI** | Thử hàng nghìn chuỗi lệnh, lấy trung bình có trọng số | [16.5](bai/bam-duong.md) |

## N {#tn-n}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **namespace** | Tiền tố tên của node và topic, ví dụ `/amr1` | [23.4](bai/doi-xe-ros.md) |
| **NDT** | Khớp vòng quét vào các ô, mỗi ô là một hình chuông | [14.1](bai/khop-vong-quet.md) |
| **node** | Một chương trình, hoặc một phần chương trình, trong ROS 2 | [3.1](bai/node-dau-tien.md) |

## O {#tn-o}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **odometry** | Tính vị trí bằng cách cộng dồn chuyển động của bánh | [7.2](bai/odometry.md) |
| **OMPL** | Thư viện các bộ tìm đường bằng lấy mẫu mà MoveIt gọi | [15.3](bai/lay-mau.md) |
| **overlay, underlay** | Workspace nằm trên và workspace nằm dưới khi `source` | [2.1](bai/workspace.md) |

## P {#tn-p}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **package** | Đơn vị code có `package.xml` | [3.1](bai/node-dau-tien.md) |
| **PID** | Sửa theo sai số hiện tại, sai số cộng dồn và tốc độ đổi của sai số | [8.4](bai/pid.md) |
| **planner** | Phần tìm đường từ đây tới đích | [15.2](bai/tim-duong-do-thi.md) |
| **planning scene** | Bản sao thế giới mà MoveIt dùng để thử va chạm: tay, bàn, tường, vật đang cầm | [20.3](bai/moveit-kien-truc.md) |
| **PnP** | Từ vài điểm đã biết trong ảnh ra tư thế của vật | [21.2](bai/pnp.md) |
| **point cloud** | Tập điểm 3D | [14.1](bai/khop-vong-quet.md) |
| **pose graph** | Đồ thị: nút là tư thế, cạnh là phép đo giữa hai tư thế | [14.4](bai/do-thi-tu-the.md) |
| **pose, tư thế** | Vị trí kèm hướng | [5.1](bai/so3-se3.md) |
| **PWM** | Bật tắt nhanh để điều khiển công suất động cơ | [8.2](bai/nhan-dang-dong-co.md) |

## Q {#tn-q}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **QoS** | Thỏa thuận về cách gửi: có gửi lại không, giữ bao nhiêu, cho người tới sau không | [4.2](bai/qos.md) |
| **quaternion** | Bốn số biểu diễn hướng, không bị khóa gimbal | [5.1](bai/so3-se3.md) |

## R {#tn-r}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **recovery** | Hành động khi bị kẹt: xóa costmap, quay, lùi | [17.3](bai/cay-hanh-vi.md) |
| **remap** | Đổi tên topic khi bật node, không sửa code | [2.2](bai/chay-node.md) |
| **RPP** | Pure Pursuit tự giảm tốc ở khúc cua và gần vật cản | [16.5](bai/bam-duong.md) |
| **RRT, RRTConnect** | Mọc cây ngẫu nhiên để tìm đường trong không gian nhiều chiều | [15.3](bai/lay-mau.md) |
| **RTF** | Mô phỏng chạy nhanh bằng mấy lần đời thật | [6.5](bai/gazebo-the-gioi.md) |

## S {#tn-s}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **SDF** | Định dạng file thế giới của Gazebo | [6.5](bai/gazebo-the-gioi.md) |
| **service** | Hỏi một câu, nhận một câu trả lời | [3.5](bai/viet-service.md) |
| **SLAM** | Vừa vẽ bản đồ vừa định vị | [14.4](bai/do-thi-tu-the.md) |
| **slip, trượt** | Bánh quay mà xe không đi đúng bấy nhiêu | [32.1](bai/icr-truot.md) |
| **SRDF** | File thêm cho URDF: nhóm khớp, cặp link được chạm | [20.3](bai/moveit-kien-truc.md) |
| **SVD** | Tách một ma trận thành quay, co giãn, quay | [19.3](bai/ky-di.md) |

## T {#tn-t}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **test hồi quy** | Test giữ cho lỗi đã sửa không quay lại | [3.9](bai/viet-test.md) |
| **TF, TF2** | Cây các khung tọa độ theo thời gian | [5.2](bai/tf2.md) |
| **topic** | Kênh gửi message một chiều, nhiều người nghe | [2.3](bai/xem-topic.md) |
| **TOTG** | Gán thời gian nhanh nhất cho một đường có giới hạn vận tốc, gia tốc | [15.5](bai/gan-thoi-gian.md) |
| **transient local** | QoS giữ message cuối cho người đăng ký tới sau | [4.2](bai/qos.md) |
| **twist** | Vận tốc dài và vận tốc quay của một vật | [7.1](bai/dong-hoc-vi-sai.md) |
| **twist_mux** | Chọn một nguồn lệnh vận tốc theo ưu tiên | [28.5](bai/an-toan-nhieu-lop.md) |

## U {#tn-u}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **udev** | Phần của Linux đặt tên và quyền cho thiết bị khi cắm vào | [1.4](bai/usb-serial.md) |
| **UKF** | Kalman cho hệ phi tuyến bằng cách đẩy vài điểm mẫu qua hàm | [13.6](bai/ukf.md) |
| **URDF, Xacro** | Mô tả robot bằng XML; Xacro là URDF có biến và macro | [6.3](bai/xacro.md) |

## W {#tn-w}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **watchdog** | Bộ canh: không nhận lệnh trong một khoảng thì tự dừng | [28.5](bai/an-toan-nhieu-lop.md) |
| **wavefront** | Loang từ đích ra, mỗi ô nhận số bước tới đích | [11.2](bai/wavefront.md) |
| **windup** | Phần tích phân phình ra khi động cơ đã hết sức | [8.5](bai/feedforward-windup.md) |
| **workspace** | Thư mục chứa nhiều package cùng build | [2.1](bai/workspace.md) |

## Y {#tn-y}

| Từ | Nghĩa | Đọc ở |
| --- | --- | --- |
| **yaw, pitch, roll** | Quay quanh trục đứng, trục ngang, trục dọc | [5.1](bai/so3-se3.md) |
