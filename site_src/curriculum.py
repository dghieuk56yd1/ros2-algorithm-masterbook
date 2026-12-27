"""The order of the book: parts, chapters, lessons. This file is the only place where the order is written down.

A lesson: slug | title | stars 1-5 | first pass (1) or second (2) | lessons it needs | source block in nguon.md | what you can do after it
The number of a lesson comes from its place here. Numbers inside the text of lessons are typed by hand, so moving a lesson
also means searching the text for its old number. python3 site_src/curriculum.py checks the order.
"""
PARTS = [
    ("Công cụ", "Điều khiển được máy tính, chạy được ROS 2, viết được node đầu tiên."),
    ("Chiếc xe đầu tiên", "Từ lệnh vận tốc tới bánh quay, từ xung encoder và tia laser tới dữ liệu đúng giờ."),
    ("Biết mình ở đâu", "Dựng bản đồ, tìm vị trí trên bản đồ, gộp nhiều cảm biến."),
    ("Tự đi tới đích", "Chọn đường, né vật, bám đường, rồi tự làm trọn một việc."),
    ("Tay máy và camera", "Từ góc khớp ra vị trí kẹp, từ điểm ảnh ra tư thế vật."),
    ("Điều khiển nâng cao và nhiều robot", "Bù trễ, tối ưu có ràng buộc, bảo đảm an toàn, phối hợp cả đội."),
    ("Mô phỏng", "Chỗ thử mọi thứ mà không sợ hỏng robot, và biết tin nó tới đâu."),
    ("Ra robot thật", "Đưa code lên xe cho an toàn, rồi mổ xẻ ba repo có thật bằng mọi thứ đã học."),
    ("Nâng cấp và nghiên cứu", "Cải tiến có đo đạc, đủ làm đồ án."),
]
CHAPTERS, LESSONS = [], {}


def chapter(part, title, q, gate, lessons):
    """One chapter: its question, and what the reader can do before moving on."""
    n = len(CHAPTERS) + 1
    slugs = []
    for i, row in enumerate(lessons.strip().splitlines(), 1):
        slug, title_, stars, turn, needs, blocks, out = (x.strip() for x in row.split("|"))
        assert slug not in LESSONS, slug
        LESSONS[slug] = dict(code=f"{n}.{i}", n=len(LESSONS) + 1, chapter=n, title=title_, stars=int(stars), first=turn == "1",
                             needs=needs.split(), blocks=blocks.split(), out=out)
        slugs.append(slug)
    CHAPTERS.append(dict(n=n, part=part, title=title, q=q, gate=gate, lessons=slugs))


chapter(1, "Linux cho robot", "Vì sao robot không chạy dù code đúng?",
        "Cắm một thiết bị USB, tạo được tên cố định cho nó, và viết được script bật, tắt sạch hai chương trình.", """
cay-thu-muc | Cây thư mục, đường dẫn, biến môi trường | 1 | 1 | | LX | biết shell tìm lệnh và file ở đâu
file-va-quyen | File, quyền, symlink, tìm kiếm | 1 | 1 | cay-thu-muc | LX | sửa lỗi "permission denied" mà không dùng sudo bừa
tien-trinh | Tiến trình và tài nguyên | 1 | 1 | file-va-quyen | LX | tìm và tắt đúng node cũ còn sống
usb-serial | USB, serial và tên cố định | 2 | 1 | file-va-quyen | LX | cổng ESP32 luôn có cùng một tên
mang-robot | Mạng cho robot | 2 | 1 | tien-trinh | LX | biết vì sao hai máy không thấy nhau
shell-script | Shell script an toàn | 2 | 1 | tien-trinh | LX | một lệnh bật cả robot, một lệnh tắt sạch
linux-on-tap | Bảng tra Linux | 1 | 1 | usb-serial mang-robot shell-script | LX | biết gõ lệnh nào đầu tiên cho từng triệu chứng
""")

chapter(1, "Dùng ROS 2 từ dòng lệnh", "Bên trong một robot đang chạy có những gì?",
        "Build workspace của repo A, bật robot giả, liệt kê mọi topic, ghi lại rồi phát lại một bag.", """
workspace | Workspace, colcon, rosdep | 1 | 1 | linux-on-tap | CL | build một workspace từ đầu
chay-node | ros2 pkg, ros2 run, ros2 launch | 1 | 1 | workspace | CL | chạy một node hoặc cả robot, đổi tên topic
xem-topic | ros2 node, ros2 topic | 1 | 1 | chay-node | CL | xem, đo tần số và gửi thử message
service-action-cli | service, action, param, interface | 1 | 1 | xem-topic | CL | gọi service, đổi tham số khi node đang chạy
ros2-bag | ros2 bag | 1 | 1 | xem-topic | CL | ghi một lần chạy rồi phát lại để gỡ lỗi
cong-cu-xem | doctor, TF, rqt, rviz2, và bài tổng hợp | 2 | 1 | xem-topic linux-on-tap | CL | nhìn thấy cây khung tọa độ và dữ liệu cảm biến
""")

chapter(1, "Tự viết node ROS 2", "Làm sao để robot làm theo ý mình?",
        "Cổng an toàn dừng robot giả trước vật cản, có test chạy xanh.", """
node-dau-tien | Package và node đầu tiên | 1 | 1 | chay-node | ND | tạo package và chạy node của riêng mình
pub-sub-timer | Publisher, subscriber, timer | 1 | 1 | node-dau-tien xem-topic | ND | gửi và nhận message đều nhịp
cong-an-toan | Logic tách khỏi ROS: cổng an toàn | 2 | 1 | pub-sub-timer | ND | viết logic test được mà không cần ROS
tham-so-node | Parameter trong code | 1 | 1 | cong-an-toan | ND | chỉnh node mà không sửa code
viet-service | Service: server và client | 2 | 1 | pub-sub-timer | ND | gọi và trả lời một yêu cầu
tu-dinh-nghia-interface | Tự định nghĩa message, service, action | 2 | 1 | viet-service | SM | gửi đúng dữ liệu mình cần, không nhét tạm vào message có sẵn
viet-action | Action: việc dài, hủy được | 2 | 1 | tu-dinh-nghia-interface | ND | "đi thẳng d mét", hủy giữa chừng được
viet-launch | Launch file, YAML và cài đặt | 1 | 1 | tham-so-node | ND | một lệnh bật nhiều node kèm tham số
viet-test | Test | 2 | 1 | cong-an-toan | ND | biết ngay khi sửa hỏng thứ đang chạy
node-cpp | Cùng node đó bằng C++ | 2 | 2 | cong-an-toan | ND | đọc và viết được node C++
bai-tap-bao-ket | Bài tập: máy báo kẹt, và kiểm tra trước khi lên robot thật | 2 | 1 | viet-launch viet-test | ND | tự làm một node trọn vẹn
""")

chapter(1, "Bên trong ROS 2", "Vì sao message mất, callback treo, hai máy không thấy nhau?",
        "Giải thích được vì sao một cặp publisher và subscriber không nối, và sửa bằng đúng một dòng QoS.", """
rmw-dds | Từ callback đến dây mạng: RMW, DDS, RTPS | 2 | 1 | pub-sub-timer mang-robot | AR | hình dung một message đi qua những lớp nào
qos | QoS: hợp đồng giữa publisher và subscription | 2 | 1 | rmw-dds | AR | chọn QoS có lý do cho từng topic
dds-xml | Biến môi trường và file XML cho DDS | 2 | 2 | qos | CL | cho hai máy thấy nhau khi mạng chặn multicast
executor | Executor và callback group | 3 | 1 | viet-service | AR | tránh callback chờ nhau mãi
lifecycle | Node có vòng đời và bộ nhớ cho thời gian thực | 3 | 2 | executor | AR | bật node theo thứ tự, không cấp phát giữa vòng điều khiển
chon-qos-executor | Bảng chọn QoS, executor, RMW | 2 | 1 | qos executor | AR | tra nhanh cấu hình cho từng loại dữ liệu
micro-ros-agent | Chạy micro_ros_agent | 2 | 1 | qos usb-serial | CL | nối ESP32 vào ROS 2 qua Wi-Fi hoặc serial
muoi-loi | Mười lỗi phổ biến nhất và bảng tra lệnh | 2 | 1 | micro-ros-agent cong-cu-xem | CL | gỡ lỗi theo danh sách thay vì đoán
""")

chapter(2, "Hình học và khung tọa độ", "Cùng một vật, vì sao mỗi cảm biến nói một vị trí?",
        "Vẽ được cây TF của một xe có LiDAR, đọc đúng chiều của mỗi phép biến đổi.", """
so3-se3 | Hình học không gian: SO(3), SE(3), quaternion | 3 | 1 | cong-cu-xem | AR | đổi một điểm từ khung này sang khung khác. Lượt 1 bỏ phần exp, log
tf2 | TF2: đại số cây và nội suy theo thời gian | 3 | 1 | so3-se3 cong-cu-xem executor | AR | hỏi đúng "khung nào, lúc nào"
tf2-node | Viết node phát và node hỏi TF | 2 | 1 | tf2 | SM | tự phát một cạnh TF, và hỏi vị trí vật trong khung mình cần
""")

chapter(2, "Dựng thân robot và cho nó sống trong mô phỏng", "Chưa có xe thật thì học bằng gì?",
        "Lái được chiếc xe tự mô tả trong một căn hộ ảo, thấy vòng quét LiDAR khớp với tường trong RViz.", """
urdf | Từ URDF đến RViz | 2 | 1 | tf2 | AR | mô tả robot bằng một file và thấy nó trong RViz
urdf-viet-tay | Viết URDF đầu tiên bằng tay | 1 | 1 | urdf | SM | dựng khung xe, hai bánh và LiDAR từ file trống
xacro | Xacro: viết một lần, dùng nhiều chỗ | 2 | 1 | urdf-viet-tay | SM | đổi bán kính bánh ở một dòng, cả robot đổi theo
rviz | RViz: nhìn thấy điều robot tin | 1 | 1 | xacro qos | SM | chọn đúng khung, đúng QoS, lưu lại cấu hình
gazebo-the-gioi | Gazebo: thả xe vào một căn hộ | 2 | 1 | xacro viet-launch | SM | có chiếc xe để thử mọi bài sau mà không cần phần cứng
gazebo-cam-bien | Gazebo: LiDAR, IMU và nhiễu | 2 | 1 | gazebo-the-gioi rviz | SM | có /scan và /imu với nhiễu giống thật
rviz-marker | Tự vẽ lên RViz bằng Marker | 2 | 1 | rviz gazebo-the-gioi cong-an-toan | SM | nhìn thấy node của mình đang nghĩ gì
""")

chapter(2, "Xe lăn thế nào: động học và odometry", "Bánh quay từng này thì xe ở đâu?",
        "Tính tay được pose sau ba bước encoder, và nói được vị trí đó sai cỡ bao nhiêu.", """
dong-hoc-vi-sai | Động học vi sai và giới hạn tốc độ bánh | 1 | 1 | tf2 | D1 | từ /cmd_vel ra tốc độ hai bánh
odometry | Odometry theo cung tròn | 1 | 1 | dong-hoc-vi-sai | D1 | từ xung encoder ra vị trí xe
covariance-odometry | Lan truyền covariance | 3 | 1 | odometry | D1 | biết vị trí đó sai cỡ bao nhiêu
hieu-chinh-banh | Hiệu chỉnh bán kính bánh và khoảng cách bánh | 2 | 1 | odometry | D1 | đo hai con số quyết định độ đúng của odometry
moi-loai-de | Mọi loại đế: skid-steer, Ackermann, omni, Mecanum | 3 | 2 | dong-hoc-vi-sai hieu-chinh-banh | KI | tự viết động học cho đế bất kỳ
""")

chapter(2, "Bánh quay đúng tốc độ: PID", "Làm sao để bánh quay đúng tốc độ đã tính?",
        "Từ một bản ghi động cơ, tính ra Kp, Ki; giải thích được vì sao xe lao đi sau khi hết kẹt.", """
loc-tin-hieu | Lọc tín hiệu: trung bình trượt, EMA, trung vị, Butterworth | 1 | 1 | odometry | B7 | làm sạch số đo mà biết mình trả giá bao nhiêu trễ
nhan-dang-dong-co | Mô hình động cơ và nhận dạng tham số | 2 | 1 | dong-hoc-vi-sai | D2 | ba con số mô tả trọn một động cơ
do-toc-do | Đo tốc độ bánh từ encoder | 2 | 1 | loc-tin-hieu nhan-dang-dong-co | D2 | tốc độ thấp mà không nhảy bậc
pid | PID rời rạc và cách chọn hệ số | 2 | 1 | nhan-dang-dong-co do-toc-do | D2 | tính hệ số thay vì mò
feedforward-windup | Feedforward và chống windup | 2 | 1 | pid | D2 | bớt ì, không lao đi sau khi kẹt
ro-le | Tự chỉnh PID bằng rơ-le | 2 | 2 | pid | B8 | có hệ số PID mà không cần mô hình
ros2-control-cli | ros2 control từ dòng lệnh | 2 | 1 | viet-launch | CL | biết controller nào đang giữ khớp
ros2-control-xe | ros2_control cho bánh xe | 3 | 1 | ros2-control-cli gazebo-the-gioi pid odometry | SM | đổi giữa bánh mô phỏng và bánh thật bằng một tham số
""")

chapter(2, "LiDAR: từ byte đến vòng quét đúng", "Vì sao tường thẳng mà vòng quét lại cong?",
        "Chỉ ra được vòng quét méo ở đâu khi xe quay 1 rad/s, và nắn lại nó.", """
tach-khung-lidar | Tách khung LDS-006 và đồng bộ lại | 2 | 1 | usb-serial | D3 | đọc luồng byte mà không lạc khi mất byte
gom-vong-quet | Gom vòng quét và quy điểm về thân xe | 2 | 1 | tach-khung-lidar tf2 | D3 | từ từng tia ra một LaserScan
moc-thoi-gian | Mốc thời gian của vòng quét | 3 | 1 | gom-vong-quet | D3 | gắn đúng giờ dù ESP32 và laptop lệch đồng hồ
khu-meo | Khử méo do chuyển động | 3 | 1 | moc-thoi-gian odometry | D3 | nắn lại vòng quét khi xe đang chạy
dac-trung-lidar | Rút đặc trưng: tường, góc, cột | 2 | 2 | gom-vong-quet | B8 | biến 360 điểm thành vài đường thẳng
""")

chapter(2, "ESP32: đưa phần cứng lên ROS 2", "Con chip vài trăm kB RAM nói chuyện với ROS 2 thế nào?",
        "Kể được dữ liệu encoder đi từ ngắt tới /odom qua những bước nào, mỗi bước trễ bao nhiêu.", """
micro-ros | Kiến trúc micro-ROS trên ESP32 | 3 | 1 | micro-ros-agent executor tach-khung-lidar | PE | viết firmware không rớt message trong im lặng
dong-bo-gio | Đồng bộ giờ, encoder và PWM đều nhịp | 3 | 1 | micro-ros moc-thoi-gian do-toc-do | PE | mỗi con số đều biết mình được đo lúc nào
""")

chapter(3, "Bản đồ lưới và khoảng cách trên đó", "Lưu lại căn phòng bằng gì?",
        "Tính tay được log-odds của một ô sau ba lần đo, và điền tay được trường số wavefront trên lưới 4×5.", """
luoi-chiem-cho | Lưới chiếm chỗ và log-odds | 2 | 1 | khu-meo | SL | cộng dồn bằng chứng cho từng ô
wavefront | BFS và wavefront | 1 | 1 | luoi-chiem-cho | B7 | đường ngắn nhất tới một đích, từ mọi ô
bien-doi-khoang-cach | Biến đổi khoảng cách | 2 | 1 | wavefront | B7 | mọi ô đều biết cách tường bao xa
tsdf | TSDF: bản đồ khoảng cách có dấu | 3 | 2 | luoi-chiem-cho | B9 | mặt tường chính xác hơn cạnh ô lưới
""")

chapter(3, "Định vị trên bản đồ có sẵn", "Xe đang đứng ở đâu trên bản đồ này?",
        "Giải thích được từng tham số AMCL của repo A, và biết cứu xe khi bị lạc.", """
amcl-y-tuong | AMCL: bài toán và ý tưởng | 2 | 1 | khu-meo luoi-chiem-cho | D4 | hiểu vòng lặp dời, chấm điểm, chọn lọc
amcl-toan | AMCL: vì sao công thức đúng | 3 | 1 | amcl-y-tuong covariance-odometry bien-doi-khoang-cach | D4 | từ Bayes tới trọng số của từng hạt
amcl-code | AMCL: mã giả và code chạy được | 3 | 1 | amcl-toan | D4 | tự chạy một AMCL thu nhỏ
amcl-chinh | AMCL: chỉnh tham số, lạc và cứu | 3 | 1 | amcl-code | D4 | chỉnh có lý do thay vì thử bừa
mcl-tong-quat | Bộ lọc hạt tổng quát: cần bao nhiêu hạt, khi nào phục hồi được | 4 | 2 | amcl-chinh | ES | chọn số hạt và cách resample có căn cứ
""")

chapter(3, "Gộp cảm biến: họ bộ lọc Kalman", "Hai cảm biến nói khác nhau thì tin ai?",
        "Điền được covariance cho robot_localization và nói rõ vì sao chọn số đó.", """
rls | Bình phương tối thiểu đệ quy (RLS) | 2 | 1 | loc-tin-hieu nhan-dang-dong-co | B7 | cập nhật ước lượng sau từng mẫu
bayes-gauss | Bayes, Gauss và lan truyền hiệp phương sai | 3 | 1 | rls amcl-toan covariance-odometry | ES | gộp hai nguồn theo độ chắc chắn
kalman | Bộ lọc Kalman tuyến tính | 3 | 1 | bayes-gauss | ES | vòng lặp dự đoán rồi hiệu chỉnh
ekf | Bộ lọc Kalman mở rộng (EKF) và dạng Joseph | 3 | 1 | kalman hieu-chinh-banh | ES | gộp encoder và gyro cho xe thật
robot-localization | Sai số odometry và covariance cho robot_localization | 3 | 1 | ekf | ES | điền đúng số vào file YAML
ukf | Bộ lọc Kalman unscented (UKF) | 4 | 2 | ekf | ES | khi hàm quá cong cho EKF
loc-huong-imu | Hướng từ IMU: bộ lọc bù, Mahony, Madgwick | 3 | 1 | loc-tin-hieu so3-se3 | ES | có roll, pitch ngay trên vi điều khiển
eskf | ESKF: Kalman trên sai số của hướng 3D | 4 | 2 | ekf loc-huong-imu | ES | ước lượng hướng 3D kèm bias
chon-bo-loc | Chọn bộ lọc theo CPU, tần số, RAM | 2 | 1 | robot-localization loc-huong-imu | ES | biết máy mình kham nổi bộ lọc nào
""")

chapter(3, "SLAM: vừa vẽ bản đồ vừa định vị", "Chưa có bản đồ, cũng chưa biết mình ở đâu, thì bắt đầu từ đâu?",
        "Chỉnh được SLAM Toolbox và giải thích vì sao một vòng đóng sai phá cả bản đồ.", """
khop-vong-quet | Khớp vòng quét: ICP, GICP, NDT | 3 | 1 | khu-meo kalman | ES | hai vòng quét lệch nhau bao nhiêu
ekf-slam | EKF-SLAM: vì sao thấy lại chỗ cũ thì sửa được tất cả | 4 | 2 | ekf dac-trung-lidar | B9 | thấy tương quan làm việc
fastslam | SLAM bằng hạt: Rao-Blackwellized và FastSLAM | 4 | 2 | mcl-tong-quat luoi-chiem-cho kalman | SL | mỗi hạt mang một bản đồ
do-thi-tu-the | SLAM bằng đồ thị tư thế | 4 | 1 | khop-vong-quet odometry | SL | biến SLAM thành bài toán bình phương tối thiểu
dong-vong | Đóng vòng và loại vòng sai | 4 | 1 | do-thi-tu-the | SL | nhận ra chỗ cũ mà không nhầm
tien-tich-phan | Tiền tích phân IMU | 5 | 2 | eskf do-thi-tu-the | B9 | gom 200 mẫu IMU thành một ràng buộc
ba-he-slam | Ba hệ thật: SLAM Toolbox, Cartographer, FAST-LIO | 4 | 2 | dong-vong eskf | SL | đọc được phần lõi của từng hệ
chon-slam | Chọn hệ SLAM | 2 | 1 | dong-vong | SL | chọn theo cảm biến và máy tính
slam-thuc-hanh | Thực hành: vẽ bản đồ căn hộ với SLAM Toolbox | 2 | 1 | dong-vong gazebo-cam-bien | NV | có file bản đồ dùng được, và biết nó lệch bao nhiêu cm
""")

chapter(4, "Tìm đường và lên lịch chạy", "Đi đường nào, và chạy nhanh bao nhiêu ở mỗi đoạn?",
        "Chạy tay A* trên lưới 5×5 và chỉ ra ô nào Dijkstra mở thừa.", """
costmap | Không gian cấu hình và costmap | 2 | 1 | bien-doi-khoang-cach | PL | coi robot như một điểm mà vẫn an toàn
tim-duong-do-thi | Dijkstra, A*, Theta*, D* Lite, Hybrid A* | 3 | 1 | costmap | PL | chọn đúng planner của Nav2
lay-mau | Lập kế hoạch bằng lấy mẫu: RRT, RRT*, BIT* | 3 | 2 | tim-duong-do-thi | PL | tìm đường khi có nhiều chiều
prm | PRM: bản đồ đường xác suất | 2 | 2 | lay-mau | B8 | trả lời nhiều câu hỏi trên một bản đồ
gan-thoi-gian | Làm mượt và gán thời gian | 3 | 2 | lay-mau | PL | biến dãy điểm thành quỹ đạo động cơ theo nổi
""")

chapter(4, "Né vật và bám đường", "Đường đã có, mỗi 0.1 giây phải ra lệnh gì?",
        "Che tên đi, nhìn quỹ đạo mà nói được đâu là RPP, đâu là DWB, đâu là MPPI, và mỗi cái kẹt ở đâu.", """
bug2 | Bug2: tới đích khi không có bản đồ | 1 | 1 | wavefront | B7 | thuật toán né vật đơn giản nhất có bảo đảm
truong-the | Trường thế nhân tạo | 2 | 1 | bug2 | B7 | né bằng phép cộng vector, và biết vì sao nó kẹt
vfh | VFH+: chọn khe trong đám vật | 2 | 1 | truong-the gom-vong-quet | B7 | né vật chỉ bằng một vòng quét
stanley | Bộ lái Stanley | 2 | 2 | odometry | B7 | bám đường bằng một dòng công thức
bam-duong | Pure Pursuit, RPP, DWB, TEB, MPPI | 3 | 1 | costmap vfh pid | PL | hiểu từng tham số bộ bám đường của Nav2
chon-planner | Chọn bộ tìm đường và bộ bám đường | 2 | 1 | tim-duong-do-thi bam-duong | PL | chọn theo thân robot và máy tính
""")

chapter(4, "Nav2 từ đầu đến cuối", "Mọi mảnh đã có, ráp lại và cho xe đi thế nào?",
        "Xe tự đi tuần ba phòng bằng node Python của bạn, và bạn ghi được số đo baseline để về sau so.", """
nav2-kien-truc | Nav2 gồm những gì, và bật nó lên thế nào | 2 | 1 | slam-thuc-hanh amcl-chinh bam-duong tim-duong-do-thi | NV | bật Nav2 trên bản đồ của mình và gửi đích đầu tiên
nav2-tham-so | Tham số Nav2: từ thân xe tới file YAML | 3 | 1 | nav2-kien-truc chon-planner | NV | tự tính các tham số quan trọng thay vì chép file
cay-hanh-vi | Cây hành vi: ai quyết định bước tiếp theo | 3 | 1 | nav2-kien-truc | NV | đọc và sửa được cách xe xử lý khi đường bị chặn
nav2-python | Điều khiển Nav2 bằng Python | 2 | 1 | nav2-kien-truc viet-action tf2-node | NV | viết chương trình đi tuần, hủy được, ghi lại kết quả
nav2-go-loi | Robot không chịu đi: gỡ lỗi Nav2 | 2 | 1 | nav2-tham-so cay-hanh-vi | NV | từ triệu chứng tới nguyên nhân trong vài phút
""")

chapter(4, "Robot tự làm trọn một việc", "Không ai chỉ đích thì robot đi đâu?",
        "Trong mô phỏng, robot tự vẽ xong một căn hộ rồi tự lau kín sàn.", """
frontier | Khám phá theo biên giới | 3 | 1 | wavefront luoi-chiem-cho | B8 | robot tự vẽ bản đồ
phu-san | Phủ kín mặt sàn | 3 | 1 | wavefront | B8 | hút bụi, lau nhà không sót
q-learning | Value iteration và Q-learning | 3 | 2 | wavefront loc-tin-hieu | B9 | quyết định khi làm một đằng ra một nẻo
""")

chapter(5, "Tay máy: động học và động lực học", "Góc khớp nào đưa kẹp tới đúng chỗ?",
        "Giải IK cho tay 5 khớp của repo C và biết khi nào không có nghiệm.", """
dong-hoc-thuan | Động học thuận: DH và PoE | 2 | 2 | so3-se3 urdf | KI | từ góc khớp ra vị trí kẹp
jacobian | Jacobian hình học và giải tích | 3 | 2 | dong-hoc-thuan | KI | vận tốc khớp ra vận tốc kẹp
ky-di | Điểm kỳ dị, SVD và độ khéo | 3 | 2 | jacobian | KI | biết chỗ nào tay máy bị "cứng"
ik-giai-tich | Động học nghịch giải tích | 3 | 2 | dong-hoc-thuan | KI | nghiệm chính xác, tức thì
ik-so | Động học nghịch số: tới Levenberg-Marquardt | 3 | 2 | ky-di | KI | giải IK cho tay bất kỳ
clik | CLIK, giới hạn khớp và không gian rỗng | 4 | 2 | ik-so | KI | vừa bám đích vừa tránh giới hạn
dong-luc-hoc | Động lực học: Euler-Lagrange và RNEA | 4 | 2 | jacobian | KI | cần mô-men bao nhiêu để giữ và để chạy
chon-dong-hoc | Chọn thuật toán theo phần cứng | 2 | 2 | ik-so dong-luc-hoc | KI | tra theo số khớp và loại động cơ
cad-sang-urdf | Từ bản vẽ CAD sang URDF | 2 | 2 | xacro dong-luc-hoc | OP | lấy khối lượng, quán tính từ CAD và kiểm được nó đúng
""")

chapter(5, "MoveIt 2: tay máy tự tìm đường", "Làm sao để tay đi vòng qua tường mà không ai chỉ đường?",
        "Bảo tay 5 khớp gắp một khối vuông, vòng qua bức tường và đặt xuống chỗ khác, năm lần liền không hỏng.", """
tay-may-urdf | Mô hình cho tay 5 khớp của riêng bạn | 2 | 2 | xacro dong-hoc-thuan cad-sang-urdf | OP | viết URDF cho tay của mình và chứng minh nó đúng bằng số
ros2-control-tay-may | ros2_control cho tay máy | 3 | 2 | tay-may-urdf ros2-control-xe gan-thoi-gian | OP | gửi một quỹ đạo và biết vì sao tay giật hay mượt
moveit-kien-truc | MoveIt 2: cảnh, va chạm và lập đường cho tay máy | 3 | 2 | lay-mau ik-so gan-thoi-gian | OP | bảo tay máy đi vòng qua tường và chạm đúng vật cần gắp
moveit-cau-hinh | Cấu hình MoveIt cho tay của bạn | 3 | 2 | moveit-kien-truc ros2-control-tay-may ik-giai-tich | OP | hiểu từng file cấu hình, và biết vì sao tay 5 khớp không chịu đi theo cục tròn
moveit-gap-dat | Gắp và đặt một vật bằng C++ | 4 | 2 | moveit-cau-hinh node-cpp executor | OP | chương trình gắp, vòng qua tường, đặt xuống, và tự biết mình hỏng
moveit-tay-that | Đưa MoveIt lên tay servo thật | 3 | 2 | moveit-gap-dat | OP | đổi góc thành lệnh servo và bật tay lần đầu mà không gãy gì
""")

chapter(5, "Thị giác cho robot", "Điểm ảnh này ứng với chỗ nào ngoài đời?",
        "Từ một ảnh marker, tính ra tư thế của nó và nói sai số cỡ bao nhiêu.", """
camera | Mô hình camera và hiệu chuẩn Zhang | 3 | 2 | so3-se3 | PE | có tham số camera đúng để đo đạc
pnp | PnP: từ điểm ảnh ra tư thế | 3 | 2 | camera khop-vong-quet | PE | tư thế vật từ một ảnh, chịu được điểm sai
hand-eye | Hiệu chuẩn tay và mắt: AX = XB | 4 | 2 | pnp dong-hoc-thuan | PE | biết camera gắn ở đâu trên tay
dieu-khien-theo-anh | Điều khiển theo ảnh: IBVS và PBVS | 4 | 2 | camera ky-di | PE | đưa kẹp tới vật bằng chính ảnh
tu-the-6d | Từ phát hiện vật đến tư thế 6D ổn định | 4 | 2 | pnp eskf | PE | tư thế vật không nhảy giữa các ảnh
hai-anh | Từ hai ảnh ra chuyển động: KLT, ma trận essential | 4 | 2 | pnp | B9 | visual odometry từ con số 0
chon-thi-giac | Chọn thuật toán thị giác và giao thức | 2 | 2 | pnp micro-ros | PE | chọn thứ hợp với dữ kiện mình có
""")

chapter(6, "Điều khiển nâng cao", "PID không đủ thì dùng gì?",
        "Nói được khi nào chọn LQR, MPC, iLQR, và thêm được lớp an toàn CBF.", """
smith | Bộ dự đoán Smith: vòng kín có trễ | 3 | 2 | ro-le dong-bo-gio | B8 | điều khiển nhanh dù đường truyền chậm
eso | Quan sát nhiễu: ESO và ADRC | 3 | 2 | feedforward-windup kalman | B8 | bù tải mà không cần cảm biến
lqr-mpc | Từ PID tới LQR, MPC và computed torque | 4 | 2 | feedforward-windup dong-luc-hoc | PL | điều khiển nhiều biến, có ràng buộc
ilqr | iLQR: tối ưu quỹ đạo phi tuyến | 4 | 2 | lqr-mpc ik-so | B9 | quỹ đạo cho hệ không tuyến tính
cbf | Control barrier function | 4 | 2 | truong-the lqr-mpc | B9 | bọc an toàn cho bộ điều khiển có sẵn
""")

chapter(6, "Nhiều robot và người đi lại", "Làm sao để không đâm nhau?",
        "Mười robot đổi chỗ trong mô phỏng mà không chạm nhau, và biết vì sao chúng từng kẹt.", """
theo-doi-vat | Theo dõi nhiều vật: Kalman và Hungarian | 3 | 2 | kalman dac-trung-lidar | B8 | biết ai đang đi hướng nào
cbs | CBS: điều phối tối ưu nhiều robot | 4 | 2 | tim-duong-do-thi | B9 | lập lịch cho cả đội, có chứng minh
orca | ORCA: né nhau không cần trung tâm | 4 | 2 | vfh theo-doi-vat cbf cbs | B9 | mỗi robot tự né, không lắc qua lắc lại
doi-xe-ros | Nhiều robot trên một hệ ROS 2 | 3 | 2 | nav2-kien-truc cbs | OP | hai xe chạy cùng lúc mà không nghe nhầm lệnh của nhau
""")

chapter(7, "MuJoCo: mô hình robot", "Mỗi thẻ XML nghĩa là gì, và vì sao URDF nạp vào thì sai?",
        "Chuyển URDF của repo A sang MJCF, thả rơi mà không nổ.", """
mjmodel-mjdata | mjModel, mjData và cây động học | 2 | 2 | urdf | M1 | biết cái gì cố định, cái gì thay đổi
khung-mjcf | Khung của file MJCF: compiler, option, default | 2 | 2 | mjmodel-mjdata | M1 | đọc được một file MJCF lạ
worldbody | worldbody: body, joint, geom, site, camera | 2 | 2 | khung-mjcf | M1 | dựng một robot nhỏ bằng tay
actuator | actuator: motor, position, velocity, general | 2 | 2 | worldbody pid | M1 | chọn đúng loại động cơ mô phỏng
sensor | sensor: con số cảm biến trả về là gì | 2 | 2 | worldbody | M1 | biết đơn vị và khung của từng số
mesh-coacd | Mesh, bao lồi và CoACD | 3 | 2 | worldbody | M1 | va chạm đúng hình dạng thật
tendon-equality | tendon, equality, contact | 3 | 2 | worldbody | M1 | kẹp, dây đai và vòng kín
urdf-sang-mjcf | Chuyển URDF, Xacro sang MJCF; ba robot của sách | 3 | 2 | actuator mesh-coacd tendon-equality dong-luc-hoc | M1 | chuyển đổi mà quán tính vẫn đúng
""")

chapter(7, "MuJoCo: vật lý và tiếp xúc", "Vì sao vật trôi khỏi tay kẹp?",
        "Chỉnh cho vật đứng yên trong kẹp và nói rõ đã đổi tham số nào, vì sao.", """
toa-do-suy-rong | Tọa độ suy rộng và tọa độ cực đại | 3 | 2 | urdf-sang-mjcf | M2 | hiểu vì sao MuJoCo khác Gazebo
bo-tich-phan | Bộ tích phân: Euler, implicit, RK4 | 3 | 2 | toa-do-suy-rong | M2 | chọn bước thời gian không nổ
tiep-xuc-mem | Tiếp xúc mềm: solref và solimp | 4 | 2 | bo-tich-phan | M2 | chỉnh độ lún, độ nảy bằng công thức
bo-giai | Bộ giải: Newton, CG, PGS | 4 | 2 | tiep-xuc-mem | M2 | biết lực tiếp xúc được tìm ra thế nào
non-ma-sat | Nón ma sát và condim | 3 | 2 | tiep-xuc-mem | M2 | chọn condim đúng cho bánh và kẹp
vat-troi | Vật trôi trong tay kẹp: impratio và noslip | 3 | 2 | non-ma-sat | M2 | kẹp giữ được vật
banh-xe-mujoco | Bánh xe: skid-steer, Mecanum, băng tải; cấu hình khởi điểm | 3 | 2 | non-ma-sat moi-loai-de | M2 | bánh mô phỏng trượt đúng như thật
""")

chapter(7, "Nối MuJoCo với ROS 2", "Làm sao để Nav2 tưởng đây là robot thật?",
        "SLAM Toolbox vẽ được bản đồ từ /scan của MuJoCo.", """
cai-mujoco | Cài đặt không phá ROS 2 | 1 | 2 | workspace | M3 | cài song song, không hỏng máy
vong-mo-phong | Vòng mô phỏng: dữ liệu nào đang tươi | 2 | 2 | cai-mujoco mjmodel-mjdata | M3 | đọc số đúng thời điểm
jac-ray | Jacobian và tia: mj_jac, mj_ray | 3 | 2 | vong-mo-phong jacobian | M3 | tự làm LiDAR trong mô phỏng
ve-khong-man-hinh | Vẽ không cần màn hình: RGB, depth, segmentation | 2 | 2 | vong-mo-phong camera | M3 | camera giả cho thị giác
mujoco-cpp | C API và C++ | 3 | 2 | vong-mo-phong node-cpp | M3 | chạy MuJoCo trong C++
mujoco-ros2-control | Cách (a): mujoco_ros2_control | 3 | 2 | ros2-control-cli urdf-sang-mjcf | M3 | dùng controller thật trên robot giả
bridge-node | Cách (b): tự viết bridge node, và chọn cách nào | 3 | 2 | jac-ray qos executor moc-thoi-gian | M3 | phát /scan, /odom, /clock đúng giờ
""")

chapter(7, "Từ mô phỏng ra robot thật", "Tin mô phỏng được tới đâu?",
        "Khớp được ma sát và độ trễ từ một bản ghi, rồi dự đoán đúng một bản ghi khác.", """
quy-trinh-sysid | Quy trình và nguyên tắc | 2 | 2 | urdf-sang-mjcf hieu-chinh-banh | M4 | đo cái gì trước, cái gì sau
do-khop-banh | Khớp và bánh: armature, damping, frictionloss | 3 | 2 | quy-trinh-sysid nhan-dang-dong-co | M4 | ba con số làm mô phỏng giống thật
do-tre | Độ trễ | 3 | 2 | do-khop-banh dong-bo-gio | M4 | biết trễ ăn mất bao nhiêu ổn định
do-nhieu | Nhiễu cảm biến: encoder và IMU | 3 | 2 | quy-trinh-sysid loc-huong-imu | M4 | đo nhiễu bằng Allan variance
domain-randomization | Ngẫu nhiên hóa mô phỏng | 3 | 2 | do-tre do-nhieu non-ma-sat | M4 | bộ điều khiển chịu được cái chưa đo
chon-mo-phong | Gazebo, MuJoCo hay Isaac Sim; danh sách nghiệm thu | 2 | 2 | domain-randomization | M4 | chọn công cụ và biết khi nào đủ tin
""")

chapter(8, "Đưa lên xe thật và vận hành", "Từ mô phỏng sang xe thật, làm sao để không đâm vào tường?",
        "Giết từng node một và nói trước được xe dừng sau bao lâu, rồi đo lại đúng như vậy.", """
chon-may-tinh | Chọn máy tính cho robot, và chia việc | 1 | 1 | bam-duong chon-slam | OP | biết việc nào ở ESP32, việc nào ở máy tính, việc nào ở laptop
can-ethercat | CAN và EtherCAT: nói chuyện với động cơ công nghiệp | 3 | 2 | ros2-control-xe | OP | đọc được khung CAN và tính được bus chịu nổi mấy động cơ
kiem-tra-truoc-khi-chay | Lần đầu đặt xe thật xuống đất | 2 | 1 | nav2-kien-truc ros2-control-xe dong-bo-gio | OP | một lệnh trả lời GO hay NO-GO
chan-doan | Chẩn đoán: robot tự nói mình có khỏe không | 2 | 1 | tu-dinh-nghia-interface cong-an-toan | OP | biết cái gì hỏng trước khi xe dừng
an-toan-nhieu-lop | An toàn nhiều lớp | 3 | 1 | chan-doan nav2-kien-truc ros2-control-xe | OP | node nào chết thì xe cũng dừng
docker | Docker: cùng một môi trường ở mọi máy | 2 | 1 | workspace viet-test qos | OP | chạy cùng một phần mềm trên laptop và trên xe
ci | CI: để máy chạy test hộ bạn | 2 | 2 | docker viet-test | OP | code hỏng thì không gộp được vào main
doi-ban-ros | Đổi bản ROS 2: từ Humble sang Jazzy | 2 | 2 | nav2-tham-so ros2-control-xe docker | OP | đọc hướng dẫn của bản khác mà không chép nhầm
""")

chapter(8, "Repo A: xe AMR dùng ESP32", "Trong một xe thật, cái gì hỏng trước?",
        "Chỉ ra ba lỗi đáng sửa nhất của repo A, theo thứ tự, kèm con số.", """
repo-a-kien-truc | Kiến trúc hệ thống thực tế | 2 | 1 | micro-ros amcl-chinh bam-duong | R1 | thấy mọi mảnh đã học nằm ở đâu
repo-a-thuat-toan | Giải phẫu thuật toán từng module | 3 | 1 | repo-a-kien-truc feedforward-windup dong-bo-gio | R1 | đọc code thật bằng công thức đã biết
repo-a-loi | Khung tọa độ, thời gian và lỗi tiềm ẩn | 3 | 1 | repo-a-thuat-toan | R1 | tìm lỗi trước khi robot tìm ra
repo-a-nang-cap | Lộ trình nâng cấp ba cấp độ | 3 | 1 | repo-a-loi ekf | R1 | sửa cái nào trước, được bao nhiêu
repo-a-do | Giao thức đo và kiểm chứng trên MuJoCo | 3 | 2 | repo-a-nang-cap do-khop-banh | R1 | đo để so sánh được
""")

chapter(8, "Repo B: đội AGV phân loại hàng", "Bốn mươi xe chạy chung một sàn thì nghẽn ở đâu?",
        "Chỉ ra nút thắt của cả đội bằng số liệu.", """
repo-b-thuat-toan | Kiến trúc và giải phẫu thuật toán | 4 | 2 | tim-duong-do-thi dong-hoc-vi-sai | R2 | A* theo thời gian trong code thật
repo-b-loi | Khung tọa độ, thời gian và lỗi tiềm ẩn | 3 | 2 | repo-b-thuat-toan | R2 | vì sao khay chạm nhau
repo-b-nang-cap | Nâng cấp, đo và kiểm chứng | 3 | 2 | repo-b-loi non-ma-sat | R2 | tăng năng suất có đo đạc
""")

chapter(8, "Repo C: tay máy có camera ở cổ tay", "Vì sao camera lệch 3 cm mà vẫn gắp được?",
        "Kể được sai số đi qua từng khâu, từ ảnh tới góc servo.", """
repo-c-thuat-toan | Kiến trúc và giải phẫu thuật toán | 4 | 2 | dieu-khien-theo-anh clik | R3 | IBVS và IK trong code thật
repo-c-loi | Khung tọa độ, thời gian và lỗi tiềm ẩn | 3 | 2 | repo-c-thuat-toan | R3 | chỗ nào sai số tự triệt tiêu
repo-c-nang-cap | Nâng cấp, đo và kiểm chứng | 3 | 2 | repo-c-loi hand-eye do-tre | R3 | gắp trúng nhiều hơn, có đo
""")

chapter(9, "Nâng cấp thuật toán cho xe 4WD", "Từ Nav2 mặc định, sửa gì thì được bao nhiêu?",
        "Có bảng ablation của riêng bạn: thêm từng phần một, đo từng phần một.", """
icr-truot | Hai mốc so sánh, trượt ngang và tâm quay tức thời | 4 | 2 | repo-a-nang-cap moi-loai-de banh-xe-mujoco | N1 | ba tham số thay cho một
tre-encoder-imu | Tích phân và độ trễ giữa encoder với IMU | 3 | 2 | robot-localization | N1 | tìm và bù độ trễ
ekf-thich-nghi | EKF thích nghi theo trượt | 4 | 2 | icr-truot ekf | N1 | bộ lọc tự bớt tin bánh khi trượt
tang-banh-rtos | Tầng bánh xe: pin, gia tốc, thời gian thực trên FreeRTOS | 3 | 2 | feedforward-windup micro-ros dong-bo-gio | N1 | bánh đúng tốc độ khi pin yếu
slam-costmap-nang-cap | SLAM và costmap | 3 | 2 | dong-vong costmap | N1 | bớt vòng sai, qua được cửa hẹp
nmpc-banh | Bộ bám đường: RPP, MPPI, NMPC trên tốc độ bánh | 5 | 2 | bam-duong lqr-mpc icr-truot | N1 | bám đường tới giới hạn bánh
ablation | Thêm từng phần thì được bao nhiêu, và thứ tự làm | 3 | 2 | ekf-thich-nghi tang-banh-rtos slam-costmap-nang-cap nmpc-banh repo-a-do | N1 | chứng minh cải tiến bằng số
""")

chapter(9, "Chuyển sang bánh Mecanum", "Có nên đổi bánh không, và phải sửa dòng nào?",
        "Quyết định đổi hay không bằng bảng so sánh, không bằng cảm giác.", """
mecanum-hinh-hoc | Khi nào đáng đổi; hình học con lăn | 3 | 2 | moi-loai-de repo-a-kien-truc | N2 | lắp X hay O, và được gì
mecanum-dong-hoc | Động học: IK, FK và hướng thứ tư bị bỏ quên | 3 | 2 | mecanum-hinh-hoc | N2 | viết động học bốn bánh
mecanum-hong-banh | Phát hiện bánh trượt, nhấc, hỏng encoder | 4 | 2 | mecanum-dong-hoc | N2 | dùng hướng dư để bắt lỗi
mecanum-gioi-han | Giới hạn tốc độ và vì sao dạt ngang bị trôi | 3 | 2 | mecanum-dong-hoc | N2 | giữ đúng hướng khi bánh hết sức
mecanum-odometry | Odometry và gộp cảm biến | 4 | 2 | mecanum-hong-banh ekf-thich-nghi | N2 | vị trí đúng dù con lăn trượt
mecanum-nav2 | Nav2 và AMCL cho xe đi mọi hướng | 3 | 2 | mecanum-odometry amcl-chinh bam-duong | N2 | cấu hình holonomic
mecanum-mo-phong | Mô phỏng: MuJoCo và Gazebo | 3 | 2 | mecanum-dong-hoc banh-xe-mujoco | N2 | chọn mô hình bánh cho đúng việc
mecanum-quyet-dinh | Phần cứng, firmware và ma trận quyết định | 3 | 2 | mecanum-nav2 mecanum-mo-phong tang-banh-rtos | N2 | kế hoạch chuyển đổi từng dòng
""")

# Where the two Udemy courses of Edouard Renard treat the subject of a lesson: course, section, videos. The names are those of the
# public tables of contents, read on 26/12/2026. The videos themselves were not watched.
COURSES = {
    "TF": dict(name="Khóa TF, URDF, RViz, Gazebo", url="https://www.udemy.com/course/ros2-tf-urdf-rviz-gazebo/", sections={
        1: ("Introduction", ""), 2: ("TF (TransForm) Overview", "4 video, 29 phút"), 3: ("Create a URDF for a Robot", "9 video, 1.7 giờ"),
        4: ("Broadcast TFs with the Robot State Publisher", "8 video, 1.2 giờ"), 5: ("Improve the URDF with Xacro", "9 video, 1.1 giờ"),
        6: ("Simulate Your Robot with Gazebo", "15 video, 2.4 giờ"), 7: ("Add a Sensor in Gazebo", "4 video, 39 phút"),
        8: ("Final Project", "5 video, 1.6 giờ")}),
    "NAV": dict(name="Khóa Nav2", url="https://www.udemy.com/course/ros2-nav2-stack/", sections={
        1: ("Introduction", ""), 2: ("Setup and Installation for ROS2 and Nav2", ""), 3: ("Generate a Map with SLAM", ""),
        4: ("Make a Robot Navigate with Nav2", ""), 5: ("Understand the Nav2 Stack", ""),
        6: ("Build Your Own World for Navigation in Gazebo", ""), 7: ("Intro to Adapting a Custom Robot for Nav2", ""),
        8: ("Interact Programmatically With the Navigation Stack", "")}),
}
_COSTMAPS = "Global Planner, Local Planner and Costmaps"
_IO = "Input/Output - Odometry, Sensors and Controller"
VIDEO = {
    "workspace": [("TF", 1, "Install and setup ROS2 [recap]"), ("NAV", 2, "[Recap] Install and Setup ROS2 on Ubuntu 22.04")],
    "viet-launch": [("TF", 4, "Write a Launch file to Start the Robot State Publisher with URDF (XML) | Python Launch File")],
    "dds-xml": [("NAV", 4, "A Quick Fix We Need To Do Before Starting")],
    "tf2": [("TF", 2, "Intro | Visualise a Robot TFs in RViz 2 | Relationship Between TFs, TF tree | What problem are we trying to solve with TF?")],
    "tf2-node": [("TF", 4, "How the Robot State Publisher and URDF Work Together")],
    "urdf": [("TF", 3, "Intro - What is URDF | Your first URDF file: Create and Visualize a Link | Material - Add Some Colors"),
             ("TF", 4, "Run the Robot State Publisher with URDF in the Terminal")],
    "urdf-viet-tay": [("TF", 3, "Combine 2 Links with a Joint | Different Types of Joints in a URDF | Add a Wheel to the Robot | "
                                "Another example of the process to write the URDF right the first time | Activity 01 + Solution"),
                      ("TF", 4, "Create a Robot Description Package to Install the URDF"),
                      ("TF", 6, "Add Inertial Tags in the URDF | Activity 04 - Inertia Macros + Solution | Add Collision Tags in the URDF")],
    "xacro": [("TF", 5, "Intro | Make the URDF Compatible with Xacro | Create Variables with Xacro Properties | Activity 03 + Solution | "
                        "Create Functions with Xacro Macros | Include a Xacro File in Another Xacro File | The Xacro Command to Generate the URDF")],
    "rviz": [("TF", 4, "Activity 02 - Add Rviz Config in the Launch File + Solution")],
    "gazebo-the-gioi": [("TF", 6, "Run Gazebo | How Gazebo Works with ROS | Spawn the Robot in Gazebo | "
                                  "Activity 05 - Launch File to Start the Robot in Gazebo + Solution | Create a World in Gazebo | Launch the Robot in the World"),
                        ("NAV", 6, "Build and Save a World in the Gazebo Building Editor | Import a Floor Plan | Add Objects To the World")],
    "gazebo-cam-bien": [("TF", 6, "Add Gazebo Plugins to Control the Robot | Set up the Gazebo Bridge | Final result and Debugging"),
                        ("TF", 7, "Add a Camera to the URDF | Add a Gazebo Plugin for the Camera | Optional: Quick Fix for the Camera to Work with ROS")],
    "odometry": [("NAV", 7, _IO)],
    "ros2-control-xe": [("NAV", 7, _IO)],
    "luoi-chiem-cho": [("NAV", 3, "What's Inside the Generated Map?")],
    "amcl-y-tuong": [("NAV", 4, "Make the Robot Navigate Using the Generated Map")],
    "amcl-chinh": [("NAV", 5, "TFs and Important Frames")],
    "robot-localization": [("NAV", 7, _IO)],
    "slam-thuc-hanh": [("NAV", 3, "Make the Robot Move in the World | Generate and Save a Map with SLAM in ROS2 | "
                                  "SLAM Activity - Create a New Map in Turtlebot3 House | SLAM Activity - Solution"),
                       ("NAV", 6, "Tips: How To Fix and Improve Maps with Gimp")],
    "costmap": [("NAV", 5, _COSTMAPS)],
    "tim-duong-do-thi": [("NAV", 5, _COSTMAPS)],
    "bam-duong": [("NAV", 4, "Dynamic Obstacle Avoidance"), ("NAV", 5, _COSTMAPS)],
    "nav2-kien-truc": [("NAV", 1, "What Is the Navigation (2) Stack, and Why Do We Need It?"),
                       ("NAV", 2, "Install the Navigation 2 Stack | Install the Tools We'll Need For the Course"),
                       ("NAV", 4, "Make the Robot Navigate Using the Generated Map | Waypoint Follower - Go Through Multiple Nav2 Goals | "
                                  "Navigation Activity - Navigation with turtlebot3_house | Navigation Activity - Solution"),
                       ("NAV", 5, "TFs and Important Frames | The Nav2 Architecture - Explained Step by Step")],
    "nav2-tham-so": [("NAV", 5, "Parameters"),
                     ("NAV", 7, "Intro | TF/URDF | Run Navigation With Your Custom Robot (using slam_toolbox) | Launch File + Parameters")],
    "cay-hanh-vi": [("NAV", 5, "Recovery Behavior | The Nav2 Architecture - Explained Step by Step")],
    "nav2-python": [("NAV", 8, "Discover what Topics and Actions are Used | Simple Commander API - Install and Set the Initial Pose | "
                               "Simple Commander API - Send a Nav2 Goal | Simple Commander API - Waypoint Follower + Downloadable Template | "
                               "Activity - Create a Robot Patrol + Solution")],
    "nav2-go-loi": [("NAV", 4, "A Quick Fix We Need To Do Before Starting | Dynamic Obstacle Avoidance")],
    "cad-sang-urdf": [("TF", 5, "Real Meshes - Quick Overview")],
    "tay-may-urdf": [("TF", 8, "Intro - Final Project Overview | Step 1 - URDF Links and Joints | Step 4 - Combine the 2 Robots")],
    "chon-mo-phong": [("TF", 1, "About Gazebo versions")],
}

GOALS = [
    ("Tay máy gắp vật bằng camera (repo C)", ["repo-c-nang-cap"]),
    ("Tay máy 5 khớp tự gắp, tự vòng qua vật cản bằng MoveIt 2", ["moveit-tay-that"]),
    ("Đội nhiều robot trong kho (repo B, CBS, ORCA)", ["repo-b-nang-cap", "cbs", "orca"]),
    ("Đổi sang bánh Mecanum", ["mecanum-quyet-dinh"]),
    ("Nâng cấp xe 4WD tới bảng ablation", ["ablation"]),
    ("Đọc và viết bài báo về SLAM", ["tien-tich-phan", "ba-he-slam", "fastslam", "ekf-slam", "chon-slam"]),
    ("Robot hút bụi, lau nhà", ["phu-san", "frontier", "amcl-chinh", "bam-duong", "chon-slam"]),
]


def closure(targets):
    """The targets and everything they need, in the order of the book."""
    seen, todo = set(), list(targets)
    while todo:
        s = todo.pop()
        if s not in seen:
            seen.add(s)
            todo += LESSONS[s]["needs"]
    return [s for s in LESSONS if s in seen]


def check():
    """What breaks the rule 'a lesson only needs lessons before it, and the first pass never needs the second'."""
    bad = [f"VIDEO: {s} does not exist, or section {v} is not in the course" for s, vs in VIDEO.items() for v in vs
           if s not in LESSONS or v[1] not in COURSES[v[0]]["sections"]]
    for s, x in LESSONS.items():
        for d in x["needs"]:
            if d not in LESSONS:
                bad.append(f"{s} needs {d}, which does not exist")
            elif LESSONS[d]["n"] >= x["n"]:
                bad.append(f"{x['code']} {s} needs {LESSONS[d]['code']} {d}, which comes later")
            elif x["first"] and not LESSONS[d]["first"]:
                bad.append(f"{x['code']} {s} is in the first pass but needs {LESSONS[d]['code']} {d} of the second")
    return bad


if __name__ == "__main__":
    print("\n".join(check()) or f"OK: {len(CHAPTERS)} chapters, {len(LESSONS)} lessons, {sum(x['first'] for x in LESSONS.values())} in the first pass")
