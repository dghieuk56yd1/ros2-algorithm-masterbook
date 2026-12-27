# ros2-algorithm-masterbook

Sách tự học thuật toán robot và điều khiển trên ROS 2 Humble (Ubuntu 22.04), từ số 0. Một quyển gồm 9 phần, 33 chương, 201 bài, xếp theo một quy tắc: bài nào cũng chỉ cần những bài đứng trước nó. Lượt 1 có 98 bài, đủ để tự dựng một xe tự hành trong Gazebo với Nav2 rồi đưa lên xe thật; phần còn lại học theo mục tiêu.

**Đọc sách tại: https://dghieuk56yd1.github.io/ros2-algorithm-masterbook/**

Đọc trên máy, không cần mạng: mở file `index.html` bằng trình duyệt. Muốn có cả ô tìm kiếm thì chạy lệnh sau trong thư mục này rồi mở `http://localhost:8000`:

```bash
python3 -m http.server
```

Chưa biết bắt đầu từ đâu thì xem [Cách học](https://dghieuk56yd1.github.io/ros2-algorithm-masterbook/roadmap/). Tra từng thuật toán theo độ khó ở [Bậc thang thuật toán](https://dghieuk56yd1.github.io/ros2-algorithm-masterbook/algorithm_ladder/).

## Chạy code trong sách

Code nằm trong [`docs/scripts/`](docs/scripts/), đúng đường dẫn mà các lệnh trong sách dùng. Phần lớn chỉ cần numpy, không cần ROS 2 hay robot:

```bash
git clone https://github.com/dghieuk56yd1/ros2-algorithm-masterbook.git && cd ros2-algorithm-masterbook
```

```bash
pip install numpy pytest mujoco
```

```bash
python3 docs/scripts/diff_drive.py
```

Workspace ROS 2 mẫu nằm trong [`docs/scripts/my_robot_ws`](docs/scripts/my_robot_ws). Nó có node của chương 3, xe mẫu và Gazebo (chương 6), `ros2_control` cùng driver C++ (chương 8), SLAM (chương 14), Nav2 (chương 17), tay 5 khớp với MoveIt 2 (chương 20), lớp an toàn, chẩn đoán, Docker và CI (chương 28):

```bash
cd docs/scripts/my_robot_ws && rosdep install --from-paths src --ignore-src -y && colcon build
```

```bash
source install/setup.bash && ros2 launch my_robot_bringup all.launch.py mode:=explore   # xe tự vẽ bản đồ căn hộ
```

Tám script và test của chúng đã đổi tên cho khỏi mang số chương cũ:

| Tên cũ | Tên mới |
| --- | --- |
| `ch01_diff_drive.py` | `diff_drive.py` |
| `ch02_wheel_pid.py` | `wheel_pid.py` |
| `ch03_lidar.py` | `lidar_scan.py` |
| `ch03_deskew_node.py` | `lidar_deskew_node.py` |
| `ch03_laser_geometry.cpp` | `lidar_laser_geometry.cpp` |
| `ch04_amcl.py` | `amcl_localization.py` |
| `ch04_nav2_amcl.cpp` | `amcl_nav2.cpp` |
| `ch04_fake_robot.py` | `amcl_fake_robot.py` |

## Sửa sách

Nguồn nằm trong [`site_src/`](site_src/). Mọi thư mục khác, trừ `docs/`, là bản web dựng sẵn: đừng sửa tay, lần dựng sau sẽ ghi đè.

| Muốn sửa | Sửa file |
| --- | --- |
| Thứ tự bài, bài nào cần bài nào, câu hỏi của chương | `site_src/curriculum.py` |
| Trang đầu chương, trang chủ, Cách học, các trang tra cứu | `site_src/docs/` (Markdown) |
| Nội dung một bài | `site_src/docs/bai/<tên bài>.md`, hoặc `site_src/body/bai/<tên bài>.html` với bài giữ ở dạng HTML |
| Phần nào của hai khóa Udemy đi với bài nào | `COURSES` và `VIDEO` trong `site_src/curriculum.py` |
| Trang cũ chuyển về đâu | `site_src/redirects.json` |

Dựng lại cả trang web:

```bash
pip install mkdocs-material==9.8.3 beautifulsoup4 lxml
```

```bash
python3 site_src/build.py
```

Lệnh này dừng và báo lỗi nếu có bài cần tới một bài đứng sau nó.

Sách có trích các đoạn code ngắn kèm đường dẫn nguồn từ ba repo được phân tích, và dùng ý từ [ros2-zero-to-robot](https://github.com/pouya-mansournia/ros2-zero-to-robot) của Pouya Mansournia (CC BY 4.0, có chỉnh sửa). Danh sách nguồn nằm ở trang [Bản kiểm kê nguồn](https://dghieuk56yd1.github.io/ros2-algorithm-masterbook/00_audit_inventory/).
