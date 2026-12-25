# ros2-algorithm-masterbook

Sách tự học thuật toán robotics và điều khiển trên ROS 2 Humble (Ubuntu 22.04), từ số 0. Sách có 22 bước, xếp thành sáu tầng.

**Đọc sách tại: https://dghieuk56yd1.github.io/ros2-algorithm-masterbook/**

## Chạy code trong sách

Code nằm trong [`docs/scripts/`](docs/scripts/), đúng đường dẫn mà các lệnh trong sách dùng. Phần lớn chỉ cần numpy, không cần ROS 2 hay robot:

```bash
git clone https://github.com/dghieuk56yd1/ros2-algorithm-masterbook.git && cd ros2-algorithm-masterbook
```

```bash
pip install numpy pytest mujoco
```

```bash
python3 docs/scripts/ch01_diff_drive.py
```

Package ROS 2 mẫu của Bước 3 nằm trong [`docs/scripts/my_robot_ws/src`](docs/scripts/my_robot_ws/src).

## Về repo này

Các thư mục còn lại là bản web đã dựng sẵn, không sửa tay.

Sách có trích các đoạn code ngắn kèm đường dẫn nguồn từ ba repo được phân tích, và dùng ý từ [ros2-zero-to-robot](https://github.com/pouya-mansournia/ros2-zero-to-robot) của Pouya Mansournia (CC BY 4.0, có chỉnh sửa). Danh sách nguồn nằm ở trang [Bản kiểm kê nguồn](https://dghieuk56yd1.github.io/ros2-algorithm-masterbook/00_audit_inventory/).
