# 28.8. Đổi bản ROS 2: từ Humble sang Jazzy

## 28.8.1. Tại sao cần {#tai-sao-can}

Sách này viết cho Humble. Humble hết hỗ trợ vào **31/5/2027**. Trên mạng, hướng dẫn mới dần chuyển sang Jazzy, và chép một file cấu hình Jazzy về Humble thường làm node chết ngay lúc nạp tham số, với một thông báo không nhắc gì tới phiên bản.

Bài này trả lời ba câu: nên dùng bản nào, đọc hướng dẫn của bản khác thì phải dịch những chỗ nào, và khi tới lúc chuyển thì làm theo thứ tự nào.

## 28.8.2. Hình dung {#hinh-dung}

Các bản ROS 2 giống các đời của cùng một mẫu xe. Vô lăng và chân ga ở chỗ cũ, nên lái được ngay. Nhưng lọc dầu thì không lắp lẫn.

| Bản | Ubuntu | Phát hành | Hết hỗ trợ | Gazebo đi kèm |
| --- | --- | --- | --- | --- |
| **Humble** (LTS) | 22.04 | 5/2022 | 5/2027 | Fortress |
| Jazzy (LTS) | 24.04 | 5/2024 | 5/2029 | Harmonic |
| Kilted | 24.04 | 5/2025 | 12/2026 | Ionic |
| Lyrical (LTS) | 26.04 | 5/2026 | 5/2031 | Jetty |

Ngày lấy từ [endoflife.date](https://endoflife.date/ros-2) và [bảng của Gazebo](https://gazebosim.org/docs/all/releases), xem ngày 27/12/2026. **LTS** là bản hỗ trợ 5 năm; bản thường chỉ khoảng 1.5 năm. Học và làm đồ án: chỉ chọn LTS.

## 28.8.3. Giải phẫu {#giai-phau}

**Phần không đổi**, và đó là phần lớn quyển sách: mọi thuật toán, công thức, TF, URDF, QoS, cách viết node, launch, test, `colcon`.

**Phần phải dịch.** Bảng này dùng cả khi bạn **đọc** hướng dẫn Jazzy mà đang chạy Humble:

| Chỗ | Humble | Jazzy |
| --- | --- | --- |
| `diff_drive_controller`, topic lệnh | `cmd_vel_unstamped` kiểu `Twist`, khi `use_stamped_vel: false` | `cmd_vel`, **chỉ** `TwistStamped` |
| Giới hạn tốc độ của controller | `has_velocity_limits: true` + số | bỏ các dòng `has_...`; không giới hạn thì ghi `.NAN` |
| Nav2 phát lệnh | `Twist` | `Twist`, thêm `enable_stamped_cmd_vel` để đổi sang `TwistStamped` |
| Tên plugin của Nav2 | có chỗ dùng `/`: `nav2_behaviors/Spin` | luôn `::`: `nav2_behaviors::Spin` |
| `progress_checker_plugin` | một tên | `progress_checker_plugins`, một **danh sách** |
| Vùng của `collision_monitor` | `points: [0.23, 0.17, ...]`, `max_points: 3` | `points: "[[0.23, 0.17], ...]"` (chuỗi), `min_points: 4` |
| `collision_monitor` khi mất cảm biến | bỏ qua nguồn đó | **chặn xe**, trừ khi đặt `source_timeout: 0.0` |
| Cây hành vi | BehaviorTree.CPP 3 | bản 4: thêm `BTCPP_format="4"` vào thẻ `root` |
| `bt_navigator` | phải liệt kê `plugin_lib_names` | tự nạp plugin của Nav2, chỉ khai plugin của bạn |
| Lệnh Gazebo | `ign gazebo`, `ign topic` | `gz sim`, `gz topic` |
| Plugin Gazebo | `ignition-gazebo-...-system`, `ignition::gazebo::systems::...` | `gz-sim-...-system`, `gz::sim::systems::...` |
| Kiểu message của bridge | `ignition.msgs.LaserScan` | `gz.msgs.LaserScan` |
| Khung của cảm biến | `ignition_frame_id` | `gz_frame_id` |
| `ros2_control` với Gazebo | `ign_ros2_control/IgnitionSystem` | `gz_ros2_control/GazeboSimSystem` |

`min_points` không chỉ là đổi tên. `max_points: 3` nghĩa là "tới 3 điểm vẫn bỏ qua"; `min_points: 4` nghĩa là "từ 4 điểm thì hành động". Cùng một ý, hai con số khác nhau.

Nguồn của bảng: hướng dẫn chuyển bản của Nav2 ([Humble sang Iron](https://docs.nav2.org/migration/Humble.html), [Iron sang Jazzy](https://docs.nav2.org/migration/Iron.html)) và của [ros2_controllers](https://control.ros.org/jazzy/doc/ros2_controllers/doc/migration.html). Cột Humble đã chạy thật trong sách. Cột Jazzy lấy từ tài liệu, **sách chưa chạy**.

## 28.8.4. Làm từng bước {#vi-du-so}

**Bước 1. Có nên chuyển không?** Đang giữa đồ án: không. Bắt đầu dự án mới kéo dài qua 2027: chọn Jazzy trở lên. Máy của bạn là Raspberry Pi 5: Jazzy, hoặc Humble trong [Docker](docker.md).

**Bước 2. Đừng nâng cấp tại chỗ.** Hai bản sống được cạnh nhau: để nguyên máy Ubuntu 22.04, chạy Jazzy trong container:

```bash
docker run --rm -it -v $PWD/src:/ws/src ros:jazzy-ros-base bash
```

**Bước 3. Chuyển theo thứ tự từ dưới lên,** mỗi tầng build và test xong mới lên tầng sau:

1. `my_robot_interfaces`, rồi package chỉ có Python hoặc C++ thuần. Thường không phải sửa gì.
2. `my_robot_description`: đổi plugin Gazebo. Kiểm tra bằng `check_urdf`.
3. Thế giới và bridge. Đạt khi `/scan` có dữ liệu.
4. `controllers.yaml`. Đạt khi xe chạy theo bàn phím (nhớ teleop phải phát `TwistStamped`).
5. SLAM. Vẽ lại bản đồ, so với bản cũ.
6. Nav2. Bắt đầu từ **file mẫu của Jazzy** rồi chép 15 con số của xe bạn sang ([bài 17.2](nav2-tham-so.md)). Đừng sửa dần file cũ.
7. Lớp an toàn. Làm lại **toàn bộ** thí nghiệm giết node: hành vi của `collision_monitor` đã khác.

**Bước 4. Hai máy khác bản thì sao?** Laptop Jazzy và robot Humble đôi khi vẫn thấy nhau với message cơ bản, nhưng không được bảo đảm, và lỗi rất khó hiểu. Dùng cùng một bản ở mọi máy, hoặc chạy RViz bằng ảnh Docker cùng bản với robot.

**Bước 5. Đọc hướng dẫn trên mạng.** Trước khi chép, tìm ba dấu hiệu cho biết nó viết cho bản nào: `gz` hay `ign`; `::` hay `/` trong tên plugin; `TwistStamped` hay `Twist`. Thấy `libgazebo_ros_diff_drive.so` thì đó là Gazebo Classic, đã ngừng hỗ trợ.

## 28.8.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Node Nav2 chết với `parameter ... has invalid type` | File YAML của bản khác | Tra bảng trên |
| Gửi `/cmd_vel` mà xe Jazzy không chạy | Đang gửi `Twist` cho nơi chờ `TwistStamped` | `ros2 topic info -v /cmd_vel` in ra hai kiểu khác nhau |
| `According to the loaded plugin descriptions the class nav2_behaviors::Spin ... does not exist` | Tên kiểu Jazzy trên Humble | Đổi `::` thành `/` cho đúng plugin đó |
| Mô phỏng Jazzy không có LiDAR | Quên đổi `ignition-gazebo-sensors-system` | `gz-sim-sensors-system` |
| `apt` không tìm thấy `ros-jazzy-...` trên 22.04 | Mỗi bản gắn với một Ubuntu | Docker, hoặc cài 24.04 |

## 28.8.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. File Nav2 chép trên mạng có <code>progress_checker_plugins: ["progress_checker"]</code>. Nó viết cho bản nào, và trên Humble chuyện gì xảy ra?</summary>

Từ Iron trở đi. Humble không biết tham số có chữ `s`, nên lờ đi và dùng giá trị mặc định của `progress_checker_plugin`. Không có lỗi nào hiện ra, chỉ là các ngưỡng "coi là kẹt" của bạn không có tác dụng. Đó là loại lỗi khó thấy nhất.
</details>

<details markdown="1">
<summary>2. Vì sao Jazzy bỏ <code>Twist</code> trần ở controller?</summary>

`TwistStamped` có mốc giờ. Controller biết lệnh được tạo lúc nào, nên bỏ được lệnh cũ bị kẹt trong mạng, thay vì chạy theo một lệnh của nửa giây trước.
</details>

<details markdown="1">
<summary>3. Bài tập: viết script in ra mọi chỗ trong workspace của bạn cần sửa khi chuyển sang Jazzy.</summary>

```bash
grep -rnE 'ignition|ign gazebo|cmd_vel_unstamped|use_stamped_vel|has_(velocity|acceleration|jerk)_limits|progress_checker_plugin:|max_points|nav2_[a-z_]+/|main_tree_to_execute' src
```

Chạy trên workspace của sách, nó chỉ ra các file trong `my_robot_description/urdf`, `my_robot_bringup/config`, `worlds`, `launch` và `behavior_trees`. Các package còn lại không có dòng nào.
</details>
