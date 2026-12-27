# 17.5. Robot không chịu đi: gỡ lỗi Nav2

## 17.5.1. Tại sao cần {#tai-sao-can}

Bạn gửi đích, robot đứng im. Trên mạng có một trăm câu trả lời cho câu hỏi này, vì có một trăm nguyên nhân. Chỉnh thử tham số lúc này là cách chậm nhất.

Bài này cho một **thứ tự hỏi** cố định. Mỗi câu hỏi chia đôi phần còn lại, nên sáu câu là đủ để biết lỗi nằm ở node nào. Các chuỗi lỗi trong bài được đối chiếu với thư viện Nav2 1.1.18 của Humble, nên bạn tìm nguyên văn được.

## 17.5.2. Hình dung {#hinh-dung}

```mermaid
flowchart TB
    Q1{"Mọi node active?"} -->|không| E1["đọc log ngay trước dòng<br/>Failed to change state"]
    Q1 -->|có| Q2{"TF map → base đủ?"}
    Q2 -->|không| E2["AMCL, odometry"]
    Q2 -->|có| Q3{"Có /plan?"}
    Q3 -->|không| E3["global costmap,<br/>đích, footprint"]
    Q3 -->|có| Q4{"Có cmd_vel_nav?"}
    Q4 -->|không| E4["local costmap,<br/>va chạm phía trước"]
    Q4 -->|có| Q5{"Có /cmd_vel?"}
    Q5 -->|không| E5["velocity_smoother,<br/>lớp an toàn"]
    Q5 -->|có| Q6["Bánh không quay:<br/>controller, driver, pin"]
```

## 17.5.3. Giải phẫu {#giai-phau}

Sáu câu hỏi và lệnh trả lời chúng:

```bash
# 1. ai chưa vào ca?
for n in map_server amcl planner_server controller_server behavior_server bt_navigator velocity_smoother; do
  echo "$n: $(ros2 lifecycle get /$n)"; done

# 2. robot có biết mình ở đâu không?
ros2 run tf2_ros tf2_echo map base_footprint

# 3. có đường không?  (chỉ hỏi, không chạy)
ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
  "{goal: {header: {frame_id: map}, pose: {position: {x: 5.4, y: 3.2}, orientation: {w: 1.0}}}}"

# 4. và 5. lệnh đi tới đâu thì mất?
ros2 topic hz /cmd_vel_nav
ros2 topic hz /cmd_vel

# 6. bánh có nghe không?
ros2 topic echo /odom --field twist.twist.linear.x
```

**Bảng tra theo nguyên văn lỗi:**

| Chuỗi trong log | Từ | Nghĩa thật | Làm gì |
| --- | --- | --- | --- |
| `Waiting for map....` | amcl | `map_server` không phát gì | Đường dẫn bản đồ; xem bẫy ở [bài 17.1](nav2-kien-truc.md) |
| `AMCL cannot publish a pose or update the transform. Please set the initial pose...` | amcl | chưa biết xuất phát ở đâu | *2D Pose Estimate* |
| `Timed out waiting for transform from base_footprint to map to become available` | costmap | thiếu một cạnh TF | câu hỏi 2 |
| `the robot's start position is off the global costmap` | navfn | robot tưởng mình đứng ngoài bản đồ | định vị lại |
| `The goal sent to the navfn planner is off the global costmap` | navfn | đích nằm ngoài ảnh bản đồ | tọa độ đích, hoặc nhầm khung `odom` với `map` |
| `GridBased: failed to create plan with tolerance 0.25` | navfn | bản đồ có chỗ đó, nhưng không có lối vào | nhìn global costmap trong RViz; [bài 17.2](nav2-tham-so.md), Bước 3 |
| `RegulatedPurePursuitController detected collision ahead!` | controller | có đường, nhưng vật cản ngay trước mũi | nhìn local costmap; footprint quá rộng? |
| `Failed to make progress` | controller | ra lệnh mà xe không nhích | câu hỏi 5, 6: lệnh mất dọc đường, hoặc bánh kẹt |
| `Control loop missed its desired rate of 20.0000Hz` | controller | máy đuối | giảm tần số, thu nhỏ local costmap |
| `Sensor origin at (...) is out of map bounds` | costmap | LiDAR nằm ngoài costmap | định vị sai, hoặc local costmap quá nhỏ |
| `Have not received a heartbeat from ...` | lifecycle_manager | một node treo hoặc chết | log của chính node đó |

**Lỗi của DDS chứ không phải của Nav2.** Nav2 có rất nhiều topic và service. Trên một số máy, Fast DDS mặc định của Humble làm lifecycle_manager chờ mãi hoặc service gọi không trả lời. Trước khi nghi tham số, thử một lần với Cyclone DDS:

```bash
sudo apt install ros-humble-rmw-cyclonedds-cpp
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp      # ở MỌI terminal
ros2 daemon stop
```

Hết lỗi thì đó là chuyện của [bài 4.3](dds-xml.md).

## 17.5.4. Làm từng bước {#vi-du-so}

Đọc cách chẩn đoán thì ai cũng thấy dễ. Tự gây lỗi rồi tìm mới nhớ. Bốn ca sau, mỗi ca 5 phút; nhờ người khác gây lỗi hộ thì càng tốt. Kết quả ca 1 và ca 3 chép từ lần chạy thật. Ca 2 và ca 4 là dự đoán theo cách Nav2 hoạt động, bạn chạy để kiểm chứng.

**Ca 1. "Không có đường".** Đặt `inflation_radius: 0.45`, `footprint` phóng to 3.5 lần, gửi đích vào bếp.

- Câu 1, 2: đạt. Câu 3: `failed to create plan`. Dừng ở đây, không cần xem controller.
- Nhìn global costmap: cửa giữa bị tô kín một màu. Nguyên nhân: footprint.

**Ca 2. "Có đường mà đứng im".** Cho LiDAR thấy chính thân xe: hạ `lidar_height` xuống 0.11 trong Xacro để tia chạm vỏ, và đổi `<min>` của `range` thành 0.05.

- Câu 3 đạt, câu 4: `detected collision ahead!`.
- Nhìn local costmap: một vệt đen **dính vào xe và đi theo xe**. Vật cản thật thì đứng yên khi xe đi. Nguyên nhân: LiDAR thấy chính mình.

**Ca 3. "Lệnh mất dọc đường".** Bật Nav2 với `cmd_out:=cmd_vel_smoothed` nhưng không bật lớp an toàn.

- Câu 4 đạt, câu 5: `/cmd_vel` không có ai phát. Log của `controller_server` ghi `Failed to make progress` sau đúng 10 s, thử lại, rồi lại ghi y như vậy 11 s sau.
- `ros2 topic info /cmd_vel_smoothed` in `Publisher count: 1`, `Subscription count: 0`. Không ai nối tiếp.

**Ca 4. "Chạy được một lúc rồi lạc".** Trong lúc xe chạy, dùng Gazebo nhấc xe sang chỗ khác.

- Cả sáu câu đều đạt, mà xe đâm vào tường. Nhìn RViz: laser lệch khỏi tường.
- Sửa: *2D Pose Estimate*, hoặc gọi `/reinitialize_global_localization` rồi cho xe xoay vài vòng. Xem [bài 12.4](amcl-chinh.md).

**Cuối cùng, ghi bag khi gặp lỗi khó.** Một bag 30 s đủ để người khác giúp bạn:

```bash
ros2 bag record /tf /tf_static /scan /odom /map /plan /cmd_vel_nav /cmd_vel \
  /local_costmap/costmap /global_costmap/costmap /rosout
```

## 17.5.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Sửa ba thứ, hết lỗi, không biết nhờ cái nào | Đổi nhiều thứ một lúc | Mỗi lần một thay đổi, thử lại **đúng chuyến cũ** |
| Lỗi chỉ xuất hiện trên xe thật | Giờ lệch, mạng, hoặc bánh | Phát lại bag của xe thật trên laptop: còn lỗi thì là phần mềm |
| Mọi thứ hỏng sau khi tắt bật nhiều lần | Node cũ còn sống | `ros2 node list` có tên lặp hai lần? [Bài 1.3](tien-trinh.md) |
| `ros2 topic list` trống trong khi node đang chạy | Daemon cũ, hoặc khác `ROS_DOMAIN_ID` | `ros2 daemon stop`, `echo $ROS_DOMAIN_ID` |

## 17.5.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. <code>/plan</code> đều 1 Hz, <code>/cmd_vel_nav</code> 20 Hz với <code>linear.x = 0</code> mãi, chỉ có <code>angular.z</code>. Robot đang làm gì?</summary>

Đang xoay tại chỗ để hướng mũi về phía đường (`use_rotate_to_heading`). Nếu xoay mãi không xong: dấu của `angular.z` và chiều quay thật ngược nhau, hoặc góc của odometry bị ngược dấu.
</details>

<details markdown="1">
<summary>2. Vì sao câu hỏi 3 dùng <code>/compute_path_to_pose</code> chứ không nhìn <code>/plan</code>?</summary>

`/plan` chỉ có khi đang có một chuyến đi. Hỏi thẳng planner thì tách riêng được nó khỏi cây hành vi và controller, và nhận được lỗi ngay lập tức.
</details>

<details markdown="1">
<summary>3. Bài tập: viết một script <code>nav_doctor.sh</code> chạy sáu câu hỏi và dừng ở câu đầu tiên không đạt.</summary>

Mỗi câu là một lệnh có `timeout 5`, đạt hay không dựa vào mã thoát hoặc `grep`. Ví dụ câu 1: `timeout 5 ros2 lifecycle get /$n | grep -q "^active"`. Câu 4: `timeout 5 ros2 topic hz /cmd_vel_nav | grep -q "average rate"`. Quy tắc viết script an toàn ở [bài 1.6](shell-script.md).
</details>
