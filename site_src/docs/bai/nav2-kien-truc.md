# 17.1. Nav2 gồm những gì, và bật nó lên thế nào

## 17.1.1. Tại sao cần {#tai-sao-can}

Bạn đã học riêng từng mảnh: [AMCL](amcl-chinh.md), [costmap](costmap.md), [tìm đường](tim-duong-do-thi.md), [bám đường](bam-duong.md). Nav2 là chỗ ghép chúng lại, thêm người điều phối và cách tự gỡ khi kẹt.

Bật Nav2 bằng một lệnh thì dễ. Nhưng khi robot đứng im, bạn phải biết **mảnh nào** đang chờ mảnh nào. Bài này bật chín node, theo dõi chúng thức dậy lần lượt, và cho robot đi chuyến đầu tiên.

## 17.1.2. Hình dung {#hinh-dung}

Nghĩ tới một chuyến taxi:

| Taxi | Nav2 | Việc |
| --- | --- | --- |
| Tổng đài | `bt_navigator` | nhận khách, quyết định bước tiếp theo |
| Người chỉ đường | `planner_server` | vạch đường trên bản đồ, mỗi giây một lần |
| Tài xế | `controller_server` | đánh lái, 20 lần mỗi giây |
| Định vị GPS | `amcl` | đang ở đâu trên bản đồ |
| Kho bản đồ | `map_server` | giữ file bản đồ |
| Thợ cứu hộ | `behavior_server` | lùi, xoay, chờ khi kẹt |
| Quản lý ca | `lifecycle_manager` | cho mọi người vào ca đúng thứ tự |

```mermaid
flowchart TB
    U["đích: /goal_pose, hoặc code"] -->|"NavigateToPose"| BT["bt_navigator"]
    BT -->|"ComputePathToPose"| P["planner_server<br/>global costmap, khung map"]
    BT -->|"FollowPath"| C["controller_server<br/>local costmap, khung odom"]
    BT -->|"Spin, BackUp, Wait"| B["behavior_server"]
    C -->|"cmd_vel_nav"| V["velocity_smoother"]
    B -->|"cmd_vel_nav"| V
    V -->|"cmd_vel"| W["bánh xe"]
    M["map_server"] -->|"/map"| P
    M --> A["amcl"]
    A -->|"TF map → odom"| P
```

## 17.1.3. Giải phẫu {#giai-phau}

**Hai bản đồ chi phí, hai việc khác nhau.**

| | Global costmap | Local costmap |
| --- | --- | --- |
| Ai dùng | `planner_server` | `controller_server` |
| Khung | `map` | `odom` |
| Kích thước | cả bản đồ | ô 3 × 3 m đi theo xe |
| Cập nhật | 1 Hz | 5 Hz |
| Trả lời câu | "đi lối nào?" | "ngay trước mũi có gì?" |

Local costmap dùng khung `odom` vì `odom` không bao giờ nhảy. Khi AMCL sửa vị trí, `map → odom` giật một cái; nếu local costmap nằm trong `map` thì vật cản trước mũi cũng giật theo, đúng lúc xe đang tránh nó.

**Danh sách node, cũng là thứ tự thức dậy.** Launch file của sách không dùng `nav2_bringup`, để bạn thấy rõ có gì trong đó:

```python title="docs/scripts/my_robot_ws/src/my_robot_bringup/launch/nav.launch.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/launch/nav.launch.py:servers"
```

**Vì sao cần người quản lý ca?** Mỗi node Nav2 là một node có vòng đời ([bài 4.5](lifecycle.md)): sinh ra ở trạng thái `unconfigured`, chưa làm gì. `lifecycle_manager` lần lượt cho từng node *configure* (đọc tham số, cấp bộ nhớ), rồi lần lượt *activate* (bắt đầu làm việc). `planner_server` chỉ bật sau khi `map_server` và `amcl` đã bật, nên không bao giờ tìm đường trên bản đồ rỗng.

```python title="docs/scripts/my_robot_ws/src/my_robot_bringup/launch/nav.launch.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/launch/nav.launch.py:manager"
```

`used` chính là danh sách `SERVERS` ở trên. Khi bật với `slam:=true`, tức là đang vẽ bản đồ, nó bỏ `map_server` và `amcl`, vì lúc đó SLAM Toolbox lo cả bản đồ lẫn vị trí.

Mỗi node còn giữ một "sợi dây" (`bond`) với người quản lý. Node nào chết, dây đứt, người quản lý **tắt cả nhóm**: thà cả đội dừng còn hơn chạy thiếu tài xế.

**Đường đi của lệnh vận tốc.** `controller_server` và `behavior_server` cùng ghi vào `cmd_vel_nav`; `velocity_smoother` làm mượt rồi mới ra `cmd_vel`. Tên `cmd_vel` chỉ xuất hiện ở cuối. Lớp an toàn của [bài 28.5](an-toan-nhieu-lop.md) sẽ chen vào đúng đoạn này.

## 17.1.4. Làm từng bước {#vi-du-so}

**Bước 1. Bật xe, rồi bật Nav2:**

```bash
ros2 launch my_robot_bringup sim.launch.py                  # terminal 1
ros2 launch my_robot_bringup nav.launch.py rviz:=true       # terminal 2
```

Chờ dòng cuối trong đoạn sau. Nếu không tới được dòng đó thì đừng gửi đích, hãy đọc dòng **ngay trước** chỗ dừng:

```text
[lifecycle_manager_navigation]: Configuring map_server
[lifecycle_manager_navigation]: Configuring amcl
...
[lifecycle_manager_navigation]: Activating map_server
[lifecycle_manager_navigation]: Server map_server connected with bond.
...
[lifecycle_manager_navigation]: Activating velocity_smoother
[lifecycle_manager_navigation]: Managed nodes are active
```

**Bước 2. Hỏi trạng thái một node bất kỳ:**

```bash
ros2 lifecycle get /planner_server            # active [3]
```

**Bước 3. Kiểm tra cây TF có đủ ba tầng:** `map → odom` do AMCL phát khoảng 10 Hz, `odom → base_footprint` do bánh xe phát 50 Hz, phần còn lại cố định.

```bash
ros2 run tf2_ros tf2_echo map base_footprint
```

**Bước 4. Nói cho AMCL biết xe đang ở đâu.** Trong căn hộ mẫu, xe đứng đúng chỗ bắt đầu vẽ bản đồ nên file tham số đã đặt sẵn \((0,0,0)\). Với bản đồ của bạn: bấm *2D Pose Estimate* trong RViz, đặt đúng chỗ, kéo theo hướng mũi xe. Đạt khi chấm đỏ của laser nằm trùng lên tường.

**Bước 5. Chuyến đầu tiên.** Bấm *2D Goal Pose* vào bếp (góc trên bên phải). Hoặc từ dòng lệnh:

```bash
ros2 action send_goal --feedback /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 5.4, y: 3.2}, orientation: {w: 1.0}}}}"
```

![Nav2 đang chạy tới bếp](../images/nav2-rviz.png)

Robot tới bếp sau 27 giây. Trong lúc nó chạy, mở terminal thứ ba và xem ba con số:

```bash
ros2 topic hz /plan          # khoảng 1 Hz: vạch lại đường mỗi giây
ros2 topic hz /cmd_vel_nav   # khoảng 20 Hz: tài xế
ros2 topic echo /cmd_vel --field linear.x
```

**Bước 6. Đặt vật cản bất ngờ.** Trong cửa sổ Gazebo, thêm một khối hộp ngay trên đường đi (nút hình khối ở thanh trên). Local costmap thấy nó trong vài phần mười giây, xe giảm tốc; tối đa một giây sau đường mới vòng qua. Đó là phân công giữa tài xế và người chỉ đường.

**Bước 7. Danh sách action của Nav2,** để biết code của bạn gọi được gì:

```text
$ ros2 action list
/assisted_teleop            /follow_waypoints          /navigate_to_pose
/backup                     /compute_path_through_poses /smooth_path
/compute_path_to_pose       /navigate_through_poses     /spin
/follow_path                                            /wait
```

Gọi riêng `/compute_path_to_pose` thì có đường mà xe không chạy: rất tiện để thử planner.

**Bước 8. Khi đã hiểu từng mảnh thì gộp lại một lệnh.** Trước đó đừng dùng: lỗi ở mảnh nào sẽ khó thấy hơn.

```bash
ros2 launch my_robot_bringup all.launch.py                  # mô phỏng, Nav2, RViz
ros2 launch my_robot_bringup all.launch.py mode:=slam       # vẽ bản đồ, bạn lái
ros2 launch my_robot_bringup all.launch.py mode:=explore    # xe tự đi vẽ bản đồ (bài 18.1)
```

## 17.1.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Dừng ở `Waiting for map....` | `map_server` không nạp được file, hoặc nạp file rỗng | Đọc dòng `[map_io]: Loading image_file:` xem đường dẫn nào |
| `Please set the initial pose...` | AMCL chưa biết xe ở đâu | Bước 4 |
| `Timed out waiting for transform from base_footprint to map` lặp vài lần rồi hết | Bình thường lúc khởi động | Chỉ lo khi nó lặp mãi |
| `Failed to change state for node: ...` | Node đó đọc tham số lỗi | Cuộn lên, lỗi thật nằm ngay trước dòng này |
| Đích gửi đi, không node nào phản ứng | `bt_navigator` chưa `active` | `ros2 lifecycle get /bt_navigator` |
| Sửa `nav2.yaml` mà không thấy đổi | Đang chạy bản trong `install/` | `colcon build` rồi bật lại |

Có một bẫy mà chính sách này đã mắc khi viết bài. File tham số có sẵn dòng `map_server: {yaml_filename: ""}` chép từ mẫu mặc định, còn launch file truyền đường dẫn đúng. Kết quả: `Waiting for map....` mãi mãi. Trong Humble, giá trị ghi **dưới tên node** trong file YAML thắng giá trị chung truyền từ launch. Cách sửa: xóa hẳn khối `map_server` khỏi YAML.

## 17.1.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. AMCL chết giữa đường. Xe có dừng không, và sau bao lâu?</summary>

Có. Dây `bond` đứt, `lifecycle_manager` tắt cả nhóm (mặc định chờ 4 s). Trong khoảng đó `controller_server` vẫn chạy bằng local costmap trong khung `odom`, vì nó không cần `map` mỗi chu kỳ. Bốn giây ở 0.3 m/s là 1.2 m, nên lớp an toàn riêng vẫn cần thiết.
</details>

<details markdown="1">
<summary>2. Vì sao không để planner chạy 20 Hz luôn cho nhanh nhạy?</summary>

Vạch đường trên cả bản đồ tốn hơn nhiều so với một lần tính lái. Và đường đổi 20 lần một giây thì tài xế không kịp bám đường nào. Vật cản gần đã có controller lo.
</details>

<details markdown="1">
<summary>3. Bài tập: vẽ lại sơ đồ ở mục Hình dung, thay tên node bằng tên <strong>topic, action, TF</strong> đo được trên máy bạn.</summary>

Dùng `ros2 node info /controller_server` và `ros2 node info /bt_navigator`. Nếu sơ đồ của bạn có `cmd_vel_nav` đi vào `velocity_smoother` và `cmd_vel` đi ra, bạn đã đọc đúng.
</details>
