# 6.4. RViz: nhìn thấy điều robot tin

## 6.4.1. Tại sao cần {#tai-sao-can}

Robot đâm vào tường. Có hai khả năng rất khác nhau: robot **không thấy** tường, hoặc **thấy** mà vẫn đi. Đọc log cả ngày cũng khó phân biệt. Nhìn RViz ba giây là biết.

RViz không phải mô phỏng. Nó không có vật lý, không có thế giới. Nó chỉ vẽ ra **điều robot đang tin**. Khi hình trong RViz khác với phòng thật, chỗ khác đó chính là lỗi.

| | Gazebo | RViz |
| --- | --- | --- |
| Cho thấy | thế giới (giả) đang ra sao | robot nghĩ gì về thế giới |
| Tắt đi thì | robot mất cả thế giới | không ảnh hưởng gì tới robot |
| Dùng với robot thật | không | có |

## 6.4.2. Hình dung {#hinh-dung}

RViz là **tấm kính trong suốt nhiều lớp**. Mỗi *Display* là một lớp vẽ một topic: lớp bản đồ, lớp tia laser, lớp đường đi. Mọi lớp phải được căn vào cùng một khung, gọi là *Fixed Frame*.

```mermaid
flowchart LR
    T1["/scan<br/>khung laser_frame"] --> D1["LaserScan"]
    T2["/map<br/>khung map"] --> D2["Map"]
    T3["/robot_description"] --> D3["RobotModel"]
    TF["/tf, /tf_static"] --> FF["đổi hết về<br/>Fixed Frame"]
    D1 --> FF
    D2 --> FF
    D3 --> FF
    FF --> V["hình 3D"]
```

Hệ quả quan trọng: **thiếu một cạnh TF thì lớp đó biến mất**, dù dữ liệu vẫn chảy đều.

## 6.4.3. Giải phẫu {#giai-phau}

![Mô hình xe my_robot trong RViz với các khung tọa độ](../images/rviz-model.png)

*Xe của sách, `display.launch.py`. Trục đỏ là x (ra trước), lục là y (sang trái), lam là z (lên trên). Nhớ theo thứ tự chữ RGB = xyz.*

Launch file bật đúng ba thứ:

```python title="docs/scripts/my_robot_ws/src/my_robot_description/launch/display.launch.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_description/launch/display.launch.py"
```

| Node | Nhận | Phát | Trên robot thật thì ai thay |
| --- | --- | --- | --- |
| `joint_state_publisher_gui` | `/robot_description` | `/joint_states` từ thanh trượt | driver hoặc `joint_state_broadcaster` |
| `robot_state_publisher` | `/robot_description`, `/joint_states` | `/tf`, `/tf_static` | giữ nguyên |
| `rviz2` | mọi thứ | không gì cả | giữ nguyên |

**Các Display dùng hằng ngày:**

| Display | Topic | Chỉnh gì đầu tiên |
| --- | --- | --- |
| RobotModel | `/robot_description` | *Description Topic*. *Alpha* 0.6 để nhìn xuyên thân xe |
| TF | `/tf` | *Marker Scale* 0.2, tắt bớt khung cho đỡ rối |
| LaserScan | `/scan` | *Reliability Policy* = **Best Effort**, *Size (m)* 0.03 |
| Map | `/map` | *Durability Policy* = **Transient Local** |
| Path | `/plan` | màu |
| Odometry | `/odom` | tắt *Covariance* nếu hình elip che hết |

**QoS là lý do số một khiến một lớp trống trơn.** LiDAR phát *Best Effort*; Display để mặc định *Reliable* thì hai bên không nối ([bài 4.2](qos.md)). Bản đồ chỉ phát một lần; Display để *Volatile* mà mở sau thì không bao giờ nhận được.

**Thanh công cụ trên cùng** gửi message thật chứ không chỉ vẽ:

- *2D Pose Estimate* gửi `/initialpose`: "robot đang ở đây" ([bài 12.4](amcl-chinh.md)).
- *2D Goal Pose* gửi `/goal_pose`: "đi tới đây".
- *Publish Point* gửi `/clicked_point`: hữu ích khi cần đọc tọa độ một chỗ trên bản đồ.

Bấm giữ tại điểm đặt, kéo theo hướng mũi xe, thả ra.

## 6.4.4. Làm từng bước {#vi-du-so}

**Bước 1. Bật xe của sách:** `ros2 launch my_robot_description display.launch.py`

**Bước 2. Kiểm tra ba dòng này trước khi nhìn hình.** Mở terminal thứ hai:

```bash
ros2 topic list
ros2 topic hz /tf
ros2 run tf2_ros tf2_echo base_footprint left_wheel
```

```text
/joint_states
/parameter_events
/robot_description
/rosout
/tf
/tf_static

average rate: 9.999

At time 1798369952.346959169
- Translation: [0.000, 0.112, 0.055]
- Rotation: in RPY (degree) [0.000, -0.000, 0.000]
```

Bánh trái ở \(y=0.1115\) (in ra 0.112), cao 0.055 m. Khớp với URDF.

**Bước 3. Kéo thanh trượt `left_wheel_joint`** tới 1.57. `tf2_echo` phải in góc pitch 90°, còn vị trí **không đổi**. Nếu vị trí đổi thì `<origin>` đặt nhầm chỗ.

**Bước 4. Làm hỏng Fixed Frame.** Trong *Global Options*, đổi *Fixed Frame* thành `map`. Mọi lớp biến mất, *Global Status* chuyển đỏ kèm dòng `Frame [map] does not exist`. Đổi lại thành `base_footprint`. Đây là triệu chứng bạn sẽ gặp nhiều nhất trong đời với RViz.

**Bước 5. Lưu cấu hình.** *File → Save Config As* vào `my_robot_description/rviz/`, rồi mở bằng `rviz2 -d file.rviz`. File `.rviz` là YAML đọc được, nên commit nó vào git như code.

**Bước 6. Bộ cấu hình cho cả sách.** `my_robot_bringup/rviz/nav.rviz` có sẵn bản đồ, costmap, tia laser, đường đi. Bạn sẽ dùng nó từ [bài 14.9](slam-thuc-hanh.md):

![Nav2 trong RViz: bản đồ, costmap, tia laser đỏ, đường đi xanh](../images/nav2-rviz.png)

*Đọc hình: đen là tường trong bản đồ, chấm đỏ là tia laser đang đo, viền nhạt là vùng bị thổi phồng, xanh lá là đường đi. Chấm đỏ nằm trùng lên nét đen nghĩa là robot biết đúng mình ở đâu.*

## 6.4.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Mọi thứ trống, *Global Status: Error* | *Fixed Frame* không có trong cây TF | Chọn từ danh sách thả xuống, đừng gõ tay |
| Một lớp báo `No transform from [laser_frame] to [odom]` | Đứt một cạnh, hoặc tên khung trong `header` sai | `ros2 run tf2_tools view_frames` |
| LaserScan không hiện, `ros2 topic hz` vẫn đều | Display để *Reliable* | Đổi thành *Best Effort* |
| Map không hiện khi mở RViz sau cùng | Display để *Volatile* | Đổi thành *Transient Local* |
| `Message Filter dropping message ... queue is full` | Giờ của dữ liệu và của TF không khớp | Kiểm tra `use_sim_time` ở **RViz** nữa: `--ros-args -p use_sim_time:=true` |
| Bánh xe nằm hết ở gốc tọa độ, màu trắng | Có mô hình, chưa có `/joint_states` | Bật `joint_state_publisher_gui` hoặc driver |
| RViz thoát ngay khi mở trong máy ảo | Driver đồ họa | `LIBGL_ALWAYS_SOFTWARE=1 rviz2`, chậm nhưng chạy |

## 6.4.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Chấm đỏ của tia laser lệch đều 10 cm so với tường trong bản đồ, ở mọi hướng nhìn. Nghi cái gì?</summary>

Robot định vị lệch 10 cm (xem AMCL), nếu lệch cùng **một phía của phòng**. Nếu phía lệch xoay theo khi xe xoay thì `laser_joint` trong URDF sai 10 cm, vì lỗi đó gắn vào thân xe.
</details>

<details markdown="1">
<summary>2. Xe đứng yên trong RViz nhưng bánh thật đang quay. Kể ba chỗ cần xem, theo thứ tự.</summary>

`ros2 topic hz /odom` (có dữ liệu không), `ros2 run tf2_ros tf2_echo odom base_footprint` (có thành TF không), rồi *Fixed Frame*: nếu đang là `base_footprint` thì xe **luôn** đứng yên, cả thế giới chạy quanh nó.
</details>

<details markdown="1">
<summary>3. Bài tập: thêm lớp vẽ vết đường xe đã đi trong 10 m vừa qua.</summary>

Thêm Display *Odometry*, topic `/odom`, *Keep* = 100, *Position Tolerance* = 0.1, tắt *Covariance*, *Shape* = Arrow. Mỗi 10 cm một mũi tên, giữ 100 mũi, tức 10 m.
</details>
