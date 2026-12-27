# 20.2. ros2_control cho tay máy

## 20.2.1. Tại sao cần {#tai-sao-can}

Xe chỉ cần một câu lệnh: chạy 0.2 m/s. Tay máy thì không ai nói "khớp 2 hãy quay 0.4 rad/s" rồi để đó. Câu lệnh cho tay máy là cả **một chuyển động**: giây thứ nhất ở tư thế này, giây thứ hai ở tư thế kia, năm khớp cùng tới đúng lúc.

Bộ điều khiển nhận loại lệnh đó tên là `joint_trajectory_controller`, viết tắt **JTC**. MoveIt chỉ gửi việc cho nó, không điều khiển khớp nào. Vì vậy bài này chạy JTC một mình, **chưa có MoveIt**. Sau này tay đi sai, bạn biết ngay phải nghi tầng nào.

## 20.2.2. Hình dung {#hinh-dung}

Hãy nghĩ tới bản nhạc và người chơi đàn. MoveIt là người soạn nhạc: viết ra các nốt cùng thời điểm của chúng. JTC là người chơi: giữ nhịp, chơi liền mạch **giữa** các nốt, và báo lại khi bị lạc quá xa. Servo là phím đàn.

```mermaid
flowchart TB
    G["FollowJointTrajectory<br/>7 điểm, mỗi điểm có giờ"] --> J["arm_controller (JTC)<br/>nội suy 100 lần mỗi giây"]
    H["GripperCommand<br/>một con số"] --> K["gripper_controller"]
    J -->|"position × 5"| RM["ổ cắm của ros2_control"]
    K -->|"position"| RM
    RM --> M["mock_components/GenericSystem<br/>servo giả, làm theo ngay"]
    RM -.->|"đổi một dòng"| S["driver servo thật"]
    RM -->|"position, velocity"| J
```

So với xe ở [bài 8.8](ros2-control-xe.md): vẫn là cái ổ cắm đó, vẫn là vòng `read → update → write`. Chỉ khác ổ cắm bây giờ nhận **vị trí**, vì servo tự giữ vị trí.

## 20.2.3. Giải phẫu {#giai-phau}

**Ổ cắm**, bảy khớp:

```xml title="docs/scripts/my_robot_ws/src/my_arm_description/urdf/servos.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_description/urdf/servos.xacro:servos"
```

- `mock_components/GenericSystem` là phần cứng **giả** có sẵn trong ros2_control: nhận lệnh gì thì chu kỳ sau trả về đúng cái đó. Nó không có khối lượng, không võng, không trễ. Nó chứng minh **phần mềm** nối đúng, và không chứng minh gì hơn.
- `initial_value` đặt tay ở tư thế sẵn sàng ngay từ đầu. Để toàn số 0 thì tay đứng thẳng, là một tư thế kỳ dị, và mọi thứ ở bài sau bắt đầu khó khăn hơn.
- `hardware` là một `xacro:arg`. Có tay thật thì gọi launch với tên driver khác, không sửa file.

**Controller:**

```yaml title="docs/scripts/my_robot_ws/src/my_arm_description/config/arm_controllers.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_description/config/arm_controllers.yaml"
```

| Tham số | Ý nghĩa | Sai thì thấy gì |
| --- | --- | --- |
| `joints` | khớp nào, **theo thứ tự nào** | MoveIt phải liệt kê cùng danh sách, [bài 20.4](moveit-cau-hinh.md) |
| `command_interfaces` | gửi xuống cái gì | `[position]` cho servo; có `velocity` hoặc `effort` thì phải thêm PID trong mục `gains` |
| `allow_partial_joints_goal` | có nhận lệnh thiếu khớp không | để `false`: thiếu khớp là lỗi, phải báo |
| `open_loop_control` | bắt đầu từ lệnh cũ thay vì từ góc đo được | servo hobby **không báo lại góc**, phải để `true` |
| `constraints.<khớp>.trajectory` | được lệch bao nhiêu khi đang đi | bỏ trống là 0, nghĩa là **không kiểm tra**: tay kẹt mà không ai biết |
| `constraints.<khớp>.goal` và `goal_time` | tới đích sai bao nhiêu, muộn bao lâu thì vẫn tính là xong | chặt quá thì servo thật tới nơi rồi vẫn báo thất bại |
| `allow_stalling` (kẹp) | ngón bị vật chặn lại có tính là thành công | để `false` thì cứ kẹp trúng vật là báo hỏng |

**Gửi một quỹ đạo từ Python.** Toàn bộ phần gửi nằm gọn trong hai hàm:

```python title="docs/scripts/my_robot_ws/src/my_arm_tasks/scripts/wave.py"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_tasks/scripts/wave.py:send"
```

`time_from_start` tính từ lúc **bắt đầu quỹ đạo**, không tính từ điểm trước. Đây là chỗ nhầm phổ biến nhất khi tự viết quỹ đạo.

**Giữa hai điểm, JTC đi kiểu gì?** Tùy bạn cho nó biết bao nhiêu:

| Mỗi điểm có | JTC nối bằng | Kết quả |
| --- | --- | --- |
| góc | đoạn thẳng | góc liền, **tốc độ nhảy** ở mỗi điểm |
| góc, tốc độ | đa thức bậc 3 | tốc độ liền, gia tốc nhảy |
| góc, tốc độ, gia tốc | đa thức bậc 5 | gia tốc cũng liền |

MoveIt gửi cả ba. Tự viết thì ít nhất phải gửi hai. Hàm sau chọn tốc độ ở mỗi điểm bằng độ dốc trung bình của hai điểm hàng xóm:

```python title="docs/scripts/my_robot_ws/src/my_arm_tasks/scripts/wave.py"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_tasks/scripts/wave.py:smooth"
```

## 20.2.4. Làm từng bước {#vi-du-so}

**Bước 1. Bật tay.**

```bash
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers
ros2 launch my_arm_description arm.launch.py rviz:=true        # terminal 1
ros2 control list_controllers                                  # terminal 2
ros2 control list_hardware_interfaces
```

```text
joint_state_broadcaster joint_state_broadcaster/JointStateBroadcaster          active
arm_controller          joint_trajectory_controller/JointTrajectoryController  active
gripper_controller      position_controllers/GripperActionController           active

command interfaces
	joint1/position [available] [claimed]
	...
	left_finger_joint/position [available] [claimed]
	right_finger_joint/position [available] [unclaimed]
```

`right_finger_joint` là `[unclaimed]`, và đúng là phải vậy: nó đi theo ngón trái, không controller nào được cầm nó.

**Bước 2. Một lệnh bằng tay, không viết code.** Quay khớp 1 sang 0.5 rad trong 2 giây:

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint1, joint2, joint3, joint4, joint5],
    points: [{positions: [0.5, 0.0, 1.38, 0.0, 1.45], time_from_start: {sec: 2}}]}}"
```

```text
Goal accepted with ID: 6d3d3c07d5c34b9591ee95590c8470b9
Result:
    error_code: 0
error_string: Goal successfully reached!
Goal finished with status: SUCCEEDED
```

Kẹp thì chỉ một con số, là quãng đường của **một** ngón (m). 0.015 nghĩa là hai ngón cách nhau 3 cm:

```bash
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand \
  "{command: {position: 0.015, max_effort: 2.0}}"
```

**Bước 3. Vẫy tay, hai kiểu.** Bảy điểm, khớp 1 đi qua đi lại giữa \(\pm0.8\) rad, mỗi giây một điểm:

```bash
ros2 run my_arm_tasks wave.py
ros2 run my_arm_tasks wave.py --smooth
```

```text
[wave]: error_code 0 'Goal successfully reached!', worst error on the way 0.93 deg
[wave]: error_code 0 'Goal successfully reached!', worst error on the way 1.38 deg
```

![Góc và tốc độ của khớp 1 khi chỉ gửi góc và khi gửi cả tốc độ](../images/wave.svg)

*Hình vẽ từ công thức nội suy của JTC. Tốc độ lớn nhất ghi được trên `/joint_states` khớp với hình: 1.6 rad/s kiểu gấp khúc và 2.4 rad/s kiểu trơn.*

Đọc hình bên phải trước. Kiểu gấp khúc (cam) bắt servo đổi từ \(+1.6\) sang \(-1.6\) rad/s **ngay tức khắc**. Tay thật không làm được: nó giật, kêu, và rung cả bàn. Kiểu trơn (xanh) đổi dần, thay đổi lớn nhất giữa hai lần đo cách nhau 30 ms chỉ là 0.28 rad/s.

Nhưng trơn cũng có giá, và hình bên trái cho thấy: đường xanh **vượt quá** 0.8, tới 0.822 rad. Đa thức bậc 3 không hứa sẽ nằm trong khoảng giữa hai điểm. Nếu 0.8 là chỗ sát tường thì 0.022 rad ở tầm với 25 cm là 5.5 mm vào tường.

**Bước 4. Con số 0.93° ở đâu ra?** Phần cứng giả làm theo lệnh ngay ở chu kỳ sau, tức trễ đúng một chu kỳ 10 ms. Ở 1.6 rad/s: \(1.6\times0.01=0.016\) rad \(=0.92°\). Ở 2.4 rad/s: 1.38°. Khớp cả hai. Vậy trên tay giả, "sai lệch" chỉ là **độ trễ nhân tốc độ**. Servo thật trễ hơn nhiều. Giả sử 50 đến 100 ms (bạn phải tự đo trên tay mình), cùng chuyển động này sẽ lệch 5° đến 9°, và `trajectory: 0.2` rad (11.5°) được chọn để chừa chỗ cho điều đó.

**Bước 5. Gửi thiếu khớp.** Chỉ gửi `joint1`, `joint2`. Bên gửi thấy vỏn vẹn "Goal was rejected"; lý do nằm ở **terminal của controller**:

```text
[arm_controller]: Joints on incoming trajectory don't match the controller joints.
```

Nhớ thói quen này: action bị từ chối thì đọc log phía **nhận**.

## 20.2.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Vừa bật lên tay giật mạnh về một tư thế | Driver gửi vị trí 0 trước khi đọc vị trí thật | Trong `on_activate()` của driver: đọc trước, lấy số đọc được làm lệnh đầu tiên |
| `Goal was rejected` mà không nói vì sao | Thiếu khớp, sai tên khớp, hoặc `time_from_start` không tăng dần | Đọc terminal của `ros2_control_node` |
| `PATH_TOLERANCE_VIOLATED` giữa đường | Servo không theo kịp hoặc tay bị kẹt | Chạy chậm lại **trước**, rồi mới nghĩ tới nới dung sai |
| `GOAL_TOLERANCE_VIOLATED` dù tay trông đã tới | Trọng lượng kéo servo lệch 1 đến 2° | Bù võng, [bài 20.6](moveit-tay-that.md), hoặc nới `goal` có lý do |
| Tay hobby nhảy cóc khi nhận lệnh mới | Controller lấy "góc đo được" làm điểm đầu, mà góc đó là bịa | `open_loop_control: true` |
| Chỉnh PID của JTC mãi không thấy khác | Interface là `position`: không có PID nào của JTC đang chạy | PID nằm **trong servo**. Muốn chỉnh thì chỉnh thanh ghi của servo |
| Hai chương trình cùng gửi, tay loạn | Quỹ đạo mới **thay thế** quỹ đạo cũ ngay giữa đường | Một lúc chỉ một người lái; hủy goal cũ trước |

## 20.2.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Quỹ đạo có một điểm duy nhất, <code>time_from_start</code> 0.1 s, cách chỗ hiện tại 1 rad. Chuyện gì xảy ra?</summary>

JTC nội suy từ chỗ hiện tại tới đó trong 0.1 s, tức 10 rad/s, và **vẫn nhận lệnh**. JTC không kiểm tra giới hạn tốc độ trong URDF. Thử đúng lệnh này trên tay giả: `Goal successfully reached!` sau 0.1 s. Tay thật bị tụt lại, vượt `trajectory: 0.2` và báo lỗi, sau khi đã giật một cái rất mạnh. Người viết quỹ đạo phải tự lo tốc độ: đó là một phần việc của MoveIt.
</details>

<details markdown="1">
<summary>2. Vì sao điểm cuối cùng phải có tốc độ 0?</summary>

Hết quỹ đạo, JTC giữ nguyên **vị trí** cuối. Nếu lúc đó tay còn đang chạy thì nó phải dừng khựng lại. `with_speeds()` đặt 0 ở cả hai đầu vì lý do này. Humble vẫn nhận quỹ đạo có tốc độ cuối khác 0 và chỉ in cảnh báo; các bản sau từ chối.
</details>

<details markdown="1">
<summary>3. Bài tập: làm sao để đường trơn không vượt quá 0.8 rad mà vẫn không giật?</summary>

Tại các điểm **đổi chiều** (góc trước và góc sau nằm cùng một phía), đặt tốc độ bằng 0 thay vì độ dốc trung bình. Trong `wave.py`, ở mọi đỉnh ±0.8, hai hàng xóm bằng nhau nên độ dốc trung bình đã là 0, trừ đỉnh đầu và đỉnh cuối: hàng xóm của chúng là 0 và ∓0.8. Sửa `with_speeds()` thêm một điều kiện `(b - q) * (q - a) <= 0` thì tốc độ là 0, rồi chạy lại: góc lớn nhất phải đúng 0.800.
</details>
