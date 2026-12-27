# 20.4. Cấu hình MoveIt cho tay của bạn

## 20.4.1. Tại sao cần {#tai-sao-can}

[Bài 20.3](moveit-kien-truc.md) dùng tay Panda: ai đó đã viết sẵn mọi file cấu hình. Tay của bạn thì chưa. Bảy file nhỏ đứng giữa bạn và nút *Plan & Execute*. Trang này đi qua từng file: nó nói điều gì, thiếu nó thì hỏng ra sao, và cách kiểm tra.

Bài này cũng có một bất ngờ được **đo**, không phải kể lại: bộ giải động học nghịch mặc định của MoveIt **thất bại 100 trên 100 lần** với tay 5 khớp, ở những chỗ kẹp vẫn với tới được. Biết trước điều đó tiết kiệm cho bạn khoảng một tuần.

## 20.4.2. Hình dung {#hinh-dung}

URDF là **bản vẽ** của tay. Cấu hình MoveIt là **tờ giấy dán kèm** ghi những điều người thợ biết mà bản vẽ không nói: khớp nào làm việc cùng nhau, tư thế nào hay dùng, chỗ nào chạm nhau là bình thường, được chạy nhanh tới đâu, gõ cửa ai để nhờ quay khớp.

```mermaid
flowchart LR
    U["my_arm.urdf.xacro<br/>hình dạng"] --> MG["move_group"]
    S["my_arm.srdf<br/>nhóm, tư thế, cặp được chạm"] --> MG
    K["kinematics.yaml<br/>ai giải động học nghịch"] --> MG
    L["joint_limits.yaml<br/>gia tốc"] --> MG
    O["OMPL<br/>bộ tìm đường"] --> MG
    C["moveit_controllers.yaml<br/>gửi quỹ đạo cho ai"] --> MG
    MG -->|"FollowJointTrajectory"| A["arm_controller"]
    MG -->|"GripperCommand"| G["gripper_controller"]
```

## 20.4.3. Giải phẫu {#giai-phau}

Có hai cách tạo các file này. **MoveIt Setup Assistant** là chương trình có cửa sổ, hỏi từng mục rồi sinh cả package:

```bash
ros2 run moveit_setup_assistant moveit_setup_assistant
```

![Màn hình đầu của MoveIt Setup Assistant](../images/moveit-setup-assistant.jpg)

*Nạp `my_arm.urdf.xacro`, bấm Load Files, rồi đi lần lượt các mục bên trái từ trên xuống.*

Nó tiện, nhưng sinh ra khoảng hai chục file mà bạn không biết cái nào quan trọng. Ở đây ta viết tay bản **nhỏ nhất chạy được**, để hiểu từng dòng. Sau đó dùng Setup Assistant cho robot thứ hai thì bạn đọc được thứ nó sinh ra.

### SRDF: ba điều URDF không nói được

**Nhóm khớp:**

```xml title="docs/scripts/my_robot_ws/src/my_arm_moveit_config/config/my_arm.srdf"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_moveit_config/config/my_arm.srdf:groups"
```

`chain` nói "mọi khớp nằm giữa `base` và `tool0`". `end_effector` nối kẹp vào tay. `passive_joint` nói: ngón phải không ai điều khiển, đừng chờ nó.

**Tư thế có tên**, gọi bằng chữ thay vì năm con số:

```xml title="docs/scripts/my_robot_ws/src/my_arm_moveit_config/config/my_arm.srdf"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_moveit_config/config/my_arm.srdf:poses"
```

**Cặp link không cần kiểm va chạm.** Đừng gõ tay phần này. Máy thử một triệu tư thế ngẫu nhiên và tự kết luận:

```bash
ros2 run moveit_setup_assistant collisions_updater --default --always --trials 1000000 \
  --urdf src/my_arm_description/urdf/my_arm.urdf.xacro \
  --srdf src/my_arm_moveit_config/config/my_arm.srdf --output /tmp/new.srdf
```

| Lý do ghi trong file | Nghĩa | Tay này |
| --- | --- | --- |
| `Adjacent` | hai link kề nhau qua một khớp | 7 cặp |
| `Default` | chạm nhau ngay ở tư thế 0 | 1 cặp: hai ngón khi khép |
| `Never` | một triệu lần thử chưa chạm lần nào | 20 cặp |

Cộng lại 28, đúng bằng tổng số cặp của 8 link có hình. Kết luận thú vị: trong giới hạn khớp đã khai, tay này **không thể tự đụng vào chính mình**. Bàn, tường và vật cầm thì vẫn được kiểm, vì chúng không nằm trong danh sách.

### Bốn file YAML

**Ai giải động học nghịch:**

```yaml title="docs/scripts/my_robot_ws/src/my_arm_moveit_config/config/kinematics.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_moveit_config/config/kinematics.yaml"
```

**Giới hạn.** URDF có chỗ ghi tốc độ mà **không có chỗ ghi gia tốc**. Thiếu gia tốc, bộ gán thời gian không biết phải tăng tốc từ từ:

```yaml title="docs/scripts/my_robot_ws/src/my_arm_moveit_config/config/joint_limits.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_moveit_config/config/joint_limits.yaml"
```

**Gửi cho ai.** Tên và danh sách khớp phải trùng từng chữ với file controller ở [bài 20.2](ros2-control-tay-may.md):

```yaml title="docs/scripts/my_robot_ws/src/my_arm_moveit_config/config/moveit_controllers.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_moveit_config/config/moveit_controllers.yaml"
```

`arm_controller` cộng `follow_joint_trajectory` thành tên action `/arm_controller/follow_joint_trajectory`. Sai một chữ là MoveIt lập được đường mà không chạy được.

**Gom lại trong launch:**

```python title="docs/scripts/my_robot_ws/src/my_arm_moveit_config/launch/moveit.launch.py"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_moveit_config/launch/moveit.launch.py:builder"
```

Dòng `.planning_pipelines(pipelines=["ompl"])` không phải trang trí. Bỏ nó đi, bộ gom tự nạp thêm bộ lập đường công nghiệp Pilz, rồi dừng lại vì tay bạn không có file của Pilz:

```text
pilz_cartesian_limits.yaml doesn't exist
```

## 20.4.4. Làm từng bước {#vi-du-so}

**Bước 1. Kiểm tra trước khi bật.** Ba test, không cần cài MoveIt, so bốn file với nhau và với URDF:

```bash
sudo apt install ros-humble-moveit
colcon build --symlink-install --packages-up-to my_arm_moveit_config && source install/setup.bash
colcon test --packages-select my_arm_moveit_config && colcon test-result --verbose
```

**Bước 2. Bật.**

```bash
ros2 launch my_arm_moveit_config moveit.launch.py rviz:=true
```

Đợi dòng này, chưa có nó thì chưa làm gì cả:

```text
You can start planning now!
```

Ba dòng cảnh báo sau là **vô hại**, đừng đuổi theo: `Cannot infer URDF`, `Cannot infer SRDF` (ta chỉ đường dẫn bằng tay nên nó không cần đoán), và `No 3D sensor plugin(s) defined for octomap updates` (ta chưa có camera).

**Bước 3. Kéo và chạy trong RViz.** Trong khung *MotionPlanning*, tab *Planning*: ở mục *Goal State* chọn `up`, bấm **Plan**, xem bóng ma đi thử, rồi **Execute**. Chọn `ready` để quay về. Đi được cả hai chiều nghĩa là cả bảy file đều đúng.

![Tay 5 khớp đang cầm khối vuông, vòng qua bức tường trong RViz](../images/arm-moveit.jpg)

*Cửa sổ bạn sẽ thấy ở bài sau. Vật màu lục là vật trong thế giới tưởng tượng, màu tím là vật đang được cầm.*

Bây giờ thử **kéo cục tròn** ở đầu kẹp sang bên. Tay đích hầu như không chịu đi theo, thỉnh thoảng nhảy sang chỗ khác. Không phải máy chậm. Đo thử xem.

**Bước 4. Đo bộ giải động học nghịch.** Chương trình `ik_lab.py` lấy 100 tư thế ngẫu nhiên của tay, hỏi MoveIt kẹp đang ở đâu, rồi hỏi ngược lại: "góc khớp nào đưa kẹp tới đó?". Sau đó nó xoay bàn tay đi **chỉ 10°** và hỏi lại:

```bash
ros2 run my_arm_tasks ik_lab.py
```

```text
asked for                                    solved   worst distance  worst turn  mean time
the pose of a random posture of the arm      100/100     0.01 mm     0.0 deg    1.1 ms
the same places, the hand turned 10 deg        0/100     0.00 mm     0.0 deg   52.9 ms
```

*(Chạy ngay sau khi bật launch, khi cảnh còn trống. Có tường và vật trong cảnh thì hàng đầu tụt xuống vì vài tư thế bị chạm.)*

Vị trí cộng hướng là **6 con số**. Tay có **5 khớp**. Năm ẩn không thể thỏa sáu phương trình, trừ khi sáu số đó tình cờ hợp nhau. Lấy tư thế có thật của tay thì hợp (100/100). Xoay đi 10° thì hết hợp (0/100), và bộ giải dùng hết 50 ms rồi mới chịu thua. Cục tròn trong RViz luôn đòi đủ 6 số, nên nó "không chịu đi".

**Bước 5. Ba lối ra, và cái giá của từng lối.**

*Lối 1: bỏ hướng.* Đổi `position_only_ik: true`, bật lại, đo lại:

```text
the pose of a random posture of the arm      100/100   sai 0.01 mm   xoay tới 169.6 deg
the same places, the hand turned 10 deg      100/100   sai 0.01 mm   xoay tới 169.6 deg
```

Vị trí đúng tuyệt đối, còn bàn tay quay đi đâu tùy ý, có lần gần như **lộn ngược**. Dùng được khi chỉ cần chạm vào nút bấm. Không dùng được để gắp.

*Lối 2: đích là vùng, không phải điểm.* Giữ hướng nhưng cho dung sai rộng quanh trục mà tay không làm được. MoveIt nhận kiểu đích này, nhưng nó phải dò ngẫu nhiên nên chậm hơn và không lặp lại.

*Lối 3: tự tính góc khớp, chỉ nhờ MoveIt tìm đường.* Với việc gắp từ trên xuống, ta biết chính xác mình muốn gì: vị trí \((x,y,z)\) và bàn tay chúc thẳng xuống. Đó là 5 điều kiện cho 5 khớp, có công thức đóng ở [bài 19.4](ik-giai-tich.md), đáp án tức thì và lần nào cũng như lần nào.

**Sách chọn lối 3**, và đó cũng là cách phần lớn tay 5 khớp ngoài đời chạy được: **công thức lo điểm đến, MoveIt lo đường đi**.

## 20.4.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Lập được đường, bấm Execute thì `No action server` hoặc `CONTROL_FAILED` | Tên controller hoặc `action_ns` không khớp | `ros2 action list`, so từng chữ với `moveit_controllers.yaml` |
| `Unable to identify any set of controllers that can actuate the specified joints` | Danh sách `joints` thiếu một khớp | Test thứ hai của package bắt lỗi này |
| `No kinematics plugins defined` | Tên nhóm trong `kinematics.yaml` khác tên trong SRDF | Cả hai phải là `arm` |
| Kéo cục tròn mà tay không theo | Tay ít hơn 6 khớp | Bước 4. Dùng tư thế có tên hoặc góc khớp làm đích |
| Tay chạy chậm lạ thường | `default_velocity_scaling_factor` 0.1 do Setup Assistant để | Đổi có chủ ý, đừng quên nó |
| Tay lao đi, giật ở đầu và cuối | Thiếu giới hạn gia tốc | `has_acceleration_limits: true` cho **mọi** khớp; test thứ ba canh việc này |
| Sửa URDF xong MoveIt vẫn vẽ hình cũ | `move_group` đọc URDF **một lần** lúc bật | Tắt hết, bật lại |
| Thêm vỏ hộp vào link rồi MoveIt cứ báo tự va chạm | Danh sách cặp được chạm đã cũ | Chạy lại `collisions_updater` mỗi khi đổi hình |

## 20.4.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Tay 7 khớp thì hàng thứ hai của phép đo sẽ ra sao?</summary>

Gần 100/100, trừ những chỗ ở rìa tầm với. Bảy ẩn cho sáu phương trình còn **thừa** một, nên không những có nghiệm mà có vô số nghiệm. Đó là lý do các ví dụ với Panda luôn trông dễ dàng.
</details>

<details markdown="1">
<summary>2. Một cặp link ghi <code>Never</code> sau một triệu lần thử. Có chắc chúng không bao giờ chạm nhau?</summary>

Không chắc, chỉ là rất khó xảy ra. Nếu tỉ lệ tư thế chạm là \(p\) thì xác suất cả \(10^6\) lần thử đều trượt là \((1-p)^{10^6}\). Với \(p=10^{-6}\), con số đó còn tới 37 %. Tay lớn, nguy hiểm thì để nguyên những cặp nghi ngờ cho MoveIt kiểm; mỗi cặp chỉ tốn vài micro giây.
</details>

<details markdown="1">
<summary>3. Bài tập: thêm tư thế <code>home</code> để cất tay khi tắt máy.</summary>

Tư thế cất tay nên **tự đứng được khi mất điện**: gập gọn, trọng tâm nằm trên đế. Thêm một `group_state` vào SRDF, chạy test để chắc các góc nằm trong giới hạn, bật lại launch, chọn nó trong *Goal State*. Trên tay thật, luôn về `home` rồi mới ngắt điện servo.
</details>
