# 23.4. Nhiều robot trên một hệ ROS 2

## 23.4.1. Tại sao cần {#tai-sao-can}

Bật hai robot giống hệt nhau trên cùng một mạng. Cả hai đều nghe `/cmd_vel`: một lệnh, hai xe chạy. Cả hai cùng phát `odom → base_footprint`: trong RViz, một chiếc xe nhảy qua nhảy lại giữa hai chỗ, 50 lần mỗi giây.

[CBS](cbs.md) và [ORCA](orca.md) giải bài toán "đi thế nào để không đâm nhau". Bài này giải bài toán đứng trước nó: làm sao để hai robot **tồn tại được** trên cùng một hệ, và ai giao việc cho ai.

## 23.4.2. Hình dung {#hinh-dung}

Hai anh em cùng tên Nam trong một lớp. Cách giải quyết: gọi bằng **họ**. Trong ROS 2, "họ" có hai loại, và phải dùng cả hai:

- **namespace** cho topic, service, node: `/amr1/cmd_vel`;
- **frame prefix** cho khung tọa độ: `amr1/base_link`.

Quên loại thứ hai là lỗi phổ biến nhất, vì đổi namespace **không** đổi tên khung.

```mermaid
flowchart TB
    FM["fleet manager<br/>giao việc, giữ chỗ lối đi"] -->|"/amr1/navigate_to_pose"| A
    FM -->|"/amr2/navigate_to_pose"| B
    subgraph A["amr1"]
        A1["Nav2, AMCL"] --> A2["amr1/odom → amr1/base_footprint"]
    end
    subgraph B["amr2"]
        B1["Nav2, AMCL"] --> B2["amr2/odom → amr2/base_footprint"]
    end
    M["map, dùng chung"] --> A2
    M --> B2
```

## 23.4.3. Giải phẫu {#giai-phau}

**Một robot thành một hàm,** gọi bao nhiêu lần cũng được:

```python title="docs/scripts/my_robot_ws/src/my_robot_bringup/launch/fleet.launch.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/launch/fleet.launch.py:robot"
```

Đi từng dòng:

- `PushRosNamespace(name)`: mọi node trong nhóm tự có `/amr1/` ở trước, **với điều kiện** code dùng tên tương đối. `create_publisher(Twist, "cmd_vel")` thành `/amr1/cmd_vel`. Viết `"/cmd_vel"` có gạch chéo đầu thì namespace vô hiệu. Đây là lý do cả sách viết không gạch chéo.
- `frame_prefix`: `robot_state_publisher` thêm `amr1/` vào mọi khung.
- `prefix:=amr1/` cho Xacro: cảm biến mô phỏng ghi `amr1/laser_frame` vào header.
- `one_tree`: `/amr1/tf` đổi về `/tf` chung. Khung đã có họ nên không đụng nhau, và một RViz xem được cả đội.

**Chung bản đồ hay riêng?**

| | Chung một `map` | Mỗi xe một `map` |
| --- | --- | --- |
| Vị trí xe này nói cho xe kia hiểu | được ngay | phải đổi khung |
| Cần | cùng một file bản đồ, mỗi xe một AMCL | không cần gì |
| Dùng khi | kho, bệnh viện, nhà máy | thám hiểm nơi chưa có bản đồ |

Chung bản đồ: AMCL của mỗi xe có `global_frame_id: map` và `odom_frame_id: amr1/odom`. Cây TF thành một gốc `map` với nhiều nhánh.

**Nhiều xe trên một mạng.** `ROS_DOMAIN_ID` tách hẳn hai hệ, tiện khi hai nhóm học chung phòng, nhưng fleet manager sẽ không nói được với cả hai. Từ khoảng chục xe trở lên, multicast của DDS làm nghẽn Wi-Fi: dùng Discovery Server, hoặc mỗi xe một domain và một cầu nối (Zenoh) chỉ cho vài topic đi qua.

**Fleet manager làm gì?** Bốn việc, theo thứ tự nên xây:

1. Biết ai rảnh: nghe `/amrX/health` và vị trí.
2. Giao việc: xe rảnh **gần nhất tính theo đường đi thật**, không theo đường chim bay. Có `/compute_path_to_pose` của Nav2 để hỏi.
3. Giữ chỗ: lối hẹp chỉ một xe vào mỗi lúc.
4. Sạc: xe dưới 25 % không nhận việc mới.

**Giữ chỗ cho lối hẹp** là một cái khóa có tên và có hạn:

```python
class Aisles:
    """One robot per aisle. A lease runs out by itself, so a dead robot does not block the aisle for ever."""

    def __init__(self, lease=30.0):
        self.lease, self.owner = lease, {}                      # aisle -> (robot, until)

    def ask(self, aisle, robot, now):
        owner, until = self.owner.get(aisle, (None, 0.0))
        if owner not in (None, robot) and now < until:
            return False
        self.owner[aisle] = (robot, now + self.lease)
        return True

    def leave(self, aisle, robot):
        if self.owner.get(aisle, (None, 0.0))[0] == robot:
            del self.owner[aisle]
```

Mỗi xe hỏi **trước** khi vào, đứng chờ ở điểm đợi ngoài lối nếu bị từ chối, và gọi `leave` khi ra. Xe còn trong lối thì hỏi lại đều đặn để gia hạn. Hết hạn mà xe vẫn còn nằm chết trong lối thì sao? Khóa nhả, xe khác vào, và LiDAR cùng costmap phải lo phần còn lại. Khóa để **đỡ kẹt**, không phải để **an toàn**.

## 23.4.4. Làm từng bước {#vi-du-so}

**Bước 1. Bật hai xe:**

```bash
ros2 launch my_robot_bringup fleet.launch.py
ros2 topic list | grep -E "amr|tf"
```

```text
/amr1/cmd_vel      /amr2/cmd_vel
/amr1/joint_states /amr2/joint_states
/amr1/odom         /amr2/odom
/amr1/robot_description /amr2/robot_description
/amr1/scan         /amr2/scan
/tf
/tf_static
```

**Bước 2. Lái một xe, đo cả hai:**

```bash
ros2 topic pub -r 10 -t 40 /amr1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

Kết quả đo: `amr1` đi 0.79 m, `amr2` đi **0 m**. Phép thử này trông thừa, nhưng nó là phép thử duy nhất chứng minh hai xe thật sự tách nhau.

**Bước 3. Kiểm tra cây TF:** `ros2 run tf2_tools view_frames`. Phải có hai cây, gốc `amr1/odom` và `amr2/odom`, không khung nào thiếu họ. Thấy một `base_link` trần là có một node quên prefix.

**Bước 4. Thử khóa lối đi** bằng tay, chưa cần robot:

| Giây | Gọi | Trả lời |
| --- | --- | --- |
| 0 | `ask("A", "amr1", 0)` | True |
| 5 | `ask("A", "amr2", 5)` | **False**, đứng chờ |
| 20 | `ask("A", "amr1", 20)` | True, gia hạn tới 50 |
| 28 | `leave("A", "amr1")` | – |
| 29 | `ask("A", "amr2", 29)` | True |

**Bước 5. Gặp nhau trong hành lang đủ rộng cho hai xe.** Ba cách, từ đơn giản tới khó: luôn đi bên phải (thêm vùng ưu tiên vào costmap); giữ chỗ theo từng đoạn 2 m như ở trên; lập lịch cho cả đội bằng [CBS](cbs.md). Repo B của sách dùng cách thứ ba, xem [bài 30.1](repo-b-thuat-toan.md).

## 23.4.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Một lệnh, hai xe chạy | Có node dùng tên tuyệt đối `/cmd_vel` | Bỏ gạch chéo đầu |
| Xe nhảy qua lại trong RViz | Hai xe cùng phát `odom → base_link` | `frame_prefix`, và prefix trong driver, AMCL, costmap |
| Laser xe này hiện trên thân xe kia | `frame_id` của scan thiếu prefix | Sửa ở driver LiDAR hoặc Xacro |
| Nav2 của amr1 chờ TF mãi | File YAML còn ghi `base_footprint` trần | Đổi mọi `*_frame` thành `amr1/...`, dùng `RewrittenYaml` |
| Hai xe coi nhau là tường di động, cùng đứng lại | Mỗi xe chỉ thấy xe kia là vật cản | Cần luật nhường: ưu tiên theo số xe, hoặc giữ chỗ |
| Thêm xe thứ 8 thì mọi topic giật | Wi-Fi nghẽn vì multicast và ảnh camera | Chỉ đưa ra ngoài xe các topic cần thiết |

## 23.4.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Đặt mỗi xe một <code>ROS_DOMAIN_ID</code> là xong, cần gì namespace?</summary>

Xe thì tách được, nhưng fleet manager chỉ ở trong một domain nên không nói chuyện được với cả đội, RViz cũng chỉ thấy một xe. Domain để tách **hệ thống**, namespace để tách **thành viên** trong một hệ thống.
</details>

<details markdown="1">
<summary>2. amr1 vào lối A rồi hết pin giữa lối. Theo code trên, chuyện gì xảy ra ở giây 30?</summary>

Hạn hết, amr2 xin và được. Nó đi vào, LiDAR thấy amr1, Nav2 không có đường, cây hành vi báo thất bại sau khoảng 15 s. Muốn tốt hơn: fleet manager nghe `/amr1/health`; mức `STOP` thì đánh dấu lối A là đóng cho tới khi có người tới.
</details>

<details markdown="1">
<summary>3. Bài tập: thêm xe thứ ba và viết test cho <code>Aisles</code>.</summary>

Thêm `"amr3": (2.5, 2.0)` vào `FLEET`. Test cần có: người thứ hai bị từ chối; chủ cũ gia hạn được; hết hạn thì người khác vào được; `leave` của người **không** phải chủ không nhả khóa. Trường hợp cuối là chỗ dễ sai nhất.
</details>
