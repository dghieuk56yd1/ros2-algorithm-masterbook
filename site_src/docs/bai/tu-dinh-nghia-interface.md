# 3.6. Tự định nghĩa message, service, action

## 3.6.1. Tại sao cần {#tai-sao-can}

`Bool`, `Twist`, `LaserScan` có sẵn và đủ cho phần lớn việc. Tới lúc nào đó bạn cần nói một điều mà không kiểu có sẵn nào nói được, ví dụ: "xe được chạy, nhưng chỉ 0.12 m/s, vì pin yếu".

Người mới thường nhét điều đó vào `std_msgs/String`: `"SLOW;0.12;battery low"`. Chạy được ngay, và hỏng dần về sau: mỗi bên tự cắt chuỗi, gõ sai một chữ không ai báo, không ghi được đơn vị, `ros2 topic echo` ra một dòng khó đọc. Kiểu tự định nghĩa bắt lỗi ngay lúc gửi, và tự mang theo tài liệu.

## 3.6.2. Hình dung {#hinh-dung}

Message là một **mẫu đơn in sẵn**. Ô nào ghi gì, đơn vị nào, đã in trên giấy. Người điền không bỏ nhầm ô, người đọc không phải đoán.

```mermaid
flowchart LR
    M["Health.msg<br/>bạn viết, 10 dòng"] -->|"colcon build"| G["rosidl<br/>máy sinh code"]
    G --> P["class Python<br/>my_robot_interfaces.msg.Health"]
    G --> C["struct C++<br/>my_robot_interfaces/msg/health.hpp"]
    G --> T["mô tả kiểu cho DDS<br/>và cho ros2 topic echo"]
```

Bạn chỉ viết file bên trái. Mọi thứ bên phải do máy sinh ra lúc build, nên node Python và node C++ luôn hiểu nhau.

## 3.6.3. Giải phẫu {#giai-phau}

**Một message.** Mỗi dòng là `kiểu tên`. Sau `#` là chú thích, và chú thích là phần quan trọng: nó hiện ra trong `ros2 interface show`.

```text title="docs/scripts/my_robot_ws/src/my_robot_interfaces/msg/Health.msg"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_interfaces/msg/Health.msg"
```

| Cú pháp | Nghĩa | Ví dụ |
| --- | --- | --- |
| `kiểu tên` | một trường | `float32 speed_limit` |
| `kiểu TÊN=giá_trị` | hằng số, tên viết hoa, **không** chiếm chỗ trong message | `uint8 STOP=2` |
| `kiểu[] tên` | mảng dài tùy ý | `string[] reasons` |
| `kiểu[4] tên` | mảng đúng 4 phần tử | `float64[4] wheel_speeds` |
| `kiểu[<=8] tên` | mảng tối đa 8 phần tử, hợp với vi điều khiển | `float32[<=8] cells` |
| `kiểu tên giá_trị` | giá trị mặc định | `float32 ratio 1.0` |
| `gói/Kiểu tên` | lồng một message khác | `std_msgs/Header header` |

Kiểu cơ bản hay dùng: `bool`, `uint8`, `int16`, `int32`, `uint32`, `float32`, `float64`, `string`.

**Bốn quy ước nên theo từ đầu.**

1. Dữ liệu đo từ robot thì dòng đầu là `std_msgs/Header header`: mốc giờ và khung tọa độ ([bài 5.2](tf2.md)). Thiếu nó thì về sau không ghép được với dữ liệu khác.
2. Đơn vị là SI (m, s, rad, V) và ghi trong chú thích.
3. Trạng thái dùng hằng số có tên, không dùng số trần. Người đọc thấy `Health.STOP`, không phải `2`.
4. Giá trị 0 nên là nghĩa **vô hại hoặc chưa biết**, vì message mới tạo có mọi trường bằng 0. Ở đây `level=0` là `OK`, một lựa chọn tiện tay nhưng hơi rủi ro: ai quên điền sẽ vô tình báo "tốt". Vì vậy node gửi `Health` luôn điền đủ, và khóa dừng xe đi bằng một đường khác ([bài 28.5](an-toan-nhieu-lop.md)).

**Một service** có hai phần, ngăn bằng `---`: phần hỏi ở trên, phần trả lời ở dưới.

```text title="docs/scripts/my_robot_ws/src/my_robot_interfaces/srv/SaveSpot.srv"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_interfaces/srv/SaveSpot.srv"
```

`ok` cho máy đọc, `message` cho người đọc. Service nào có thể thất bại cũng nên có đủ hai trường này.

**Một action** có ba phần: goal, result, feedback. [Bài 3.7](viet-action.md) viết một cái.

**Nơi ở của chúng.** Kiểu tự định nghĩa nằm trong một **package riêng**, loại `ament_cmake`, tên kết thúc bằng `_interfaces`. Package Python không sinh được code C++; và để riêng thì package khác dùng được kiểu mà không phải kéo theo node của bạn.

```cmake title="docs/scripts/my_robot_ws/src/my_robot_interfaces/CMakeLists.txt"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_interfaces/CMakeLists.txt"
```

`DEPENDENCIES std_msgs` cần có vì `Health.msg` dùng `std_msgs/Header`. Trong `package.xml`, bốn dòng sau là phần riêng của package loại này:

```xml
<buildtool_depend>rosidl_default_generators</buildtool_depend>
<depend>std_msgs</depend>
<exec_depend>rosidl_default_runtime</exec_depend>
<member_of_group>rosidl_interface_packages</member_of_group>
```

Thiếu dòng cuối thì CMake dừng và nói đúng tên dòng còn thiếu.

## 3.6.4. Làm từng bước {#vi-du-so}

**Bước 1. Tạo package** (bỏ qua nếu dùng sẵn workspace của sách):

```bash
cd ~/my_robot_ws/src
ros2 pkg create my_robot_interfaces --build-type ament_cmake --dependencies std_msgs
mkdir my_robot_interfaces/msg my_robot_interfaces/srv
rm -r my_robot_interfaces/include my_robot_interfaces/src      # package này không có code
```

**Bước 2.** Viết `Health.msg`, `SaveSpot.srv`, sửa `CMakeLists.txt` và `package.xml` như trên.

**Bước 3. Build riêng package đó, nạp lại, rồi hỏi ROS 2 xem đã biết kiểu mới chưa:**

```bash
cd ~/my_robot_ws
colcon build --packages-select my_robot_interfaces
source install/setup.bash
ros2 interface package my_robot_interfaces
```

```text
my_robot_interfaces/msg/Health
my_robot_interfaces/action/DriveDistance
my_robot_interfaces/srv/SaveSpot
```

**Bước 4. Gửi thử từ dòng lệnh, chưa cần viết node nào.** Terminal 1:

```bash
ros2 topic pub -r 1 /health my_robot_interfaces/msg/Health \
  "{header: {stamp: now, frame_id: base_link}, level: 1, speed_limit: 0.12, reasons: ['battery low: 10.5 V']}"
```

Terminal 2, `ros2 topic echo --once /health`:

```text
header:
  stamp:
    sec: 1798369937
    nanosec: 932092884
  frame_id: base_link
level: 1
speed_limit: 0.11999999731779099
reasons:
- 'battery low: 10.5 V'
---
```

`0.12` thành `0.11999999731779099` vì `float32` chỉ giữ khoảng 7 chữ số. Đó không phải lỗi. Nhưng nó nhắc một điều: **đừng so sánh `==` với số thực nhận từ message**.

**Bước 5. Dùng trong Python.** Đọc và thử từng dòng trong `python3`:

```python
from my_robot_interfaces.msg import Health

h = Health(level=Health.SLOW, speed_limit=0.12, reasons=["battery low: 10.5 V"])
h.level == Health.SLOW          # True
Health(level=300)               # AssertionError: The 'level' field must be an unsigned integer in [0, 255]
Health(speed_limit="fast")      # AssertionError: The 'speed_limit' field must be of type 'float'
```

Hai dòng cuối là lý do chính để bỏ `String`: sai kiểu thì hỏng **ngay chỗ viết sai**, không phải ba node phía sau.

**Bước 6. Khai báo ở package dùng nó.** Trong `package.xml` của package node, thêm `<depend>my_robot_interfaces</depend>`. `colcon` đọc dòng này để build package kiểu trước.

## 3.6.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| `ModuleNotFoundError: No module named 'my_robot_interfaces'` | Chưa `source install/setup.bash` sau khi build, hoặc terminal mở trước lần build | `source` lại trong mọi terminal |
| `The message type '...' is invalid` khi `ros2 topic echo` | Terminal đang echo chưa nạp workspace | Như trên |
| Sửa `.msg` rồi mà node vẫn thấy trường cũ | Chưa build lại package kiểu, hoặc node đang chạy là bản cũ | Build, `source`, khởi động lại **cả hai** đầu |
| Build lỗi `Unable to find ... std_msgs/Header` | Thiếu `DEPENDENCIES std_msgs` trong CMake | Thêm vào, và vào `package.xml` |
| Hai máy, một máy không nhận được gì sau khi đổi `.msg` | Hai máy build hai phiên bản khác nhau của cùng một kiểu | Build lại trên cả hai. Humble không kiểm tra giúp bạn |
| Bag cũ không phát lại được | Kiểu đã đổi từ lúc ghi | Thêm trường thì tạo kiểu mới, hoặc giữ bản `.msg` cũ cùng với bag |

**Khi nào không tự định nghĩa.** Có kiểu chuẩn thì dùng kiểu chuẩn: RViz, Nav2, rosbag và mọi công cụ đều hiểu nó. Pin đã có `sensor_msgs/BatteryState`. Bảng chẩn đoán đã có `diagnostic_msgs/DiagnosticArray`. Tìm trước bằng `ros2 interface list | grep -i battery`.

## 3.6.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Vì sao không để <code>Health.msg</code> ngay trong package <code>my_robot</code>?</summary>

`my_robot` là package `ament_python`, không chạy được bộ sinh code. Và nếu để chung, một node C++ ở package khác muốn đọc `Health` sẽ phải phụ thuộc cả package node.
</details>

<details markdown="1">
<summary>2. Bạn cần gửi tốc độ của 4 bánh, 50 lần một giây, từ ESP32. Viết dòng khai báo.</summary>

`float32[4] wheel_speeds   # rad/s, front left, front right, rear left, rear right`. Mảng cố định thì vi điều khiển không phải cấp phát bộ nhớ, và chú thích nói rõ thứ tự bánh cùng đơn vị.
</details>

<details markdown="1">
<summary>3. Bài tập: viết <code>Bumper.msg</code> báo cản trước bị chạm bên trái, bên phải hay cả hai, kèm giờ. Gửi thử bằng <code>ros2 topic pub</code>.</summary>

```text
std_msgs/Header header
bool left
bool right
```

Hai `bool` rõ hơn một số `uint8` có 4 giá trị, vì hai bên độc lập nhau. Nhớ thêm `"msg/Bumper.msg"` vào `rosidl_generate_interfaces`.
</details>
