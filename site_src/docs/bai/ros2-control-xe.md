# 8.8. ros2_control cho bánh xe

## 8.8.1. Tại sao cần {#tai-sao-can}

Trong mô phỏng, một plugin của Gazebo quay bánh hộ bạn. Trên xe thật không có plugin đó. Nếu mỗi nơi dùng một bộ code khác nhau thì thử trong mô phỏng chẳng chứng minh được gì cho xe thật.

`ros2_control` giải quyết đúng chuyện này: **giữ nguyên bộ điều khiển, chỉ thay lớp dưới cùng**. Bài này chạy `diff_drive_controller` trên bánh mô phỏng, rồi viết một driver C++ để vẫn bộ điều khiển đó lái một board thật qua cổng serial.

## 8.8.2. Hình dung {#hinh-dung}

Hãy nghĩ tới ổ cắm điện. Đèn bàn (controller) không cần biết điện đến từ thủy điện hay máy nổ (phần cứng). Miễn là ổ cắm đúng chuẩn.

```mermaid
flowchart TB
    C["/cmd_vel"] --> DD["diff_drive_controller<br/>v, ω → tốc độ hai bánh"]
    DD -->|"command: velocity"| RM["ổ cắm<br/>left_wheel_joint/velocity<br/>right_wheel_joint/velocity"]
    RM --> H1["ign_ros2_control<br/>drive:=control"]
    RM --> H2["my_robot_hardware<br/>drive:=serial"]
    H1 --> G["bánh trong Gazebo"]
    H2 --> E["ESP32 qua USB"]
    RM -->|"state: position"| DD
    DD --> O["/odom, /tf"]
```

Mỗi 20 ms, `controller_manager` làm đúng ba việc theo thứ tự: `read()` phần cứng, `update()` các controller, `write()` phần cứng.

## 8.8.3. Giải phẫu {#giai-phau}

**Ổ cắm được khai trong URDF.** Mỗi khớp nói nó nhận gì và trả gì:

```xml title="docs/scripts/my_robot_ws/src/my_robot_description/urdf/hardware.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_description/urdf/hardware.xacro:hardware"
```

Bản mô phỏng trong `gazebo.xacro` khai **đúng những interface này**, chỉ khác dòng `<plugin>`.

**Controller được khai trong YAML:**

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/config/controllers.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/config/controllers.yaml"
```

| Tham số | Ý nghĩa | Sai thì thấy gì |
| --- | --- | --- |
| `update_rate` | tần số vòng read, update, write | quá thấp thì xe giật; cao hơn tần số board trả lời thì vô ích |
| `wheel_separation`, `wheel_radius` | \(L\) và \(r\) của [bài 7.1](dong-hoc-vi-sai.md) | quay và đi sai tỉ lệ |
| `..._multiplier` | kết quả [hiệu chỉnh](hieu-chinh-banh.md) | để \(L\), \(r\) là số đo bằng thước, còn phần sửa để ở đây |
| `pose_covariance_diagonal` | độ không chắc của odometry, thứ tự \(x,y,z\), roll, pitch, yaw | EKF tin nhầm nguồn, [bài 13.5](robot-localization.md). Số \(10^6\) nghĩa là "đừng tin, tôi không đo" |
| `enable_odom_tf` | tự phát `odom → base_footprint` | có EKF phát rồi mà vẫn để `true` thì robot nhảy qua nhảy lại |
| `cmd_vel_timeout` | im lặng bao lâu thì dừng | bỏ đi thì mất mạng là xe chạy mãi |
| `linear.x`, `angular.z` | giới hạn tốc độ và gia tốc | thiếu giới hạn gia tốc thì bánh trượt |

**Driver cho board thật.** Một class C++ kế thừa `SystemInterface`, nạp như plugin. Khoảng 150 dòng, chia làm bốn phần.

*Phần 1, khai báo.* Đọc tham số từ URDF, và đưa ra **con trỏ** tới các biến. Từ đó controller đọc và ghi thẳng vào biến của bạn, không qua message nào:

```cpp title="docs/scripts/my_robot_ws/src/my_robot_hardware/src/wheel_system.cpp"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_hardware/src/wheel_system.cpp:init"
```

*Phần 2, bật và tắt.* Cổng mở ở chế độ `O_NONBLOCK`: vòng điều khiển **không bao giờ** được ngồi chờ byte. Lúc tắt thì gửi vận tốc 0 trước khi đóng cổng:

```cpp title="docs/scripts/my_robot_ws/src/my_robot_hardware/src/wheel_system.cpp"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_hardware/src/wheel_system.cpp:activate"
```

*Phần 3, đọc.* Byte tới lúc nào nhận lúc đó, ghép thành dòng, đọc được dòng `E trái phải` thì đổi xung ra rad:

```cpp title="docs/scripts/my_robot_ws/src/my_robot_hardware/src/wheel_system.cpp"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_hardware/src/wheel_system.cpp:read"
```

Ba chi tiết quyết định nó dùng được trên xe thật hay không: xung đầu tiên lấy làm mốc 0 (board có thể đã đếm từ trước); dòng rác không làm bộ nhớ phình; và **im lặng quá 0.2 s thì trả về `ERROR`** chứ không lặng lẽ giữ số cũ.

*Phần 4, ghi.* Controller chưa sẵn sàng ghi `NaN`; driver đổi `NaN` thành 0 trước khi gửi:

```cpp title="docs/scripts/my_robot_ws/src/my_robot_hardware/src/wheel_system.cpp"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_hardware/src/wheel_system.cpp:write"
```

Muốn ROS 2 tìm thấy class thì cần thêm file `my_robot_hardware.xml` và dòng `pluginlib_export_plugin_description_file` trong `CMakeLists.txt`. Thiếu một trong hai thì gặp lỗi `class ... does not exist`.

## 8.8.4. Làm từng bước {#vi-du-so}

**Bước 1. Bánh trong mô phỏng:**

```bash
ros2 launch my_robot_bringup sim.launch.py drive:=control
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

```text
joint_state_broadcaster joint_state_broadcaster/JointStateBroadcaster  active
diff_drive_controller   diff_drive_controller/DiffDriveController      active

command interfaces
	left_wheel_joint/velocity [available] [claimed]
	right_wheel_joint/velocity [available] [claimed]
state interfaces
	left_wheel_joint/position
	left_wheel_joint/velocity
	right_wheel_joint/position
	right_wheel_joint/velocity
```

Cách đọc từng dòng nằm ở [bài 8.7](ros2-control-cli.md).

**Bước 2. Thử hạn chờ lệnh.** Gửi 0.2 m/s trong 2.0 s rồi ngừng gửi. Xe tự dừng, odometry báo 0.484 m, đo từ thế giới mô phỏng được 0.4841 m. Hơn 0.4 m vì xe chạy thêm tới khi hết hạn chờ 0.5 s. Làm lại với `drive:=plugin`: xe **không dừng**. Đó là lý do nên chuyển sang `ros2_control` ngay từ trong mô phỏng.

**Bước 3. Driver thật với một board giả.** Không cần phần cứng: chương trình này mở một cổng serial ảo và đóng vai board, có động cơ trễ 80 ms và có watchdog.

```bash
ros2 run my_robot_hardware fake_board.py                          # terminal 1
ros2 launch my_robot_bringup base.launch.py port:=/tmp/wheel_board # terminal 2
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2}, angular: {z: 0.5}}"                          # terminal 3
```

```text
$ ros2 control list_hardware_components
	name: wheels
	type: system
	plugin name: my_robot_hardware/WheelSystem
	state: id=3 label=active
$ ros2 topic echo --once /odom --field twist.twist
linear:  x: 0.2035
angular: z: 0.5106
```

Tính tay: \(\omega_R=\frac{v+\omega L/2}{r}=\frac{0.2+0.5\times0.1115}{0.055}=4.65\) rad/s, \(\omega_L=2.62\) rad/s. Một xung là \(\frac{2\pi}{1320}=0.00476\) rad, nên trong 20 ms tốc độ nhảy theo bậc \(\frac{0.00476}{0.02}=0.238\) rad/s, tức 0.013 m/s ở vành bánh. Vì vậy số đo dao động quanh 0.2 chứ không đứng yên. [Bài 8.3](do-toc-do.md) xử lý chuyện này.

**Bước 4. Rút dây khi xe đang chạy.** Chạy `fake_board.py /tmp/wheel_board --mute-after 12`: sau 12 s board ngừng trả lời.

```text
[ros2_control_node]: [ERROR] [WheelSystem]: nothing from /tmp/wheel_board for 0.20 s
[fake_board]:        watchdog: silent for 0.30 s, wheels off
```

```text
$ ros2 control list_hardware_components
	state: id=1 label=unconfigured
		left_wheel_joint/velocity [unavailable] [unclaimed]
$ ros2 control list_controllers
diff_drive_controller   diff_drive_controller/DiffDriveController      active
```

Hai điều cần nhớ từ màn hình này:

- Có **hai** lớp dừng. Máy tính ngừng gửi vì driver báo lỗi, và **board tự tắt bánh** vì không còn ai gửi. Lớp thứ hai mới là lớp cứu bạn khi chính máy tính chết.
- `list_controllers` vẫn ghi `active`. Muốn biết phần cứng sống hay chết phải hỏi `list_hardware_components`.

**Bước 5. Cắm lại.** Bật lại board rồi:

```bash
ros2 control set_hardware_component_state wheels active
```

Cẩn thận: controller vẫn đang `active`, nên nếu vẫn có ai gửi `/cmd_vel` thì xe **chạy ngay lập tức**. Thử với board giả, tốc độ lên 0.200 m/s liền sau lệnh này. Trên xe thật, dừng nguồn phát lệnh trước.

## 8.8.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Gửi `/cmd_vel` mà bánh không quay, không báo lỗi | Humble: controller nghe `/diff_drive_controller/cmd_vel_unstamped` | Remap như trong `base.launch.py`; Gazebo thì remap trong thẻ `<ros>` của plugin |
| `spawner` chờ mãi `controller_manager` | Xe chưa được thả vào Gazebo, hoặc `ros2_control_node` đã chết | Xem log phía trên; spawner chỉ là người gõ cửa |
| Hai spawner chạy cùng lúc, một cái thất bại | Chúng tranh nhau `controller_manager` | Bật nối tiếp bằng `OnProcessExit`, như trong `sim.launch.py` |
| Bánh quay ngược | Dây động cơ hoặc thứ tự kênh A, B của encoder | Sửa **ở firmware**. Đừng đổi dấu trong YAML, vì sẽ lệch với URDF |
| Bánh tăng tốc mãi không thôi | Dấu của encoder ngược dấu của động cơ, PID trong board đẩy sai chiều | Quay tay từng bánh về phía trước, số xung phải **tăng** |
| Xe chạy giật đều đặn | `read()` hoặc `write()` chặn vòng lặp | `O_NONBLOCK`; đừng in log mỗi chu kỳ |
| `No real-time kernel detected` | Cảnh báo, không phải lỗi | Bỏ qua ở 50 Hz |

Repo A không đi đường này: ESP32 của nó tự tính odometry và nói micro-ROS ([bài 10.1](micro-ros.md)). Cả hai đều đúng. Chọn `ros2_control` khi muốn dùng controller có sẵn hoặc khi xe có cả tay máy; chọn micro-ROS khi muốn vòng tốc độ và odometry nằm trọn trong vi điều khiển.

## 8.8.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Vì sao driver tính vận tốc bằng hiệu vị trí chia thời gian, mà không để board gửi sẵn vận tốc?</summary>

Vị trí (số xung) không mất: rớt một dòng thì dòng sau vẫn đúng. Nếu chỉ gửi vận tốc, rớt một dòng là mất luôn quãng đường trong đó, và odometry sai vĩnh viễn.
</details>

<details markdown="1">
<summary>2. Đặt <code>update_rate</code> 200 Hz với board gửi 50 dòng một giây. Được gì, mất gì?</summary>

Lệnh tới board sớm hơn vài ms. Nhưng 3 trong 4 chu kỳ không có số đo mới, và PID chạy ở máy tính (nếu có) sẽ thấy vận tốc đứng yên rồi nhảy. Tần số vòng nên bằng tần số dữ liệu.
</details>

<details markdown="1">
<summary>3. Bài tập: board của bạn gửi thêm điện áp pin, <code>B 11.7</code>. Đưa nó lên ROS 2.</summary>

Thêm một `<sensor name="battery"><state_interface name="voltage"/></sensor>` vào thẻ `ros2_control`, xuất thêm một `StateInterface` trong `export_state_interfaces()`, và một nhánh `sscanf("B %lf")` trong `read()`. Chạy lại `ros2 topic echo /dynamic_joint_states`: `joint_state_broadcaster` phát nó mà bạn không phải viết publisher nào.
</details>
