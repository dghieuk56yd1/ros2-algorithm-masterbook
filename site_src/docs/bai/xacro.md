# 6.3. Xacro: viết một lần, dùng nhiều chỗ

## 6.3.1. Tại sao cần {#tai-sao-can}

Xe có hai bánh giống hệt nhau, mỗi bánh cần `visual`, `collision`, `inertial`. Viết URDF thuần thì bán kính 0.055 phải gõ **năm** lần, và còn ẩn trong quán tính của hai bánh nữa. Đổi bánh to hơn, sửa bốn chỗ, quên một. Xe trong RViz trông vẫn đúng, còn bạn mất một buổi tối đi tìm lý do odometry sai.

Xacro cho phép đặt tên cho con số, đóng gói đoạn lặp, và bật tắt từng phần. Kết quả cuối cùng vẫn là URDF bình thường; ROS 2 không hề biết bạn dùng Xacro.

## 6.3.2. Hình dung {#hinh-dung}

Xacro là **công thức nấu ăn**, URDF là **món đã nấu**. Bạn sửa công thức; máy nấu lại mỗi lần chạy. Không ai sửa trên đĩa đã bày ra bàn.

```mermaid
flowchart LR
    A["my_robot.urdf.xacro<br/>114 dòng, bạn viết"] --> X["xacro"]
    I["inertia.xacro"] --> X
    G["gazebo.xacro"] --> X
    P["drive:=plugin"] -->|"tham số lúc chạy"| X
    X --> U["URDF<br/>máy sinh, không sửa tay"]
```

## 6.3.3. Giải phẫu {#giai-phau}

Sáu công cụ, và gần như chỉ cần sáu cái này.

**1. `xacro:property`: đặt tên cho con số.**

```xml title="docs/scripts/my_robot_ws/src/my_robot_description/urdf/my_robot.urdf.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_description/urdf/my_robot.urdf.xacro:properties"
```

**2. `${...}`: tính ngay trong file.** Bên trong là biểu thức kiểu Python, có sẵn `pi`, `sin`, `cos`, `sqrt`, `radians`. Ví dụ `${lidar_height - wheel_radius}` cho ra độ cao LiDAR so với `base_link`: bạn đo từ sàn bằng thước, máy trừ hộ.

**3. `xacro:arg` và `$(arg ...)`: tham số truyền từ ngoài vào.** Khác `property` ở chỗ đổi được lúc chạy mà không sửa file: `xacro my_robot.urdf.xacro drive:=plugin`.

**4. `xacro:macro`: khuôn đúc.** Khuôn quán tính, viết một lần cho mọi robot về sau:

```xml title="docs/scripts/my_robot_ws/src/my_robot_description/urdf/inertia.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_description/urdf/inertia.xacro:inertia"
```

`*origin` (có dấu sao) nghĩa là khuôn nhận nguyên một **khối XML** chứ không phải một con số; `xacro:insert_block` đặt khối đó vào chỗ cần. Khuôn bánh xe thì nhận một chữ và một dấu:

```xml title="docs/scripts/my_robot_ws/src/my_robot_description/urdf/my_robot.urdf.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_description/urdf/my_robot.urdf.xacro:wheel"
```

Hai dòng cuối gọi khuôn hai lần. `sign="1"` đặt bánh bên trái, `sign="-1"` đặt bên phải. Va chạm là **hình cầu** chứ không phải hình trụ; lý do bất ngờ và có số đo nằm ở [bài 6.5](gazebo-the-gioi.md).

**5. `xacro:include`: ghép file.** Một file cho thân, một file quán tính, một file chỉ dành cho mô phỏng. Đường dẫn tương đối tính từ file đang viết.

**6. `xacro:if`, `xacro:unless`: bật tắt.** Cùng một mô tả dùng cho cả ba hoàn cảnh:

```xml
<xacro:if value="${'$(arg drive)' != 'none'}">
  <xacro:include filename="gazebo.xacro"/>
</xacro:if>
```

`$(arg drive)` được thay chữ trước, rồi `${...}` mới tính. Vì vậy phải có dấu nháy quanh `$(arg drive)`: sau khi thay, biểu thức là `'plugin' != 'none'`.

**Phần còn lại của xe** ghép từ chính những mảnh trên:

```xml title="docs/scripts/my_robot_ws/src/my_robot_description/urdf/my_robot.urdf.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_description/urdf/my_robot.urdf.xacro:body"
```

```xml title="docs/scripts/my_robot_ws/src/my_robot_description/urdf/my_robot.urdf.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_description/urdf/my_robot.urdf.xacro:caster"
```

Bánh mắt trâu trên xe thật lăn được theo mọi hướng. Ở đây nó là một viên bi **trơn** (ma sát 0.01) trượt trên sàn: ít khớp hơn, không rung, và với xe hai bánh chủ động thì cho cùng kết quả.

## 6.3.4. Làm từng bước {#vi-du-so}

**Bước 1. Nấu thử và đếm dòng:**

```bash
cd ~/my_robot_ws/src/my_robot_description/urdf
xacro my_robot.urdf.xacro > /tmp/robot.urdf
wc -l my_robot.urdf.xacro /tmp/robot.urdf
```

```text
 114 my_robot.urdf.xacro
 154 /tmp/robot.urdf
```

Chênh lệch không lớn, vì cái lợi không phải là ngắn. Cái lợi là `0.055` chỉ còn nằm ở **một** dòng.

**Bước 2. Soi kết quả.** `grep -A 20 'link name="left_wheel"' /tmp/robot.urdf`:

```xml
<link name="left_wheel">
  <visual>
    <origin rpy="1.5707963267948966 0 0"/>
    <geometry>
      <cylinder length="0.026" radius="0.055"/>
    </geometry>
    <material name="black"/>
  </visual>
  ...
  <inertial>
    <mass value="0.12"/>
    <inertia ixx="9.750999999999999e-05" ixy="0" ixz="0" iyy="0.0001815" iyz="0" izz="9.750999999999999e-05"/>
  </inertial>
</link>
```

`iyy="0.0001815"`: đúng con số bạn tính tay ở [bài 6.2](urdf-viet-tay.md).

**Bước 3. Kiểm tra bằng máy:** `check_urdf /tmp/robot.urdf`

```text
root Link: base_footprint has 1 child(ren)
    child(1):  base_link
        child(1):  caster
        child(2):  imu_link
        child(3):  laser_frame
        child(4):  left_wheel
        child(5):  right_wheel
```

**Bước 4. Nối vào launch file.** `Command` chạy `xacro` mỗi lần bật, nên không bao giờ có chuyện "quên sinh lại file":

```python
urdf = ParameterValue(Command(["xacro ", model]), value_type=str)
Node(package="robot_state_publisher", executable="robot_state_publisher",
     parameters=[{"robot_description": urdf}])
```

Có hai chi tiết nhỏ mà thiếu thì lỗi khó hiểu: dấu cách sau `xacro`, và `value_type=str`, vì nếu không ROS 2 cố đọc đoạn XML như YAML.

**Bước 5. Viết test giữ cho các con số khớp nhau.** Bán kính bánh có mặt ở URDF, ở file controller, ở firmware. Không ai nhớ sửa cả ba, nên để máy nhớ:

```python title="docs/scripts/my_robot_ws/src/my_robot_bringup/test/test_consistency.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/test/test_consistency.py:inertia"


--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/test/test_consistency.py:wheels"
```

Repo A có đúng loại test này cho firmware. Đây là 12 dòng rẻ nhất mà bạn sẽ viết cho robot.

## 6.3.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| `name 'radius' is not defined when evaluating expression 'radius'` | Gõ sai tên property, hoặc dùng trước khi khai báo | Khai báo ở đầu file; Xacro đọc từ trên xuống |
| Tên khớp trong URDF thành `${side}_wheel` nguyên văn | Quên `xmlns:xacro` ở thẻ `<robot>`, hoặc nạp thẳng file `.xacro` mà chưa chạy `xacro` | Thêm `xmlns:xacro="http://www.ros.org/wiki/xacro"` |
| Đổi `drive:=pluggin` (gõ sai) mà không báo lỗi | `xacro` nhận mọi chữ, không biết chữ nào hợp lệ | Kiểm tra ở launch file bằng `choices=[...]` |
| Tham số lạ `wheel_radus:=1` bị lờ đi | Cũng như trên: Xacro không báo tham số không ai dùng | Soi file đã sinh |
| Lỗi XML ở một dòng chú thích | Trong chú thích XML không được có hai gạch ngang liền nhau | Dùng một gạch |
| Sửa Xacro mà RViz vẫn hình cũ | Đang chạy bản trong `install/` | `colcon build`, hoặc `--symlink-install` rồi bật lại launch |

## 6.3.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Khi nào dùng <code>arg</code>, khi nào dùng <code>property</code>?</summary>

`arg` cho thứ đổi theo **lần chạy**: mô phỏng hay xe thật, tên robot. `property` cho thứ đổi theo **chiếc xe**: bán kính, khối lượng. Đưa bán kính bánh thành `arg` là mời người khác chạy với bán kính sai.
</details>

<details markdown="1">
<summary>2. Bài tập: xe của bạn có 4 bánh. Viết phần gọi khuôn, biết trục trước cách trục sau 0.20 m.</summary>

Thêm một tham số cho khuôn: `params="name x sign"`, đổi `<origin>` thành `xyz="${x} ${sign*wheel_separation/2} 0"`, rồi gọi bốn lần với `x="0.10"`, `x="-0.10"` và `sign` bằng 1 hoặc −1. Bỏ bánh mắt trâu. Xe 4 bánh kiểu này phải **trượt** khi quay, xem [bài 7.5](moi-loai-de.md).
</details>

<details markdown="1">
<summary>3. Vì sao không commit <code>robot.urdf</code> đã sinh vào git?</summary>

Vì sẽ có hai nguồn cho cùng một sự thật, và chúng sẽ lệch nhau. Ngoại lệ: công cụ không đọc được Xacro (một số bộ nhập URDF) thì sinh file đó trong bước build, đừng sinh bằng tay.
</details>
