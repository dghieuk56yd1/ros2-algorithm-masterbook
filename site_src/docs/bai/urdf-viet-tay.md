# 6.2. Viết URDF đầu tiên bằng tay

## 6.2.1. Tại sao cần {#tai-sao-can}

[Bài 6.1](urdf.md) cho thấy URDF biến thành TF như thế nào. Bài này bạn **tự viết** một file, từ trang trắng tới một chiếc xe hai bánh có thể thả vào mô phỏng. Từ đây trở đi, cùng một chiếc xe này sẽ theo bạn tới hết sách: vẽ bản đồ, chạy Nav2, chạy cả đội.

Kích thước lấy đúng theo xe của repo A, để mọi con số bạn tính ở đây dùng lại được cho xe thật.

## 6.2.2. Hình dung {#hinh-dung}

URDF gồm đúng hai loại vật: **link** (một khúc cứng) và **joint** (chỗ nối hai khúc). Giống xếp hình: mỗi miếng chỉ gắn vào **một** miếng khác, nên cả hình là một cái cây.

```mermaid
flowchart TB
    F["base_footprint<br/>cái bóng của xe trên sàn"] -->|"base_joint, fixed<br/>lên 0.055 m"| B["base_link<br/>thân, ở độ cao trục bánh"]
    B -->|"continuous"| L["left_wheel"]
    B -->|"continuous"| R["right_wheel"]
    B -->|"fixed"| C["caster<br/>bánh mắt trâu"]
    B -->|"fixed"| S["laser_frame"]
    B -->|"fixed"| I["imu_link"]
```

## 6.2.3. Giải phẫu {#giai-phau}

**Vì sao có cả `base_footprint` lẫn `base_link`?** `base_link` gắn vào thân, ở độ cao trục bánh. `base_footprint` là điểm chiếu của nó xuống sàn, cao độ 0. Bản đồ và Nav2 làm việc trên mặt sàn nên dùng `base_footprint`. Còn một lý do kỹ thuật: `robot_state_publisher` than phiền khi link gốc có khối lượng, mà `base_footprint` thì không có.

**Thân xe.** Phần đầu của file, đủ để hiện ra màn hình:

```xml title="docs/scripts/my_robot_ws/src/my_robot_description/urdf/first.urdf"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_description/urdf/first.urdf:base"
```

Đọc hai thẻ `<origin>`, vì đây là chỗ nhầm nhiều nhất:

- `<origin>` trong `<visual>` dời **hình vẽ** so với khung của link. Ở đây tâm khối hộp nằm trước trục bánh 2 cm và trên trục 3 cm.
- `<origin>` trong `<joint>` dời **khung con** so với khung cha. Ở đây `base_link` cao hơn sàn đúng một bán kính bánh.

Sửa nhầm chỗ thì hình trông vẫn đúng, nhưng TF sai, và LiDAR sẽ báo tường ở sai chỗ.

**Bánh xe:**

```xml title="docs/scripts/my_robot_ws/src/my_robot_description/urdf/first.urdf"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_description/urdf/first.urdf:wheel"
```

- Hình trụ của URDF luôn có trục dọc theo \(z\). Bánh xe lăn quanh \(y\), nên xoay **hình** đi 90°: `rpy="1.5708 0 0"`.
- Xoay hình thôi, không xoay khớp. Nhờ vậy `axis xyz="0 1 0"` vẫn là trục \(y\) của xe, và **góc dương là lăn về phía trước**: đặt ngón cái tay phải theo \(+y\) (sang trái), bốn ngón còn lại cuộn từ trên về phía trước.
- \(0.1115=\frac{0.223}{2}\): nửa khoảng cách hai bánh.

| `type` | Chuyển động | Dùng cho |
| --- | --- | --- |
| `fixed` | không | cảm biến, vỏ |
| `continuous` | quay không giới hạn | bánh xe |
| `revolute` | quay có giới hạn, **bắt buộc** có `<limit>` | khớp tay máy |
| `prismatic` | trượt có giới hạn, **bắt buộc** có `<limit>` | thanh trượt, tay kẹp |

**Ba thẻ của một link đầy đủ.** Hiện hình chỉ cần `visual`. Muốn thả vào mô phỏng thì cần cả ba:

| Thẻ | Ai dùng | Thiếu thì sao |
| --- | --- | --- |
| `visual` | RViz, cửa sổ Gazebo | không thấy gì, nhưng vẫn chạy |
| `collision` | bộ tính va chạm | xe rơi xuyên sàn, đi xuyên tường |
| `inertial` | bộ tính vật lý | link bị bỏ qua, hoặc cả robot nổ tung |

**Khối lượng và quán tính.** Mô-men quán tính nói "khó quay quanh trục này đến mức nào". Với khối hộp đặc đồng chất, khối lượng \(m\) (kg), cạnh \(x,y,z\) (m):

\[
I_{xx}=\frac{m(y^2+z^2)}{12},\quad I_{yy}=\frac{m(x^2+z^2)}{12},\quad I_{zz}=\frac{m(x^2+y^2)}{12}
\]

Bánh xe là hình trụ bán kính \(r\), bề rộng \(w\), trục \(y\):

\[
I_{yy}=\frac{m r^2}{2},\qquad I_{xx}=I_{zz}=\frac{m(3r^2+w^2)}{12}
\]

**Một phép thử nhanh cho mọi ma trận quán tính:** ba số trên đường chéo đều dương, và tổng của hai số bất kỳ lớn hơn số còn lại. Vật thật nào cũng thỏa. Số bịa kiểu `ixx="1" iyy="1" izz="1"` thỏa phép thử nhưng quá lớn: 1 kg·m² là quán tính của một cái bàn, không phải của bánh xe 120 g.

## 6.2.4. Làm từng bước {#vi-du-so}

**Bước 1. Tính tay quán tính thân xe:** \(m=1.6\) kg, cạnh \(0.28\times0.18\times0.08\) m.

\[
I_{xx}=\frac{1.6(0.18^2+0.08^2)}{12}=\frac{1.6\times0.0388}{12}=0.00517,\quad
I_{yy}=\frac{1.6(0.28^2+0.08^2)}{12}=0.01131,\quad
I_{zz}=\frac{1.6(0.28^2+0.18^2)}{12}=0.01477
\]

Thử: \(0.00517+0.01131=0.01648>0.01477\). Đạt. Bánh xe 0.12 kg: \(I_{yy}=\frac{0.12\times0.055^2}{2}=0.0001815\) kg·m². Hai con số này sẽ xuất hiện lại y nguyên trong file sinh ra ở [bài 6.3](xacro.md).

**Bước 2. Kiểm tra file trước khi mở bất cứ chương trình nào:**

```bash
sudo apt install liburdfdom-tools
check_urdf first.urdf
```

```text
robot name is: first
---------- Successfully Parsed XML ---------------
root Link: base_footprint has 1 child(ren)
    child(1):  base_link
        child(1):  left_wheel
```

**Bước 3. Cố ý làm hỏng, để nhận ra lỗi khi gặp thật.** Gõ nhầm `left_whel` trong thẻ `<child>`:

```text
Error:   Failed to build tree: child link [left_whel] of joint [left_wheel_joint] not found
```

Xóa cả khối `<joint name="left_wheel_joint">`:

```text
Error:   Failed to find root link: Two root links found: [base_footprint] and [left_wheel]
```

Dịch ra tiếng người: có một link không gắn vào đâu, nên cây có hai gốc. Thông báo này gần như luôn nghĩa là **quên một joint hoặc gõ sai tên**.

**Bước 4. Xem hình:**

```bash
ros2 launch my_robot_description display.launch.py \
  model:=$(ros2 pkg prefix my_robot_description)/share/my_robot_description/urdf/first.urdf
```

Kéo thanh trượt `left_wheel_joint` và nhìn trục TF của bánh quay. Bạn thấy một thân xe với **một** bánh. Bài tập ở cuối bài là thêm bánh kia.

**Bước 5. Thêm `collision` và `inertial`.** Tới đây bạn sẽ phải chép kích thước `0.28 0.18 0.08` ba lần cho mỗi link. Chép tới lần thứ hai là lúc nên chuyển sang Xacro, ngay [bài sau](xacro.md).

## 6.2.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| `Two root links found` | Thiếu joint, hoặc sai tên `parent`, `child` | Đọc hai tên trong ngoặc vuông, cái thứ hai là link bị bỏ rơi |
| Bánh nằm bẹp như cái đĩa trên sàn | Quên xoay hình trụ | `rpy="1.5708 0 0"` trong `<visual>` **và** `<collision>` |
| Lệnh tiến mà xe lùi | `axis` là `0 -1 0`, hoặc xoay cả khớp | `axis xyz="0 1 0"`, chỉ xoay hình |
| Xe rung, giật hoặc bắn lên trời khi vào mô phỏng | Quán tính quá nhỏ, quá lớn, hoặc va chạm lồng vào nhau | Tính bằng công thức trên; bỏ `collision` của các vật chồng nhau |
| Chỉ hiện các link cố định, bánh biến mất | Không ai phát `/joint_states` | Chạy `joint_state_publisher_gui`, xem [bài 6.4](rviz.md) |
| Mô hình màu trắng hoặc đỏ hết trong RViz | `material` chỉ khai tên, chưa khai màu ở đâu | Khai `<color>` ở lần dùng đầu tiên |

## 6.2.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Bài tập: thêm bánh phải vào <code>first.urdf</code>.</summary>

Chép khối `left_wheel` và `left_wheel_joint`, đổi tên thành `right_…`, đổi `xyz="0 0.1115 0"` thành `xyz="0 -0.1115 0"`. Giữ nguyên `axis`: hai bánh cùng quay dương là cùng lăn tới. `check_urdf` phải in ra hai con dưới `base_link`.
</details>

<details markdown="1">
<summary>2. LiDAR đặt ở trước trục bánh 0.128 m, cao 0.1475 m so với <strong>sàn</strong>. <code>origin</code> của khớp nối từ <code>base_link</code> là bao nhiêu?</summary>

`base_link` đã cao 0.055 m, nên \(z=0.1475-0.055=0.0925\) m. Viết `xyz="0.128 0 0.0925"`. Đo từ sàn rồi điền thẳng vào là lỗi rất hay gặp.
</details>

<details markdown="1">
<summary>3. Một người đặt <code>ixx=0.001 iyy=0.001 izz=0.005</code>. Vật như vậy có tồn tại không?</summary>

Không. \(0.001+0.001<0.005\). Một tấm phẳng mỏng nhất cũng chỉ đạt dấu bằng \(I_{zz}=I_{xx}+I_{yy}\). Bộ vật lý nhận số này có thể từ chối hoặc cho robot quay loạn.
</details>
