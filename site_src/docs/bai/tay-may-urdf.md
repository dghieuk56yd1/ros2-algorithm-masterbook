# 20.1. Mô hình cho tay 5 khớp của riêng bạn

## 20.1.1. Tại sao cần {#tai-sao-can}

Mọi ví dụ MoveIt trên mạng dùng tay Panda 7 khớp, có sẵn file, có sẵn cấu hình. Rồi bạn quay về cái tay 5 servo trên bàn mình và không biết bắt đầu từ đâu.

Chương này đi từ file trống tới lúc tay 5 khớp gắp một khối vuông, vòng qua bức tường, đặt xuống chỗ khác. Kích thước đúng bằng tay của repo C ([bài 31.1](repo-c-thuat-toan.md)). Bài đầu tiên chỉ làm một việc: viết mô hình, và **chứng minh bằng số** rằng nó đúng. Mọi bài sau đều tính trên mô hình này. Sai 5 mm ở đây thì kẹp trượt vật 5 mm, và bạn sẽ mất cả buổi đi tìm lỗi trong MoveIt.

## 20.1.2. Hình dung {#hinh-dung}

Xe ở [bài 6.2](urdf-viet-tay.md) là một thân với bánh gắn quanh, như **bàn tay xòe**. Tay máy là các đốt nối đuôi nhau, như **ngón tay**: đốt sau mọc ra từ đầu đốt trước. Cổ tay sai một chút thì mọi thứ phía sau nó sai theo.

```mermaid
flowchart LR
    W["world"] ==>|cố định| B["base"]
    B -->|"joint1<br/>quay ngang (z)"| T["turret"]
    T -->|"joint2, vai<br/>gập (y)"| U["upper"]
    U -->|"joint3, khuỷu<br/>gập (y)"| E["elbow"]
    E -->|"joint4, xoay<br/>cẳng tay (z)"| F["forearm"]
    F -->|"joint5, cổ tay<br/>gập (y)"| P["palm"]
    P -->|trượt| L["left_finger"]
    P -->|trượt| R["right_finger"]
    P ==>|cố định| X["tool0"]
```

`tool0` không phải một vật. Nó là **một điểm có tên**, nằm giữa hai đầu ngón. Khi nói "đưa kẹp tới \((0.2, 0.05, 0.015)\)", ta nói về điểm này.

## 20.1.3. Giải phẫu {#giai-phau}

**Tư thế không.** Chọn trước khi gõ dòng đầu tiên: mọi khớp bằng 0 thì tay đứng thẳng lên trời. Nhờ vậy mọi khớp chỉ cách nhau theo \(z\), không khớp nào cần `rpy`, và chiều cao đầu kẹp lúc đó cộng tay là ra.

**Kích thước đo giữa hai trục quay**, không đo mép vỏ:

```xml title="docs/scripts/my_robot_ws/src/my_arm_description/urdf/my_arm.urdf.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_description/urdf/my_arm.urdf.xacro:size"
```

Cộng lại: \(0.060+0.0325+0.120+0.040+0.090+0.100=0.4425\) m. Đứng thẳng, đầu kẹp phải cao đúng 44.25 cm. Đây là phép thử số một.

**Hai macro lo toàn bộ phần lặp lại.** Mỗi đốt là một thanh hộp mọc lên từ khung của nó; mỗi khớp là một dòng gọi:

```xml title="docs/scripts/my_robot_ws/src/my_arm_description/urdf/my_arm.urdf.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_description/urdf/my_arm.urdf.xacro:bar"
```

`box_inertial` là macro quán tính viết ở [bài 6.3](xacro.md), dùng lại nguyên. Đó là lợi ích của việc để nó ở file riêng.

**Chuỗi đốt và khớp**, đọc từ gốc ra ngọn:

```xml title="docs/scripts/my_robot_ws/src/my_arm_description/urdf/my_arm.urdf.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_description/urdf/my_arm.urdf.xacro:chain"
```

Bốn chi tiết nhỏ mà quan trọng:

- **`l="${base_h - 0.002}"`**: mỗi hộp ngắn hơn khoảng cách hai trục 2 mm. Hai hộp chạm nhau đúng mặt thì bộ kiểm va chạm lúc báo chạm, lúc không, tùy sai số làm tròn.
- **`lower` và `upper` không đối xứng.** Tay thật bị dây, ốc và khung chặn ở mỗi phía một khác. Điền số **đo được**, đừng điền ±1.57 cho đẹp.
- **`effort="0.9"`** là 0.9 N·m, số ghi cho servo MG996R trong URDF của repo C. [Bài 19.7](dong-luc-hoc.md) tính ra vai cần 0.387 N·m chỉ để giữ tay duỗi ngang.
- **`world` rồi mới tới `base`**, nối cố định. MoveIt đặt bàn, tường, vật theo khung `world`; ngày mai tay được bắt lên một cái bệ thì chỉ sửa một khớp này.

**Bàn tay**:

```xml title="docs/scripts/my_robot_ws/src/my_arm_description/urdf/my_arm.urdf.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_description/urdf/my_arm.urdf.xacro:tool"
```

`mimic` nói: ngón phải luôn làm theo ngón trái, vì ngoài đời một servo kéo cả hai qua bánh răng. Nhờ nó, điều khiển kẹp chỉ là **một** con số.

## 20.1.4. Làm từng bước {#vi-du-so}

**Bước 1. Dựng hai package và nhìn cây.**

```bash
cd ~/my_robot_ws && colcon build --symlink-install --packages-up-to my_arm_description
source install/setup.bash
xacro src/my_arm_description/urdf/my_arm.urdf.xacro > /tmp/arm.urdf && check_urdf /tmp/arm.urdf
```

```text
robot name is: my_arm
---------- Successfully Parsed XML ---------------
root Link: world has 1 child(ren)
    child(1):  base
        child(1):  turret
            child(1):  upper
                child(1):  elbow
                    child(1):  forearm
                        child(1):  palm
                            child(1):  left_finger
                            child(2):  right_finger
                            child(3):  tool0
```

File viết tay 79 dòng, file sinh ra 297 dòng. Cây phải **thẳng một mạch** tới `palm`. Có nhánh mọc sớm hơn là gõ nhầm tên `parent`.

**Bước 2. Phép thử số một: đứng thẳng.** Bật tay lên và đặt mọi khớp về 0 bằng thanh trượt:

```bash
sudo apt install ros-humble-joint-state-publisher-gui
ros2 run robot_state_publisher robot_state_publisher --ros-args \
  -p robot_description:="$(cat /tmp/arm.urdf)"                       # terminal 1
ros2 run joint_state_publisher_gui joint_state_publisher_gui         # terminal 2
ros2 run tf2_ros tf2_echo base tool0                                 # terminal 3
```

Mong đợi `Translation: [0.000, 0.000, 0.442]`. `rviz2` với Fixed Frame `world` cho bạn thấy hình.

**Bước 3. Kéo từng thanh trượt, và hỏi ba câu cho mỗi khớp.**

1. Quay có đúng trục không? `joint1` xoay cả tay như cái cổ, `joint4` chỉ xoay từ cẳng tay trở ra.
2. **Số tăng thì tay đi về phía nào?** Theo quy tắc bàn tay phải: ngón cái dọc trục \(y\), các ngón kia cuộn từ \(z\) sang \(x\). Vậy `joint2` tăng thì tay ngả **ra trước**.
3. Hết hành trình có trùng với chỗ tay thật bị kẹt không?

Ghi câu trả lời thứ hai vào giấy. [Bài 20.6](moveit-tay-that.md) cần nó để biết servo nào phải đổi dấu.

**Bước 4. Phép thử số hai: một tư thế không thẳng.** Đặt \(q=(0,\,0,\,1.38,\,0,\,1.45)\), tư thế sẵn sàng sẽ dùng suốt chương. Tay nằm trong mặt phẳng \(xz\), nên tính tay được. Góc nghiêng cộng dồn của ba đoạn: 0, 1.38 và 2.83 rad:

\[
\begin{aligned}
x&=0.120\sin 0+0.130\sin1.38+0.100\sin2.83=0+0.1276+0.0306=0.158\\
z&=0.0925+0.120\cos0+0.130\cos1.38+0.100\cos2.83=0.0925+0.120+0.0247-0.0952=0.142
\end{aligned}
\]

Trong đó \(0.0925=0.060+0.0325\) là độ cao của vai, \(0.130=0.040+0.090\) là khuỷu cộng cẳng tay (khớp 4 chỉ xoay quanh trục của chính nó nên không làm đổi chiều dài). TF trả lời:

```text
- Translation: [0.158, 0.000, 0.142]
- Rotation: in RPY (degree) [180.000, 17.853, 180.000]
```

Khớp. Tay chúc xuống, còn lệch thẳng đứng \(180°-162.1°=17.9°\).

**Bước 5. Phép thử số ba: so với một chương trình viết độc lập.** Bài động học nghịch của sách có sẵn hàm `tip()` cho đúng cái tay này, viết bằng NumPy, không đọc URDF. Lấy 50 tư thế ngẫu nhiên, hỏi cả hai:

```text
50 postures, worst difference 8.3e-17 m
```

Hai cách tính, hai người viết (URDF và công thức), cùng đáp số tới sai số làm tròn của máy tính. Từ đây trở đi, kẹp lệch chỗ thì không còn phải nghi mô hình.

**Bước 6. Để máy canh giùm.** Ngày mai bạn sửa một con số. Bốn test sau chạy trong một giây:

```bash
colcon test --packages-select my_arm_description && colcon test-result --verbose
```

| Test | Bắt được lỗi gì |
| --- | --- |
| một cây, gốc là `world` | gõ nhầm tên link, thừa một link mồ côi |
| đứng thẳng cao 0.4425 m | sửa một kích thước mà quên chỗ khác |
| quán tính có thể tồn tại: \(I_{xx}+I_{yy}\ge I_{zz}\) | số lấy từ CAD sai đơn vị, [bài 19.9](cad-sang-urdf.md) |
| khớp nào có controller cũng có giới hạn | đổi tên khớp ở URDF mà quên file YAML |

## 20.1.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Tay trong RViz gập thành một cục | Đo kích thước theo vỏ chứ không giữa hai trục | Tháo hẳn servo ra, đo từ tâm ốc tới tâm ốc |
| Hai đốt rời nhau khi quay khớp | Khung đặt ở giữa đốt chứ không ở trục quay | Khung của link **phải** nằm trên trục của khớp sinh ra nó; muốn dời hình thì sửa `origin` của `visual` |
| Đứng yên mà MoveIt báo tự va chạm | Hai hộp chạm nhau đúng mặt | Bớt 1 đến 2 mm mỗi hộp |
| `joint_state_publisher_gui` không có thanh cho ngón phải | Đúng như vậy: ngón phải là `mimic` | Không phải lỗi |
| Đầu kẹp đúng hướng nhưng lệch một đoạn không đổi | `tool0` đặt sai: ở lòng bàn tay chứ không ở giữa hai đầu ngón | Sửa `tool_l`, đừng cộng trừ trong code |
| Khớp 4 quay mà chẳng thấy gì đổi | Khớp 5 đang ở 0, bàn tay thẳng hàng với cẳng tay | Đặt khớp 5 khác 0 rồi thử lại. Đây chính là điểm kỳ dị của [bài 19.3](ky-di.md) |

## 20.1.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Khớp 1 bằng 90°, các khớp khác ở tư thế sẵn sàng. Đầu kẹp ở đâu?</summary>

Khớp 1 xoay cả tay quanh \(z\), nên \((0.158, 0, 0.142)\) thành \((0, 0.158, 0.142)\). Nhưng để ý: giới hạn trên của khớp 1 là 1.518 rad, tức 87°. Tay này **không** quay được tới 90°.
</details>

<details markdown="1">
<summary>2. Vì sao cao độ 0.0925 m, chứ không phải 0, là gốc để tính tầm với?</summary>

Vì mọi khớp gập đều bắt đầu từ vai. Tầm với xa nhất là một hình cầu bán kính \(0.120+0.130+0.100=0.350\) m có **tâm ở vai**. Trên mặt bàn, bán kính còn lại chỉ là \(\sqrt{0.350^2-0.0925^2}=0.338\) m, và nhỏ hơn nhiều nếu kẹp phải chúc thẳng xuống.
</details>

<details markdown="1">
<summary>3. Bài tập: tay bạn dài hơn, <code>upper_l</code> 0.150 m. Phải sửa bao nhiêu chỗ?</summary>

Trong URDF: một chỗ. Test "đứng thẳng cao 0.4425" sẽ đỏ, và **đúng là nó phải đỏ**: bạn sửa số mong đợi thành 0.4725 một cách có ý thức. Còn file `arm.hpp` ở [bài 20.5](moveit-gap-dat.md) có hằng số `kUpper` riêng, quên nó là kẹp lệch 3 cm. Bài đó cũng nói cách để test bắt được chuyện này.
</details>
