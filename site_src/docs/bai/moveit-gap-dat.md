# 20.5. Gắp và đặt một vật bằng C++

## 20.5.1. Tại sao cần {#tai-sao-can}

Từ đây tay máy làm **việc**: gắp khối vuông 3 cm bên trái, vòng qua một bức tường, đặt xuống bên phải, rồi quay về. Chạy đi chạy lại nhiều vòng, không cần người đứng cạnh.

Đây cũng là chỗ bài hướng dẫn trên mạng hay dừng sớm: chạy được một lần thì quay video. Bài này đi tiếp những phần khó chịu: một nhịp hạ xuống không nghe lời giới hạn tốc độ, một chương trình báo "xong" mà vật vẫn nằm im, và bộ tìm đường cứ vài lần lại hỏng một lần.

## 20.5.2. Hình dung {#hinh-dung}

Bạn gắp quân cờ thế nào? Đưa tay tới **phía trên** quân cờ, hạ **thẳng** xuống, khép ngón, nhấc **thẳng** lên, rồi muốn vung tay kiểu gì sang ô kia cũng được. Không ai quét tay ngang mặt bàn cờ để tới quân cờ.

Robot cũng vậy. Có hai kiểu đi khác hẳn nhau:

```mermaid
flowchart TB
    R["ready"] ==>|"tự do"| A["trên vật 5 cm"]
    A -->|"thẳng xuống"| P["GẮN vật vào tay, rồi khép ngón"]
    P -->|"thẳng lên"| B["trên vật 5 cm"]
    B ==>|"tự do, vòng qua tường"| C["trên chỗ đặt 5 cm"]
    C -->|"thẳng xuống"| D["mở ngón, GỠ vật"]
    D -->|"thẳng lên"| E["trên chỗ đặt 5 cm"]
    E ==>|"tự do"| F["ready"]
```

| | Đi tự do (mũi tên đậm) | Đi thẳng |
| --- | --- | --- |
| Ai tính | bộ tìm đường OMPL | `computeCartesianPath` |
| Đường đi | bất kỳ, miễn không chạm | đầu kẹp vạch một **đường thẳng** |
| Mỗi lần chạy | một kiểu khác | giống hệt nhau |
| Dùng khi | ở xa mọi thứ | ở gần vật |

## 20.5.3. Giải phẫu {#giai-phau}

**Điểm đến: công thức.** Kẹp chúc thẳng xuống tại \((x,y,z)\) thì năm góc là gì? Đây là [bài 19.4](ik-giai-tich.md) áp dụng vào tay này, mười mấy dòng, không dính ROS nên test được một mình:

```cpp title="docs/scripts/my_robot_ws/src/my_arm_tasks/include/my_arm_tasks/arm.hpp"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_tasks/include/my_arm_tasks/arm.hpp:reach"
```

Hàm trả về `std::optional`: hoặc có đủ năm góc nằm trong giới hạn, hoặc **không có gì**. Không có chuyện trả về "góc gần đúng nhất".

**Kể cho MoveIt nghe về thế giới.** Bàn, tường và vật:

```cpp title="docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp:world"
```

Mặt bàn đặt thấp hơn đáy đế 2 mm. Đặt đúng 0 thì đế "chạm bàn" ngay từ đầu, và mọi kế hoạch bị từ chối với lý do tư thế xuất phát đang va chạm.

**Đi tự do, lên phía trên vật:**

```cpp title="docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp:above"
```

**Đi thẳng:**

```cpp title="docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp:straight"
```

`computeCartesianPath` chia đoạn thẳng thành từng khúc 5 mm, giải động học nghịch cho từng khúc, và trả về **phần trăm** đi được. Nó đi được 60 % rồi gặp giới hạn khớp thì trả về 0.6 **mà không báo lỗi**. Không kiểm tra con số này là tay dừng lơ lửng giữa chừng, và bước sau khép ngón vào không khí.

Vì sao ở đây động học nghịch lại chạy được, dù [bài 20.4](moveit-cau-hinh.md) vừa đo thấy nó hỏng? Vì ta bắt đầu từ một hướng tay **làm được** (chúc thẳng xuống) và giữ nguyên hướng đó. Dọc cả đường, sáu con số luôn hợp nhau.

**Cả trình tự** đọc như câu văn ở đầu bài:

```cpp title="docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp:sequence"
```

`attachObject` không làm khối vuông dính vào tay. Nó báo cho MoveIt biết: từ giờ khối vuông **là một phần của tay**, tay đi đâu nó đi đó, và khi né tường phải né cho cả nó. Danh sách cuối là những link được phép chạm vào nó.

Để ý thứ tự: gắn **trước**, khép **sau**. Chưa gắn thì khối vuông còn là chướng ngại, và hai ngón không được phép ép vào nó. Thử bỏ dòng gắn rồi khép sâu hơn bề rộng vật 2 mm, MoveIt từ chối cả ba lần:

```text
Found a contact between 'cube' (type 'Object') and 'left_finger' (type 'Robot link')
gripper/gripper: Unable to sample any valid states for goal tree
```

**Hỏng thì hỏi lại, tối đa ba lần:**

```cpp title="docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp:go"
```

## 20.5.4. Làm từng bước {#vi-du-so}

**Bước 1. Xem trước vùng gắp được.** Trước khi đặt vật lung tung trên bàn, hỏi công thức xem kẹp chúc thẳng xuống với tới đâu. Khoảng cách \(r\) tính từ tâm đế:

| Độ cao đầu kẹp | \(r\) nhỏ nhất | \(r\) lớn nhất |
| --- | --- | --- |
| 1.5 cm (giữa khối vuông) | 17.8 cm | 24.1 cm |
| 3.5 cm | 17.4 cm | 24.2 cm |
| 6.5 cm (trên khối 5 cm) | 16.4 cm | 22.5 cm |
| 9.5 cm (trên khối 8 cm) | 14.7 cm | 19.2 cm |
| 11 cm | 13.5 cm | 15.4 cm |

Tay dài 35 cm mà vùng gắp thẳng đứng chỉ là một vành rộng **6 cm**. Và vành này **dịch vào trong** khi lên cao: ở \(r=20.6\) cm, kẹp xuống tới vật được nhưng không lên được 8 cm phía trên nó. Bản đầu tiên của chương trình này nhấc lên 8 cm và báo `out of reach`; nhấc 5 cm thì mọi chỗ đều được. Thủ phạm là cổ tay: khớp 5 dừng ở 90°.

**Bước 2. Chạy.**

```bash
colcon build --symlink-install --packages-up-to my_arm_tasks && source install/setup.bash
ros2 launch my_arm_moveit_config moveit.launch.py rviz:=true      # terminal 1
ros2 launch my_arm_tasks pick_place.launch.py rounds:=10          # terminal 2
```

```text
[pick_place]: round 1: done, the cube is at (0.100, -0.180), 0.0 mm off
[pick_place]: round 2: done, the cube is at (0.200, 0.050), 0.0 mm off
...
[pick_place]: round 10: done, the cube is at (0.200, 0.050), 0.0 mm off
[pick_place]: 10 of 10
```

![Bốn lúc: tay ở trên vật, vật được cầm, nhấc qua tường, đặt xuống](../images/arm-pick-place.jpg)

*Từ trái sang: hạ xuống, khép ngón (vật đổi sang màu tím vì đã được gắn vào tay), vòng qua tường, đặt xuống bên kia.*

"Lệch 0.0 mm" là số của **thế giới tưởng tượng**: servo giả tới đúng chỗ, và vật nằm đúng chỗ chương trình tin. Tay thật cỡ này lệch vài mm. Con số có nghĩa ở đây là 10 trên 10.

**Bước 3. Thỉnh thoảng có dòng `attempt 1 failed`.** Trong một lần chạy khác, nó hiện ra ở vòng 4 và vòng 6, rồi vòng đó vẫn xong. Mở terminal 1 ra đọc:

```text
Computed path is not valid. Invalid states at index locations: [ 13 ] out of 24.
Found a contact between 'wall' (type 'Object') and 'cube' (type 'Robot attached')
Motion plan was found but it seems to be invalid (possibly due to postprocessing). Not executing.
```

Bộ tìm đường đã tìm ra đường sạch. Bước làm mượt sau đó **cắt góc**, và khối vuông đang cầm quệt mép tường ở điểm thứ 13. MoveIt kiểm tra lại lần cuối, phát hiện, và không chạy. Hỏi lại lần nữa là được đường khác. Đây là lý do `go()` có vòng lặp ba lần. Ta không gặp may; ta tính trước chuyện xui.

**Bước 4. Bức tường có tác dụng thật không?** Đo đoạn chuyển ngang khi có và khi không có tường:

| | Tổng góc các khớp quay | Đầu kẹp đi | Cao nhất | Thời gian |
| --- | --- | --- | --- | --- |
| Không tường | 1.32 rad | 0.27 m | 6.5 cm | 1.8 s |
| Có tường cao 10 cm | 2.5 đến 2.6 rad | 0.31 đến 0.42 m | 12.6 đến 21.5 cm | 2.1 s |

Không tường thì tay quét ngang, không nhấc lên chút nào. Có tường thì nhấc hẳn lên, mỗi lần một kiểu.

**Bước 5. Lỗi 1: nhịp hạ xuống bỏ ngoài tai giới hạn tốc độ.** Chương trình đặt tốc độ 30 % bằng `setMaxVelocityScalingFactor(0.3)`. Ghi lại tốc độ thật của từng khớp:

| Đoạn | Tốc độ khớp lớn nhất | Đúng 30 % của 3.0 rad/s? |
| --- | --- | --- |
| Đi tự do | 0.90 rad/s | đúng |
| Hạ thẳng xuống vật | **1.57 rad/s** | **không** |
| Hạ thẳng, sau khi sửa và đặt 10 % | 0.30 rad/s | chậm hơn 5 lần, đúng ý |

Đoạn cần **chậm** nhất lại chạy nhanh nhất. Trên Humble, `computeCartesianPath` không hề nhìn tới hệ số tốc độ bạn đặt. Tay giả không kêu ca gì, nên lỗi này chỉ lộ ra khi kẹp thật nện xuống bàn. Cách sửa: tự gán lại thời gian trước khi chạy.

```cpp title="docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp:retime"
```

`TimeOptimalTrajectoryGeneration` là TOTG của [bài 15.5](gan-thoi-gian.md). Đoạn 5 cm giờ mất 1.4 s.

**Bước 6. Lỗi 2: báo "xong" mà vật nằm im.** Xóa dòng `attachObject` rồi chạy lại. Tay vẫn múa đủ mọi động tác, mọi lệnh đều `SUCCESS`. Khối vuông vẫn nằm ở chỗ cũ, cách đích **250.8 mm**.

Ngoài đời, kẹp trượt vật cho ra đúng bức tranh này. Vì vậy một vòng chỉ được tính là xong khi **nhìn vào vật**, không phải khi mọi chuyển động đều thành công:

```cpp title="docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_tasks/src/pick_place.cpp:main"
```

Trong mô phỏng, `robot.cube()` hỏi planning scene. Trên tay thật, thay nó bằng camera, hoặc bằng góc của ngón kẹp: khép tới 0 nghĩa là không có gì ở giữa.

Để ý dòng `std::thread spinner`. `MoveGroupInterface` ngồi chờ câu trả lời từ topic; không có ai chạy `spin` thì chẳng ai giao thư, và chương trình đứng im mãi mãi ngay ở lệnh đầu tiên cần tới trạng thái hiện tại của tay. Đây là chuyện executor ở [bài 4.4](executor.md).

## 20.5.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| `Failed to fetch current robot state` | Không có luồng nào đang `spin` | `std::thread` như trong `main()` |
| Chương trình chạy, nhưng báo không biết nhóm `arm` | Node của bạn không có `robot_description_semantic` | Launch phải đưa cùng bộ tham số cho **cả** `move_group` lẫn chương trình, như `pick_place.launch.py` |
| Mọi kế hoạch bị từ chối ngay từ đầu | Tay đang "chạm" bàn hoặc vật | Hạ mặt bàn 2 mm; bật *Scene Robot* trong RViz, link nào **đỏ** là link bị chạm |
| Khép ngón bị từ chối, `Unable to sample any valid states for goal tree` | Chưa gắn vật, nên ngón bị cấm ép vào nó | `attachObject` trước, khép sau |
| Sau khi thả, tay cứ né một chỗ trống | Quên `detachObject` | Gỡ **ngay cả khi** đặt hỏng; để ý trong `move()` dòng gỡ chạy ở cả hai trường hợp |
| Thỉnh thoảng đường đi vòng ra sau rất xa | Bộ tìm đường ngẫu nhiên | `setNumPlanningAttempts(4)` lấy đường ngắn nhất trong bốn lần; việc lặp lại nhiều thì lưu sẵn đường tốt |
| `only 60 % of the straight line is possible` | Đường thẳng đâm ra khỏi vùng gắp | Tra bảng ở bước 1; giảm độ cao nhấc |
| Chạy lần hai báo vật nằm sai chỗ | Vật của lần trước còn trong cảnh | `applyCollisionObjects` với cùng `id` ghi đè lên vật cũ; đừng đổi `id` |

## 20.5.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Vì sao không dùng bộ tìm đường tự do cho cả nhịp hạ xuống?</summary>

Vì nó chỉ hứa **không chạm**, không hứa thẳng. Nó có thể đưa kẹp vào từ bên hông, và hai ngón hất đổ vật trước khi tới nơi. Cách vật 5 cm thì đi kiểu gì cũng được; dưới 5 cm thì phải thẳng.
</details>

<details markdown="1">
<summary>2. Vật xoay chéo 45° so với hướng nhìn từ đế. Tay này gắp thẳng đứng được không?</summary>

Chỉ khi chấp nhận kẹp chéo góc vật. Chúc thẳng xuống thì trục khớp 1 và trục bàn tay song song nhau; khớp 1 đã bị dùng để chỉ về phía vật, còn khớp 4 thì xoay cả cẳng tay làm bàn tay hết thẳng đứng. Hướng xoay của kẹp vì thế **luôn** thẳng theo tia từ đế ra vật. Đó là lý do `furnish()` đặt khối vuông xoay đúng theo góc `atan2(y, x)`. Muốn tự do xoay kẹp thì cần khớp thứ sáu.
</details>

<details markdown="1">
<summary>3. <code>arm.hpp</code> chép lại chiều dài các đốt từ URDF. Làm sao để không bao giờ lệch nhau?</summary>

Cách nhẹ: thêm một test đọc URDF đã bung, cộng `origin` của các khớp và so với `kShoulder`, `kUpper`, `kFore`, `kTool`. Cách chắc: lúc khởi động, gọi `arm_.getRobotModel()`, đặt tay ở góc `reach()` tính ra, hỏi `getGlobalLinkTransform("tool0")` và **từ chối chạy** nếu lệch quá 0.1 mm. Cách thứ hai bắt được cả trường hợp ai đó thay kẹp mà quên báo.
</details>

<details markdown="1">
<summary>4. Bài tập: xếp chồng ba khối vuông.</summary>

`above()` và `straight()` đang giả định vật nằm trên bàn (`kCube / 2`). Thêm độ cao vào `Place`. Khi đặt khối thứ hai, khối thứ nhất phải **còn trong cảnh** với `id` khác, và nhịp hạ xuống phải dừng cách nó 1 mm, nếu không sẽ báo va chạm. Tra bảng ở bước 1 xem tầng thứ ba (tâm ở 7.5 cm, nhấc lên 12.5 cm) có với tới không, trước khi viết dòng code nào.
</details>
