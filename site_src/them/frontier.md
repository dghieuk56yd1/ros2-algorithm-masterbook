# Làm thêm: để xe tự vẽ bản đồ căn hộ

Thuật toán ở trên chạy trên lưới tưởng tượng. Giờ cho nó cầm lái chiếc xe trong Gazebo, với SLAM Toolbox vẽ và Nav2 lái. Bạn không chạm vào bàn phím.

```mermaid
flowchart LR
    S["slam_toolbox"] -->|"/map"| E["explore<br/>chọn biên giới"]
    S -->|"map → odom"| N["Nav2"]
    E -->|"NavigateToPose"| N
    N -->|"/cmd_vel"| X["xe"]
    X -->|"/scan, /odom"| S
```

**Phần toán** nằm riêng trong `grid.py`, không biết gì về ROS. Tìm biên giới và gom nhóm:

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/grid.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/grid.py:frontiers"
```

Biên giới nằm sát vùng chưa biết, thường sát tường, nên tâm xe không đứng được đúng ở đó. Phải tìm chỗ đứng **gần nhất mà xe lọt và tới được**:

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/grid.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/grid.py:view"
```

`dist` là wavefront của [[wavefront]], loang từ chỗ xe đứng. Nó làm hai việc cùng lúc: cho biết đường đi thật dài bao nhiêu, và loại những chỗ không tới được (`dist < 0`).

**Phần quyết định:**

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/explore.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/explore.py:choose"
```

Ba chi tiết mà lưới tưởng tượng không dạy:

- Xe đang đứng sát tường thì ô dưới chân nó bị coi là "không lọt", và mọi nơi đều "không tới được". Dòng `ok[...] |= ...` mở lại vài ô quanh xe.
- `bad` là danh sách đen: đích mà Nav2 không tới được thì không chọn lại.
- Đích cách xe dưới 0.25 m thì bỏ, vì xe đứng đây rồi mà biên giới vẫn còn thì tới gần thêm cũng vậy.

**Vòng chính** không chờ xe tới tận nơi. Cứ 2 giây nó nhìn lại bản đồ; thấy được chỗ cần thấy rồi thì hủy và đi chỗ khác:

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/explore.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/explore.py:main"
```

**Chạy:**

```bash
ros2 launch my_robot_bringup all.launch.py mode:=explore
```

```text
trip 1: 8.5 m2 free after 0.4 m and 5 s
trip 6: 21.4 m2 free after 4.9 m and 28 s
trip 12: 30.1 m2 free after 11.0 m and 58 s
trip 16: 37.5 m2 free after 16.8 m and 83 s
trip 18: 37.8 m2 free after 29.6 m and 131 s
no frontier left, 0 given up; going home
```

Căn hộ 8 × 6 m, ba phòng, **131 giây**, 29.6 m, không ai lái.

![Bản đồ do xe tự vẽ](../images/map-explored.png)

So từng ô tường với file thế giới như ở [[slam-thuc-hanh]]: lệch trung vị 2.5 cm, 95 % dưới 4.5 cm, không ô nào quá 10 cm. Lái tay một vòng có tính toán cho 3.5 cm ở mức 95 %; máy tự lái kém hơn một chút, vì nó chỉ thích chỗ mới và ít đi lại chỗ cũ.

**Nhìn kỹ hai dòng cuối.** Từ chuyến 16 tới 18, xe đi thêm 12.8 m, tức 43 % quãng đường, để thấy thêm 0.3 m². Đó chính là cái giá của "vét cho hết" trong bảng ở trên.

??? question "Bài tập 1. Pin còn ít. Sửa để xe dừng khi việc tìm thêm không còn đáng công."
    Giữ diện tích và quãng đường của chuyến trước. Dừng khi \(\Delta\text{diện tích}/\Delta\text{quãng đường}\) dưới một ngưỡng hai chuyến liên tiếp. Với số ở trên, ngưỡng 0.3 m² trên mỗi mét cho xe dừng sau chuyến 18, nhưng nếu tính **trước** khi đi (kích thước biên giới chia quãng đường tới nó) thì bỏ được cả 12.8 m cuối.

??? question "Bài tập 2. Đổi quy tắc “gần nhất” thành “cân cả hai” của bài, rồi so."
    `viewpoints` đang trả về `(số bước, ô)`. Thêm kích thước nhóm, và sắp theo `bước - λ·len(group)`. Chạy mỗi quy tắc ba lần: một lần thì chưa nói lên điều gì, vì Nav2 và SLAM không cho kết quả giống hệt nhau giữa hai lần chạy.

??? question "Bài tập 3. Vì sao `goToPose` có thể bị từ chối ngay lúc đầu, và chương trình xử lý thế nào?"
    `bt_navigator` chưa `active` thì từ chối mọi đích. Chương trình không coi đó là "biên giới hỏng" mà chờ 1 giây rồi chọn lại. Nhầm hai loại lỗi này thì chỉ trong vài giây, mọi biên giới nằm hết trong danh sách đen và xe tuyên bố đã khám phá xong.
