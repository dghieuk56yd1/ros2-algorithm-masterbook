# 14.9. Thực hành: vẽ bản đồ căn hộ với SLAM Toolbox

## 14.9.1. Tại sao cần {#tai-sao-can}

Bốn bài vừa rồi giải thích SLAM hoạt động thế nào. Bài này bạn **dùng** nó: bật lên, lái xe một vòng, lưu ra một file bản đồ. File đó là đầu vào của toàn bộ phần Nav2 phía sau.

Cuối bài bạn cũng biết nhìn một bản đồ và nói được nó tốt hay xấu, thay vì chỉ "trông có vẻ ổn".

## 14.9.2. Hình dung {#hinh-dung}

Giống vẽ sơ đồ một ngôi nhà lạ khi cầm đèn pin đi trong bóng tối. Mỗi bước, bạn chiếu đèn (quét laser), so với phần đã vẽ để biết mình đang đứng đâu, rồi vẽ thêm phần mới. Khi vòng về chỗ cũ, bạn nhận ra nó và kéo cả sơ đồ cho khớp lại.

```mermaid
flowchart LR
    S["/scan"] --> T["slam_toolbox"]
    O["odom → base_footprint<br/>TF từ bánh xe"] --> T
    L["base_footprint → laser_frame<br/>TF từ URDF"] --> T
    T --> M["/map"]
    T --> C["map → odom<br/>phần sửa sai của odometry"]
    M --> V["map_saver_cli"] --> F["apartment.pgm<br/>apartment.yaml"]
```

Nhìn ba mũi tên vào: thiếu bất kỳ cái nào, SLAM Toolbox im lặng chờ và không vẽ gì cả.

## 14.9.3. Giải phẫu {#giai-phau}

**Tên khung và topic.** Sai một chữ ở đây là nguyên nhân số một của "không có bản đồ":

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/config/slam.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/config/slam.yaml:frames"
```

**Bản đồ:**

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/config/slam.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/config/slam.yaml:map"
```

`max_laser_range` phải bằng tầm **tin được** của LiDAR, không phải con số trên hộp. Đặt quá lớn thì các tia yếu ở xa bôi bẩn bản đồ.

**Khi nào thêm một nút vào đồ thị** ([bài 14.4](do-thi-tu-the.md)):

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/config/slam.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/config/slam.yaml:nodes"
```

Mỗi 0.25 m hoặc 0.25 rad (14°) có một nút mới. Nhỏ hơn thì chính xác hơn nhưng đồ thị nặng dần. Phòng nhỏ, xe chậm: 0.2 tới 0.3 là hợp. Kho lớn: 0.5.

**Đóng vòng** ([bài 14.5](dong-vong.md)):

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/config/slam.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/config/slam.yaml:loop"
```

| Muốn | Chỉnh |
| --- | --- |
| Bớt đóng vòng **sai** (hai hành lang giống nhau bị chập làm một) | tăng `loop_match_minimum_response_fine` lên 0.55; giảm `loop_search_maximum_distance` |
| Bớt **bỏ sót** đóng vòng (tường hai nét) | tăng `loop_search_maximum_distance`; giảm `loop_match_minimum_response_fine` |

Hai dòng kéo về hai phía ngược nhau. Đóng vòng sai phá hỏng cả bản đồ, còn bỏ sót chỉ làm nó hơi lệch. Phân vân thì nghiêng về phía khó tính.

**Hai kiểu chạy.** `async_slam_toolbox_node` bỏ qua vòng quét khi máy không kịp: dùng khi vẽ trực tiếp trên robot. `sync_slam_toolbox_node` không bỏ vòng nào: dùng khi vẽ lại từ bag, không cần chạy kịp giờ thật.

## 14.9.4. Làm từng bước {#vi-du-so}

**Bước 1. Kiểm tra ba mũi tên vào,** trước khi bật SLAM:

```bash
ros2 launch my_robot_bringup sim.launch.py                 # terminal 1
ros2 topic hz /scan                                        # khoảng 10 Hz
ros2 run tf2_ros tf2_echo odom laser_frame                 # phải in ra số, không phải lỗi
```

**Bước 2. Bật SLAM và RViz:**

```bash
ros2 launch my_robot_bringup slam.launch.py                # terminal 2
rviz2 -d $(ros2 pkg prefix my_robot_bringup)/share/my_robot_bringup/rviz/nav.rviz \
  --ros-args -p use_sim_time:=true                         # terminal 3
```

**Bước 3. Lái xe.** Bằng bàn phím, hoặc cho chương trình lái hộ để hai lần chạy giống hệt nhau:

```bash
ros2 run my_robot_apps tour                                # terminal 4
```

Phần lái của `tour` chỉ có vài dòng, và bạn đã đủ sức đọc nó: quay về phía đích trước, chỉ chạy nhanh khi đã nhìn thẳng tới đích.

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/tour.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/tour.py:steer"
```

Cả vòng mất khoảng 2 phút 20 giây. Trong lúc chờ, nhìn RViz: bản đồ cập nhật mỗi 2 s, và ngay lúc xe về chỗ cũ bạn sẽ thấy cả hình **giật nhẹ một cái**. Đó là lúc đóng vòng.

**Năm quy tắc lái khi vẽ bản đồ:**

1. Chậm: dưới 0.3 m/s, và **quay chậm hơn nữa**. Méo do quay là thủ phạm chính ([bài 9.4](khu-meo.md)).
2. Đi vòng khép kín, không đi đường cụt rồi quay về.
3. Qua cửa thì đi chậm và đi thẳng, để hai phòng cùng nằm trong tầm nhìn.
4. Đi lại chỗ cũ ít nhất một lần, cùng hướng với lần đầu.
5. Không có người đi lại trước LiDAR.

**Bước 4. Lưu** khi SLAM vẫn đang chạy:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/apartment
```

```text
[map_saver]: Saving map from 'map' topic to '/home/you/maps/apartment' file
[WARN] [map_saver]: Occupied threshold unspecified. Setting it to default value: 0.650000
[WARN] [map_io]: Image format unspecified. Setting it to: pgm
[map_io]: Received a 160 X 120 map @ 0.05 m/pix
[map_io]: Map saved
```

Hai cảnh báo là bình thường. \(160\times0.05=8.0\) m, \(120\times0.05=6.0\) m: đúng kích thước căn hộ. Nhân hai số này là **phép kiểm tra đầu tiên** cho mọi bản đồ.

**Bước 5. Đọc hai file vừa lưu.** `apartment.yaml`:

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/maps/apartment.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/maps/apartment.yaml"
```

`origin` là tọa độ (m) của **góc trái dưới** bức ảnh trong khung `map`. Gốc \((0,0)\) của `map` là chỗ xe đứng khi bật SLAM. Ở đây xe đứng cách tường trái khoảng 1.49 m, cách tường dưới 1.5 m: khớp với chỗ thả xe \((-2.5,-1.5)\) trong căn hộ 8 × 6 m có tâm ở \((0,0)\).

![Bản đồ căn hộ do SLAM Toolbox vẽ](../images/map-apartment.png)

Đen là có vật, trắng là trống, xám là chưa biết. Ruột cái tủ màu xám là **đúng**: tia laser không xuyên qua được.

**Bước 6. Chấm điểm bản đồ.** Vì đây là mô phỏng nên có đáp án. So từng ô đen với mép vật thật gần nhất:

| | Nhiễu LiDAR 1 cm | Nhiễu LiDAR 5 cm |
| --- | --- | --- |
| Kích thước | 160 × 120 | 166 × 125 |
| Số ô đen | 1200 | 2877 |
| Sai số trung vị | 2.5 cm | 2.5 cm |
| 95 % số ô sai dưới | 3.5 cm | 9.5 cm |
| Ô sai quá 10 cm | 0 | 115 |

![Trái: nhiễu 1 cm. Phải: nhiễu 5 cm](../images/map-noise.png)

Với nhiễu 1 cm, sai số bằng đúng nửa ô lưới: tốt tới giới hạn của độ phân giải 5 cm. Với nhiễu 5 cm, tường **dày lên gấp đôi** nhưng không cong, không lệch: trung bình nhiều tia vẫn đúng chỗ. Tường dày làm cửa hẹp lại, và đó là lý do Nav2 đôi khi bảo "không có đường" dù cửa đủ rộng.

Với phòng thật, không có đáp án. Hãy đo bằng thước dây ba khoảng cách dài nhất trong phòng rồi so với bản đồ.

**Bước 7. Bản đồ để vẽ tiếp hôm sau.** File `.pgm` là ảnh chết, không vẽ tiếp được. Muốn vẽ tiếp thì lưu cả đồ thị:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/you/maps/apartment'}"
```

Lần sau đặt `map_file_name` trỏ tới file đó trong `slam.yaml`.

## 14.9.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Không có `/map`, log im lặng | Thiếu `odom → base_footprint`, hoặc sai tên khung | Bước 1 |
| `Message Filter dropping message: frame 'laser_frame' ... queue is full` | Giờ của scan và TF lệch nhau, thường do `use_sim_time` | Bật ở **mọi** node, hoặc sửa đồng bộ giờ ([bài 9.3](moc-thoi-gian.md)) |
| Bản đồ xoay theo mỗi lần xe quay | LiDAR lắp ngược, góc ngược chiều, hoặc odometry quay sai | Làm lại phép đo bốn tia ở [bài 6.6](gazebo-cam-bien.md), rồi thử quay một vòng tại chỗ |
| Tường hai nét, cách nhau 10–30 cm | Bỏ sót đóng vòng | Đi lại chỗ đầu; xem bảng chỉnh ở trên |
| Đang đẹp bỗng gập đôi | Đóng vòng sai | Tăng `loop_match_minimum_response_fine`, vẽ lại |
| `Failed to spin map subscription` khi lưu | `/map` phát 2 s một lần, mà lệnh lưu chỉ chờ 2 s | Thêm `--ros-args -p save_map_timeout:=20.0`. Sách cũng gặp lỗi này khi chạy thử |
| Lưu xong bản đồ trống trơn | Đã tắt SLAM trước khi lưu | Lưu khi nó vẫn chạy |
| Hành lang dài bị ngắn lại | Tường trơn, mọi vòng quét giống nhau, không có gì để bám | Thêm vài thùng giấy dọc hành lang khi vẽ |

## 14.9.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. SLAM Toolbox phát <code>map → odom</code>. Vì sao không phát thẳng <code>map → base_footprint</code>?</summary>

`base_footprint` đã có cha là `odom`, mà mỗi khung chỉ có một cha. Và chia đôi như vậy thì `odom → base_footprint` luôn mượt, còn mọi cú nhảy khi sửa sai dồn hết vào `map → odom`.
</details>

<details markdown="1">
<summary>2. Bản đồ lưu ra 212 × 160 ô, độ phân giải 0.05. Phòng bạn đo được 10.0 × 8.0 m. Có gì sai?</summary>

\(212\times0.05=10.6\) m, \(160\times0.05=8.0\) m. Chiều dài dư 0.6 m, tức 6 %. Có thể là tia lọt qua cửa kính (xem phần dư nằm ở đâu), hoặc \(r\) sai 6 % khi SLAM phải dựa vào odometry dọc hành lang trơn.
</details>

<details markdown="1">
<summary>3. Bài tập: cố ý làm hỏng. Đổi <code>wheel_separation</code> trong plugin thành 0.18 rồi vẽ lại.</summary>

Odometry báo góc quay lớn hơn thật khoảng \(\frac{0.223}{0.18}-1=24\) %. SLAM Toolbox khớp vòng quét nên vẫn sửa được ở phòng nhiều đồ đạc, nhưng tường sẽ rung và có lúc hai nét. Đọc `ros2 run tf2_ros tf2_echo map odom`: góc trong đó tăng dần sau mỗi lần quay, chính là lượng mà SLAM đang phải sửa hộ.
</details>
