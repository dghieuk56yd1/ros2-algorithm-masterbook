# 6.5. Gazebo: thả xe vào một căn hộ

## 6.5.1. Tại sao cần {#tai-sao-can}

Muốn học Nav2 thì cần một robot có LiDAR chạy trong nhà. Không phải ai cũng có, và có rồi thì mỗi lần thử hỏng là một lần nhặt xe dưới gầm tủ. Trong mô phỏng, thử hỏng một trăm lần mất một buổi chiều.

Bài này dựng một căn hộ 8 × 6 m có ba phòng, thả xe vào, và cho ROS 2 nói chuyện với nó. Từ [bài 14.9](slam-thuc-hanh.md) trở đi mọi thí nghiệm đều diễn ra ở đây.

![Căn hộ ba phòng nhìn từ trên cao](../images/sim-apartment.jpg)

## 6.5.2. Hình dung {#hinh-dung}

Có hai thế giới tách rời nhau. Gazebo có hệ thống topic **riêng**, không phải ROS. Ở giữa là một người phiên dịch tên `ros_gz_bridge`, chỉ dịch đúng những topic bạn liệt kê.

```mermaid
flowchart LR
    subgraph GZ["Gazebo Fortress"]
        W["apartment.sdf<br/>tường, sàn, ánh sáng"]
        P["physics, 500 bước/giây"]
        S["cảm biến"]
        D["DiffDrive"]
    end
    subgraph ROS["ROS 2"]
        N["code của bạn, Nav2"]
    end
    S -->|"scan, imu"| B["ros_gz_bridge"]
    P -->|"clock"| B
    D -->|"odom, tf"| B
    B --> N
    N -->|"cmd_vel"| B
    B --> D
```

**Hai thứ hay bị lẫn:** *Gazebo Classic* (lệnh `gazebo`, bản 11) đã hết hỗ trợ từ tháng 1/2025. *Gazebo* mới (lệnh `ign gazebo` ở bản Fortress, `gz sim` từ bản Garden) là thứ dùng ở đây. Hướng dẫn trên mạng trộn cả hai; thấy `libgazebo_ros_...so` là đang đọc hướng dẫn cũ.

| ROS 2 | Bản Gazebo đi kèm | Hỗ trợ tới |
| --- | --- | --- |
| Humble | Fortress | 5/2027 |
| Jazzy | Harmonic | 5/2029 |

Các ngày trên theo [bảng phát hành của Gazebo](https://gazebosim.org/docs/all/releases), xem ngày 26/12/2026.

## 6.5.3. Giải phẫu {#giai-phau}

**File thế giới (SDF).** Phần đầu là các **hệ thống**. Gazebo mới không tự bật gì cả: không khai `Physics` thì vật lơ lửng, không khai `Sensors` thì LiDAR câm.

```xml title="docs/scripts/my_robot_ws/src/my_robot_bringup/worlds/apartment.sdf"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/worlds/apartment.sdf:systems"
```

`max_step_size` 0.002 s nghĩa là 500 bước tính cho mỗi giây. Nhỏ hơn thì chính xác hơn và nặng máy hơn.

**Một vật** là một `model`. `static` là true thì nó không bao giờ rơi hay bị đẩy, và máy khỏi tính:

```xml title="docs/scripts/my_robot_ws/src/my_robot_bringup/worlds/apartment.sdf"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/worlds/apartment.sdf:floor"
```

Tường và đồ đạc là các khối hộp cùng kiểu, cao 0.6 m: đủ cao cho LiDAR ở 0.1475 m thấy. Thấp hơn độ cao LiDAR thì robot không thấy và sẽ đâm vào, y như ngoài đời với một cái bậc cửa.

**Ai quay bánh xe?** Plugin `DiffDrive` nhận `cmd_vel`, quay hai khớp bánh, tự tính odometry:

```xml title="docs/scripts/my_robot_ws/src/my_robot_description/urdf/gazebo.xacro"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_description/urdf/gazebo.xacro:plugin"
```

Đây là cách nhanh nhất để có một chiếc xe chạy được. Cách giống xe thật hơn, dùng `ros2_control`, ở [bài 8.8](ros2-control-xe.md).

**Người phiên dịch.** Mỗi dòng một topic, và `direction` nói ai nói cho ai nghe:

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/config/bridge.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/config/bridge.yaml:bridge"
```

**Ba bước để có xe trong thế giới:** bật Gazebo với file thế giới, phát URDF lên `/robot_description`, rồi `create` đọc topic đó và thả xe vào:

```python title="docs/scripts/my_robot_ws/src/my_robot_bringup/launch/sim.launch.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/launch/sim.launch.py:steps"
```

`-r` nghĩa là chạy ngay. Quên `-r` thì thế giới đứng hình, đồng hồ không chạy, và mọi node chờ mãi.

**Đồng hồ.** Mô phỏng có giờ riêng, bắt đầu từ 0, phát trên `/clock`. Mọi node phải dùng giờ đó:

```python
SetParameter("use_sim_time", True)
```

Đặt một dòng này trong launch file thì áp dụng cho **tất cả** node bật sau nó. Một node bị sót sẽ thấy dữ liệu cũ hàng chục năm.

## 6.5.4. Làm từng bước {#vi-du-so}

**Bước 1. Cài và chạy:**

```bash
sudo apt install ros-humble-ros-gz ros-humble-ign-ros2-control
cd ~/my_robot_ws && rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
ros2 launch my_robot_bringup sim.launch.py
```

Chờ dòng `OK creation of entity`. Máy yếu thì thêm `gui:=false`: mất cửa sổ, vật lý và cảm biến vẫn chạy.

**Bước 2. Nhìn từ hai phía của người phiên dịch.** `ign topic -l` liệt kê topic bên Gazebo, `ros2 topic list` liệt kê bên ROS. Topic có ở bên trái mà thiếu ở bên phải thì chưa ai dịch nó:

```text
$ ign topic -l            $ ros2 topic list
/clock                    /clock
/cmd_vel                  /cmd_vel
/imu                      /imu
/joint_states             /joint_states
/odom                     /odom
/scan                     /scan
/scan/points              (không dịch)
/tf                       /tf
/world/apartment/stats    (không dịch)
```

**Bước 3. Đo tần số thật,** đừng tin con số trong file:

| Topic | Ghi trong file | Đo được |
| --- | --- | --- |
| `/scan` | 10 Hz | 9.7–9.8 Hz |
| `/odom` | 50 Hz | 49 Hz |
| `/imu` | 100 Hz | 98 Hz |
| `/clock` | 500 Hz | 490 Hz |

Tất cả cùng thấp hơn 2 % vì mô phỏng chạy chậm hơn giờ thật một chút. Nếu bạn thấy thấp hơn **30 %** thì máy đuối: tắt cửa sổ, giảm số tia.

**Bước 4. Lái bằng bàn phím:**

```bash
sudo apt install ros-humble-teleop-twist-keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**Bước 5. Kiểm tra xe đi đúng bao xa.** Cho xe quay 1 rad/s trong đúng \(2\pi\) s, tức một vòng, rồi so ba con số. Đây là thí nghiệm đáng làm nhất bài, vì lần đầu dựng chiếc xe này nó cho kết quả sai:

| Hình va chạm của bánh | Odometry báo | Xe quay thật | Sai |
| --- | --- | --- | --- |
| hình trụ, đúng như hình vẽ | 6.200 rad | **6.995 rad** | +12.8 % |
| hình cầu cùng bán kính | bằng xe quay thật | bằng odometry | dưới 0.001 rad |

Vì sao? Mép hình trụ chạm sàn ở **cạnh trong**, không phải ở giữa bánh. Khoảng cách hai điểm chạm chỉ còn \(0.223-0.026=0.197\) m thay vì 0.223 m. Xe có trục hẹp hơn thì quay nhanh hơn: \(\frac{0.223}{0.197}=1.13\), khớp với 12.8 % đo được. Hình cầu chỉ chạm sàn ở một điểm, ngay giữa bánh. Vì vậy trong [Xacro của sách](xacro.md), bánh **vẽ** là hình trụ còn **va chạm** là hình cầu.

Xe thật cũng có hiện tượng này: lốp rộng thì điểm tì nằm đâu đó trong bề rộng lốp. Đó là lý do phải [hiệu chỉnh khoảng cách bánh](hieu-chinh-banh.md) thay vì tin thước kẹp.

**Bước 6. Sửa thế giới.** Chép `apartment.sdf` thành `home.sdf`, thêm một thùng 0.4 m giữa phòng khách, chạy với `world:=/đường/dẫn/home.sdf`.

## 6.5.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Thế giới đứng im, `/clock` không chạy | Quên `-r`, hoặc đang bấm nút tạm dừng | Thêm `-r`, bấm ▶ góc trái dưới |
| Xe rơi xuyên sàn | Sàn hoặc bánh thiếu `collision` | Thêm, xem [bài 6.2](urdf-viet-tay.md) |
| Có `/scan` bên Gazebo, bên ROS không có | Thiếu dòng trong `bridge.yaml`, hoặc sai tên kiểu | `ign topic -i -t /scan` cho biết tên kiểu đúng |
| Gazebo chết ngay khi có LiDAR, log nói về `OGRE`, `EGL` | Không có driver đồ họa. LiDAR loại `gpu_lidar` cần nó kể cả khi không mở cửa sổ | Cài driver; máy ảo hoặc máy chủ: `LIBGL_ALWAYS_SOFTWARE=1` |
| Xe **chạy mãi** dù đã ngừng gửi lệnh | `DiffDrive` của Fortress giữ lệnh cuối cùng, không có hạn chờ | Gửi vận tốc 0 trước khi thoát. Xe thật phải có watchdog, [bài 28.5](an-toan-nhieu-lop.md) |
| Quay trong mô phỏng sai chục phần trăm so với odometry | Bánh va chạm bằng hình trụ | Dùng hình cầu, xem Bước 5 |
| Hai lần chạy chồng nhau, xe nhân đôi | Gazebo lần trước chưa tắt hẳn | `pkill -f "ign gazebo"` rồi chạy lại |

## 6.5.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Vì sao phải có <code>collision</code> riêng, không dùng luôn <code>visual</code>?</summary>

Hình đẹp có hàng chục nghìn tam giác; tính va chạm với chúng 500 lần một giây thì máy không kham nổi. Và như Bước 5 cho thấy, hình **đúng về mắt** có thể **sai về vật lý**.
</details>

<details markdown="1">
<summary>2. Node của bạn báo "scan cũ 1 798 369 000 giây". Chuyện gì đã xảy ra?</summary>

Node dùng giờ máy tính, còn scan mang giờ mô phỏng (vài chục giây). Hiệu của chúng là số giây từ 1970. Thiếu `use_sim_time`.
</details>

<details markdown="1">
<summary>3. Bài tập: vẽ căn phòng của chính bạn thành <code>room.sdf</code>, đúng kích thước đo bằng thước dây.</summary>

Bắt đầu từ bốn bức tường: chép khối `south`, sửa `<pose>` (tâm khối hộp) và `<size>`. Tâm tường nam của phòng rộng \(W\), dài \(H\) là \((0,-\frac H2,0.3)\). Thêm giường, tủ, bàn. Bạn sẽ dùng phòng này để so với bản đồ SLAM của phòng thật ở [bài 14.9](slam-thuc-hanh.md).
</details>
