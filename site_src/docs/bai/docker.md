# 28.6. Docker: cùng một môi trường ở mọi máy

## 28.6.1. Tại sao cần {#tai-sao-can}

"Máy tôi chạy được mà." Laptop của bạn có đúng 47 gói cài thêm trong ba tháng qua, và bạn nhớ được 12 gói. Sang máy trên xe, thiếu một gói. Sang máy của bạn cùng nhóm, thừa một phiên bản.

Docker đóng gói cả hệ điều hành thu nhỏ, thư viện và code thành một **ảnh**. Máy nào chạy ảnh đó cũng cho cùng kết quả. Nó cũng là cách dễ nhất để chạy Humble trên máy không phải Ubuntu 22.04, ví dụ Raspberry Pi 5.

## 28.6.2. Hình dung {#hinh-dung}

- **Dockerfile** là công thức. **Ảnh** (image) là hộp cơm đông lạnh nấu theo công thức. **Container** là một hộp đã hâm nóng, đang ăn.
- Hâm hai hộp cùng loại thì hai bữa ăn không ảnh hưởng nhau. Ăn xong vứt hộp đi: **mọi thứ ghi bên trong container mất theo**.

```mermaid
flowchart LR
    F["Dockerfile"] -->|"docker build"| I["ảnh my_robot:humble"]
    I -->|"docker run"| C1["container safety"]
    I -->|"docker run"| C2["container navigation"]
    V["thư mục maps/ trên máy thật"] -->|"volume"| C2
```

## 28.6.3. Giải phẫu {#giai-phau}

Dockerfile của sách có ba chặng. Chặng 1, cài thư viện mà code cần:

```dockerfile title="docs/scripts/my_robot_ws/docker/Dockerfile"
--8<-- "docs/scripts/my_robot_ws/docker/Dockerfile:deps"
```

`rosdep` đọc mọi `package.xml` và tự ra danh sách gói. Đó là lúc việc khai báo phụ thuộc đầy đủ được đền đáp. `--skip-keys` bỏ những gói chỉ dùng trên bàn làm việc: robot không cần Gazebo và RViz.

Chặng 2, build **và test**. Test hỏng thì không có ảnh:

```dockerfile title="docs/scripts/my_robot_ws/docker/Dockerfile"
--8<-- "docs/scripts/my_robot_ws/docker/Dockerfile:build"
```

Chặng 3, ảnh để chạy. Chỉ lấy `install/` từ chặng 2, bỏ lại mã nguồn và file trung gian:

```dockerfile title="docs/scripts/my_robot_ws/docker/Dockerfile"
--8<-- "docs/scripts/my_robot_ws/docker/Dockerfile:run"
```

`USER robot` để chương trình không chạy bằng quyền root; `dialout` là nhóm được mở cổng serial ([bài 1.4](usb-serial.md)).

File khởi động có một chữ quan trọng, `exec`:

```bash title="docs/scripts/my_robot_ws/docker/entrypoint.sh"
--8<-- "docs/scripts/my_robot_ws/docker/entrypoint.sh"
```

Không có `exec` thì `docker stop` gửi tín hiệu cho `bash`, còn các node không biết gì và bị giết cứng sau 10 s. Trên robot, đó là khác nhau giữa "dừng bánh rồi tắt" và "biến mất khi đang chạy".

**Chạy nhiều container cùng lúc** thì ghi ra file, khỏi nhớ lệnh:

```yaml title="docs/scripts/my_robot_ws/docker/compose.yaml"
--8<-- "docs/scripts/my_robot_ws/docker/compose.yaml"
```

| Dòng | Vì sao cần cho ROS 2 |
| --- | --- |
| `network_mode: host` | DDS tìm nhau bằng multicast; mạng riêng của Docker chặn multicast. Đổi lại, container thấy mọi cổng của máy |
| `ipc: host` | Fast DDS trao đổi trong cùng máy bằng bộ nhớ chia sẻ. Thiếu dòng này: thấy topic mà **không có dữ liệu** |
| `ROS_DOMAIN_ID` | giống nhau ở mọi container và ở laptop |
| `volumes` | bản đồ nằm ngoài ảnh, đổi bản đồ không phải build lại |
| `restart: unless-stopped` | thay cho `systemd` |

## 28.6.4. Làm từng bước {#vi-du-so}

**Bước 1. Cài Docker** theo [hướng dẫn chính thức](https://docs.docker.com/engine/install/ubuntu/), rồi thử ROS 2 ngay, chưa cần build gì:

```bash
docker run --rm -it --network host --ipc host ros:humble-ros-base ros2 topic list
```

**Bước 2. Build workspace của sách trong ảnh gốc.** Chưa cần Dockerfile: gắn thư mục code vào và làm như trên máy thật.

```bash
cd docs/scripts/my_robot_ws
docker run --rm -it -v $PWD/src:/ws/src:ro ros:humble-ros-base bash
# bên trong container:
cd /ws && source /opt/ros/humble/setup.bash
colcon build --packages-select my_robot_interfaces my_robot my_robot_apps my_robot_description
source install/setup.bash
colcon test --packages-select my_robot my_robot_apps && colcon test-result --verbose
```

```text
Summary: 44 tests, 0 errors, 0 failures, 0 skipped
```

Đây là kết quả thật, chạy trong ảnh `ros:humble-ros-base`, mất chưa tới nửa phút kể cả build. Bốn package này chỉ cần những gì ảnh gốc có sẵn.

**Bước 3. Build ảnh đầy đủ:**

```bash
docker build -f docker/Dockerfile -t my_robot:humble .
```

Lần đầu mất vài phút. Lần sau chỉ chạy lại từ dòng đầu tiên có thay đổi. Vì vậy `rosdep install` đứng **trước** `colcon build`: sửa code không phải tải lại thư viện.

!!! note "Mức kiểm chứng"
    Máy dùng để viết sách không ra được `packages.ros.org`, nên bước `rosdep install` trong Dockerfile chưa được chạy thật. Bước 2 ở trên thì đã chạy.

**Bước 4. Đưa ảnh sang xe.** Có kho ảnh thì `docker push` rồi `docker pull`. Không có mạng thì:

```bash
docker save my_robot:humble | gzip | ssh robot@192.168.1.20 'gunzip | docker load'
```

Laptop x86 mà xe là ARM (Pi, Jetson) thì phải build cho ARM: `docker buildx build --platform linux/arm64 ...`. Build giả lập kiểu này chậm gấp nhiều lần; build ngay trên xe thường nhanh hơn.

**Bước 5. Cho container dùng LiDAR và ESP32:**

```bash
docker run --rm -it --network host --ipc host \
  --device /dev/lidar --device /dev/esp32_base my_robot:humble \
  ros2 launch my_robot_bringup base.launch.py
```

**Bước 6. Có cần RViz trong container không?** Không. Để RViz trên laptop, cùng `ROS_DOMAIN_ID`. Đẩy cửa sổ đồ họa ra khỏi container làm được, nhưng tốn cả buổi chỉnh quyền X11 và driver, để đổi lấy thứ bạn đã có.

## 28.6.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Thấy topic, `echo` im lặng | Thiếu `--ipc host` giữa hai container, hoặc khác người dùng | Thêm, hoặc tắt bộ nhớ chia sẻ bằng profile UDP ([bài 4.3](dds-xml.md)) |
| Không thấy topic nào | Thiếu `--network host`. Docker Desktop trên Windows, Mac thì `host` là mạng của máy ảo bên trong | Trên Linux dùng Docker Engine |
| `permission denied` với `/dev/ttyUSB0` | Người dùng trong container không thuộc nhóm `dialout`, hoặc số nhóm khác máy ngoài | `--group-add $(getent group dialout \| cut -d: -f3)` |
| Bản đồ vừa lưu biến mất | Lưu bên trong container | Lưu vào thư mục `volume` |
| Ảnh nặng 6 GB | Dùng `desktop-full`, quên xóa cache apt, không chia chặng | Ba chặng như trên, `.dockerignore` |
| Đổi code mà ảnh vẫn cũ | Quên build lại, hoặc compose dùng ảnh cũ | `docker compose up --build` |

## 28.6.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Docker có làm chương trình chạy chậm đi không?</summary>

Trên Linux gần như không: container dùng chung nhân hệ điều hành, không phải máy ảo. Trên Windows, Mac thì có máy ảo ở giữa.
</details>

<details markdown="1">
<summary>2. Vì sao chạy test ngay trong lúc build ảnh?</summary>

Để không thể có một ảnh "đóng gói rồi" mà hỏng. Người cầm ảnh lên xe không cần tin lời ai rằng "test rồi": có ảnh nghĩa là test đã đạt.
</details>

<details markdown="1">
<summary>3. Bài tập: thêm container thứ ba ghi bag vào thư mục <code>bags/</code> của máy ngoài.</summary>

```yaml
  recorder:
    image: my_robot:humble
    command: bash -c 'ros2 bag record -o /bags/$$(date +%s) /scan /odom /tf /tf_static /diagnostics'
    network_mode: host
    ipc: host
    environment: [ROS_DOMAIN_ID=14]
    volumes: ["./bags:/bags"]
```

Hai dấu `$$` để compose không tự thay biến. Thư mục `bags/` phải cho người dùng `robot` ghi được.
</details>
