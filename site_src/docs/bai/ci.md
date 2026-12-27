# 28.7. CI: để máy chạy test hộ bạn

## 28.7.1. Tại sao cần {#tai-sao-can}

Test chỉ có ích khi được chạy. Tuần đầu bạn chạy trước mỗi lần commit. Tuần thứ ba, "sửa có một chữ thôi mà". Chính lần đó hỏng, và bạn biết điều đó vào sáng hôm trình bày.

CI (continuous integration) là một máy trên mạng, mỗi lần bạn đẩy code lên thì nó dựng một Ubuntu mới tinh, build, chạy hết test, rồi gắn dấu ✓ hoặc ✗. Nó không quên, không lười, và không có "máy tôi chạy được".

## 28.7.2. Hình dung {#hinh-dung}

```mermaid
flowchart LR
    G["git push"] --> A["Máy sạch<br/>ảnh ros:humble"]
    A --> B["rosdep install"] --> C["colcon build"] --> T["colcon test"]
    T -->|"đạt"| OK["✓ được gộp vào main"]
    T -->|"hỏng"| NO["✗ kèm tên test và dòng lỗi"]
```

## 28.7.3. Giải phẫu {#giai-phau}

Với GitHub, CI là một file YAML đặt đúng chỗ, `.github/workflows/ci.yml`:

```yaml title="docs/scripts/my_robot_ws/docker/ci.yml"
--8<-- "docs/scripts/my_robot_ws/docker/ci.yml"
```

| Dòng | Nghĩa |
| --- | --- |
| `on: [push, pull_request]` | chạy khi nào |
| `runs-on`, `container` | máy Ubuntu 22.04, bên trong là ảnh ROS 2 Humble: khỏi cài ROS 2 mỗi lần |
| `shell: bash` | `source` là lệnh của bash; mặc định trong container là `sh` và sẽ báo `source: not found` |
| `colcon test-result --verbose` | `colcon test` trả về 0 **kể cả khi có test hỏng**. Chính dòng này mới làm CI đỏ |

Dòng cuối của bảng là lỗi phổ biến nhất: thiếu nó, CI luôn xanh và không ai biết.

**Nên test cái gì?** Xếp theo giá trị trên mỗi giây chạy:

| Loại | Ví dụ trong sách | Thời gian | Bắt được |
| --- | --- | --- | --- |
| Logic thuần | `test_health_logic.py`, `test_gate_logic.py` | mili giây | công thức, trường hợp biên |
| Cấu hình khớp nhau | `test_consistency.py` | 0.3 s | bán kính bánh ở URDF khác ở YAML, quán tính vô lý, footprint thiếu bánh |
| Node thật | `test_nodes.py` của `my_robot` | vài giây | tên topic, QoS, tham số |
| Cả hệ thống | mô phỏng không màn hình, một chuyến đi | vài phút | launch file, thứ tự khởi động |

Bắt đầu từ trên xuống. Ba dòng đầu bắt phần lớn lỗi và chạy xong trước khi bạn pha xong cà phê.

## 28.7.4. Làm từng bước {#vi-du-so}

**Bước 1. Chạy đúng những lệnh của CI trên máy bạn trước.** Đẩy lên rồi ngồi chờ mới biết là cách học chậm nhất. [Bài 28.6](docker.md), Bước 2, là chính xác điều đó, và kết quả là 44 test đạt.

**Bước 2. Đặt file vào chỗ:**

```bash
mkdir -p .github/workflows && cp docker/ci.yml .github/workflows/ci.yml
git add .github && git commit -m "Run the tests on every push" && git push
```

Mở tab **Actions** trên trang repo. Lần đầu mất vài phút, phần lớn là `rosdep install`.

**Bước 3. Cố ý làm hỏng.** Tạo nhánh mới, đổi `wheel_radius` trong `controllers.yaml` thành 0.065 mà quên URDF, đẩy lên. Kết quả phải là ✗ với:

```text
FAILED test_consistency.py::test_controller_and_body_agree_on_the_wheels[none]
  assert 0.065 == 0.055 ± 5.5e-08
```

Bạn vừa thấy CI chặn được một lỗi mà nhìn RViz không bao giờ thấy.

**Bước 4. Bắt buộc phải xanh mới được gộp.** Trong repo: *Settings → Branches → Add rule*, chọn `main`, bật *Require status checks to pass*. Từ đây `main` luôn chạy được, và luôn có một phiên bản để quay về khi robot hỏng trước giờ demo.

**Bước 5. Thêm một bước rẻ mà đáng giá:** kiểm tra cú pháp mọi file URDF và launch.

```yaml
      - name: Robot description
        shell: bash
        run: |
          source /opt/ros/humble/setup.bash && source install/setup.bash
          for d in none serial; do
            xacro src/my_robot_description/urdf/my_robot.urdf.xacro drive:=$d > /tmp/r.urdf && check_urdf /tmp/r.urdf
          done
          python3 -m compileall -q src
```

## 28.7.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| CI xanh dù có test hỏng | Thiếu `colcon test-result --verbose` | Thêm |
| `rosdep`: `Cannot locate rosdep definition for [...]` | Tên gói trong `package.xml` sai, hoặc gói tự viết chưa có trong `src` | Tra tên đúng trên [index.ros.org](https://index.ros.org) |
| Trên máy đạt, trên CI hỏng | Quên commit một file, hoặc máy bạn có gói chưa khai báo | Đó chính là việc của CI. Khai báo nó |
| Test lúc đạt lúc hỏng | Test chờ bằng `sleep`, máy CI chậm hơn | Chờ **điều kiện** có hạn, không chờ thời gian. Cách viết ở [bài 3.9](viet-test.md) |
| Mỗi lần chạy 15 phút | Cài lại thư viện từ đầu | Dùng ảnh đã cài sẵn ở chặng `deps` của Dockerfile |

## 28.7.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. CI đỏ vì một test cũ mà bạn cho là "test sai". Nên làm gì?</summary>

Đọc xem test muốn giữ điều gì. Nếu yêu cầu thật sự đã đổi thì sửa test **và** ghi lý do trong commit. Xóa hoặc tắt test để qua cửa là tháo chuông báo cháy vì nó kêu.
</details>

<details markdown="1">
<summary>2. Có nên chạy Gazebo trong CI không?</summary>

Có, nhưng tách riêng: chạy mỗi đêm chứ không mỗi lần push. Máy CI không có card đồ họa nên LiDAR vẽ bằng CPU, chậm và thất thường. Test chập chờn trong đường chính sẽ dạy mọi người bỏ qua dấu đỏ.
</details>

<details markdown="1">
<summary>3. Bài tập: viết một test đọc mọi file <code>.yaml</code> trong <code>config/</code> và hỏng nếu còn chữ <code>use_sim_time: true</code>.</summary>

```python
@pytest.mark.parametrize("file", sorted((BRINGUP / "config").glob("*.yaml")), ids=lambda f: f.name)
def test_no_sim_time_in_config(file):
    assert "use_sim_time: true" not in file.read_text().lower()
```

Giờ mô phỏng là chuyện của launch file. Dòng này lọt vào YAML thì xe thật sẽ đứng chờ `/clock` mãi mãi.
</details>
