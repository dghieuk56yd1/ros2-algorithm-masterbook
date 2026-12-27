# 17.4. Điều khiển Nav2 bằng Python

## 17.4.1. Tại sao cần {#tai-sao-can}

Bấm đích trong RViz thì hay, nhưng không ai đứng bấm cả ngày. Robot làm việc thật phải tự đi: "tới bếp, chờ 5 giây, sang phòng ngủ, tới nơi thì báo tôi; chỗ nào không tới được thì bỏ qua và ghi lại".

Bài này viết đúng chương trình đó, kèm một service để **dạy** robot địa điểm mới: đẩy xe tới chỗ cần nhớ, gọi `save_spot`, đặt tên.

## 17.4.2. Hình dung {#hinh-dung}

```mermaid
sequenceDiagram
    participant P as patrol.py
    participant N as Nav2
    P->>N: chờ Nav2 active
    loop từng địa điểm
        P->>N: goToPose(bếp)
        loop mỗi 0.1 s
            N-->>P: feedback: còn bao xa, phục hồi mấy lần
            Note over P: quá 90 s thì cancelTask()
        end
        N-->>P: SUCCEEDED / FAILED / CANCELED
    end
    P->>P: in tổng kết
```

`nav2_simple_commander` là lớp vỏ mỏng bọc các action client của [bài 3.7](viet-action.md). Bạn không mất gì khi dùng nó: bên dưới vẫn là `/navigate_to_pose`.

## 17.4.3. Giải phẫu {#giai-phau}

**Một đích** là `PoseStamped` trong khung `map`. Góc đổi sang quaternion như ở [bài 5.3](tf2-node.md):

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/patrol.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/patrol.py:pose"
```

**Một chuyến đi:**

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/patrol.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/patrol.py:visit"
```

Ba chi tiết phân biệt chương trình chạy thử với chương trình dùng được:

- `goToPose` trả về **False** khi Nav2 từ chối. Bỏ qua giá trị này thì vòng lặp phía sau chờ một chuyến đi không tồn tại.
- Thời gian lấy từ `nav.get_clock()` chứ không từ `time.time()`, nên chạy đúng cả trong mô phỏng.
- Hết hạn thì `cancelTask()`, rồi **vẫn chờ** `isTaskComplete()`. Hủy cũng là một yêu cầu, phải đợi trả lời.

**Danh sách địa điểm** để trong YAML, vì địa điểm đổi nhiều hơn code:

```yaml title="docs/scripts/my_robot_ws/src/my_robot_apps/config/spots.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/config/spots.yaml"
```

**Dạy địa điểm mới.** Hỏi TF xem xe đang đứng đâu rồi ghi lại. Dùng kiểu service tự định nghĩa ở [bài 3.6](tu-dinh-nghia-interface.md):

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/patrol.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/patrol.py:save"
```

**Phần chính.** Để ý `KeyboardInterrupt`: Ctrl+C phải dừng **robot**, không chỉ dừng chương trình. Thiếu dòng `cancelTask()`, bạn tắt chương trình mà xe vẫn đi tiếp tới đích.

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/patrol.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/patrol.py:main"
```

## 17.4.4. Làm từng bước {#vi-du-so}

**Bước 1. Tuần tra ba phòng:**

```bash
ros2 launch my_robot_bringup sim.launch.py
ros2 launch my_robot_bringup nav.launch.py rviz:=true
ros2 run my_robot_apps patrol
```

```text
[basic_navigator]: Nav2 is ready for use!
[basic_navigator]: Navigating to goal: 5.4 3.2...
[basic_navigator]: kitchen: SUCCEEDED, 26.8 s, 0 recoveries
[basic_navigator]: bedroom: SUCCEEDED, 20.4 s, 0 recoveries
[basic_navigator]: sofa: SUCCEEDED, 34.8 s, 0 recoveries
[basic_navigator]: reached 3 of 3: kitchen, bedroom, sofa
```

**Bước 2. Kiểm tra con số có hợp lý không.** Đường tới bếp dài 7.07 m ([bài 17.2](nav2-tham-so.md)), tốc độ 0.3 m/s, vậy ít nhất \(\frac{7.07}{0.3}=23.6\) s. Đo được 26.8 s: phần dư 3.2 s là lúc tăng tốc, vào cua chậm lại, và xoay mũi ở đích. Nếu bạn đo ra 60 s thì có gì đó đang ghìm xe lại.

**Bước 3. Chọn đường đi khác:**

```bash
ros2 run my_robot_apps patrol --ros-args -p route:="[bedroom, sofa]" -p time_limit:=30.0
```

**Bước 4. Dạy địa điểm mới.** Chạy ở chế độ ở lại, đưa xe tới chỗ muốn nhớ, gọi service:

```bash
ros2 run my_robot_apps patrol --ros-args -p route:="[sofa]" -p stay:=true \
  -p spots_file:=$HOME/spots.yaml
ros2 service call /save_spot my_robot_interfaces/srv/SaveSpot "{name: ban_an}"
```

**Bước 5. Chặn cửa bếp rồi chạy lại.** Chương trình in `kitchen: FAILED, 15.4 s, 5 recoveries` và **đi tiếp** sang phòng ngủ. Một địa điểm hỏng không làm hỏng cả ca.

**Bước 6. Các lệnh khác hay dùng:**

| Lệnh | Việc |
| --- | --- |
| `nav.setInitialPose(p)` | thay cho nút *2D Pose Estimate* |
| `nav.goThroughPoses([...])` | đi **xuyên qua** nhiều điểm không dừng |
| `nav.followWaypoints([...])` | dừng ở từng điểm, làm một việc (chờ, chụp ảnh) |
| `nav.getPath(a, b)` | chỉ hỏi đường, không chạy. Dùng để chọn phòng gần nhất |
| `nav.spin()`, `nav.backup()` | gọi thẳng hành vi |
| `nav.clearAllCostmaps()` | quên mọi vật cản đã thấy |

## 17.4.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Treo ở `waitUntilNav2Active()` | AMCL chưa có vị trí đầu, hoặc bạn dùng SLAM thay cho AMCL | Gọi `setInitialPose` trước; với SLAM: `waitUntilNav2Active(localizer="slam_toolbox")` |
| Đích tới nơi nhưng quay sai hướng | Điền yaw thẳng vào `orientation.z` | Dùng hàm `pose()` ở trên |
| Quaternion toàn 0 khiến Nav2 từ chối | Quên `orientation.w` | `w = 1.0` nếu không cần hướng |
| Gọi `nav` trong callback của node khác, chương trình treo | `BasicNavigator` tự spin bên trong | Đừng spin nó ở chỗ khác. Logic phức tạp thì dùng thẳng `ActionClient` |
| Ctrl+C xong xe vẫn chạy | Không hủy goal | `cancelTask()` trong `except KeyboardInterrupt` |
| Service `save_spot` lưu địa điểm lệch cả mét | AMCL đang định vị sai lúc lưu | Nhìn RViz trước khi lưu, laser phải trùng tường |

## 17.4.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Khi nào <code>goThroughPoses</code> tốt hơn gọi <code>goToPose</code> nhiều lần?</summary>

Khi các điểm chỉ để **ép đường đi**, ví dụ đi vòng ngoài hành lang thay vì cắt qua phòng họp. Gọi `goToPose` từng điểm thì xe dừng, xoay mũi, tăng tốc lại ở mỗi điểm.
</details>

<details markdown="1">
<summary>2. Địa điểm lưu ở khung <code>map</code>. Bạn vẽ lại bản đồ, xe khởi động ở chỗ khác. Chuyện gì xảy ra?</summary>

Gốc `map` là chỗ xe đứng khi bắt đầu vẽ, nên mọi tọa độ cũ đều sai. Bản đồ và file địa điểm là **một cặp**, đặt cạnh nhau và đổi cùng nhau. Hoặc luôn bắt đầu vẽ ở cùng một chỗ có đánh dấu trên sàn.
</details>

<details markdown="1">
<summary>3. Bài tập: thêm "pin yếu thì về trạm".</summary>

Đăng ký `/battery` trên `nav`, giữ điện áp mới nhất vào một biến. Trong vòng lặp của `visit`, điện áp dưới ngưỡng thì `cancelTask()` và trả về. Trong `main`, sau mỗi chuyến kiểm tra biến đó: yếu thì gọi `visit(nav, "dock", ...)` rồi thoát. Thử bằng `ros2 topic pub /battery sensor_msgs/msg/BatteryState "{voltage: 10.2}"`.
</details>
