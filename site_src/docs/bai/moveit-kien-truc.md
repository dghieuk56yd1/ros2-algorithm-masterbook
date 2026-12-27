# 20.3. MoveIt 2: cảnh, va chạm và lập đường cho tay máy

## 20.3.1. Tại sao cần {#tai-sao-can}

Bạn đã có động học nghịch: đưa kẹp tới điểm này thì sáu góc khớp là bao nhiêu. Nhưng giữa tư thế đầu và tư thế cuối, khuỷu tay có quệt vào tường không? Ngón kẹp chạm vào vật cần gắp là đúng ý, còn cẳng tay chạm vật đó thì không. Ai phân biệt?

MoveIt 2 lo hai chuyện đó: giữ một **bản sao thế giới** để thử va chạm, và tìm đường trong không gian góc khớp. Bài này nói chuyện thẳng với nó bằng service, để bạn thấy từng mảnh thay vì chỉ kéo cục tròn trong RViz.

## 20.3.2. Hình dung {#hinh-dung}

Trước khi khiêng tủ qua cửa, bạn nhắm mắt tưởng tượng: xoay thế này, nghiêng thế kia, có đụng khung cửa không. **Planning scene** là căn phòng tưởng tượng đó. Sai một món đồ trong tưởng tượng là đụng thật.

```mermaid
flowchart LR
    U["URDF + SRDF<br/>tay máy và nhóm khớp"] --> MG["move_group"]
    S["planning scene<br/>tường, bàn, vật"] --> MG
    J["/joint_states"] --> MG
    Q["đích: tư thế kẹp<br/>hoặc góc khớp"] --> MG
    MG -->|"IK"| K["KDL, TRAC-IK"]
    MG -->|"tìm đường"| O["OMPL: RRTConnect, RRT*"]
    MG -->|"kiểm va chạm"| F["FCL"]
    MG -->|"gán thời gian"| T["TOTG"]
    MG --> C["joint_trajectory_controller"]
```

## 20.3.3. Giải phẫu {#giai-phau}

**Bốn khái niệm riêng của MoveIt:**

| Khái niệm | Là gì | Ví dụ |
| --- | --- | --- |
| Planning group | một dãy khớp có tên | `panda_arm` (7 khớp), `hand` |
| SRDF | file đi kèm URDF: nhóm khớp, tư thế có tên, cặp link được phép chạm | do *MoveIt Setup Assistant* sinh |
| ACM | bảng cặp nào **được phép** chạm nhau | hai link kề nhau luôn được phép |
| Planning scene | tay máy + vật trong thế giới + ACM | thứ `move_group` giữ |

**Hỏi động học nghịch:**

```python title="docs/scripts/moveit_scene_lab.py"
--8<-- "docs/scripts/moveit_scene_lab.py:ik"
```

`avoid_collisions=True` khiến nó tìm nghiệm **khác** nếu nghiệm đầu bị chạm. `robot_state` là chỗ bắt đầu tìm: tay 7 khớp có vô số nghiệm, chỗ bắt đầu quyết định bạn nhận nghiệm nào.

**Đặt một cái hộp vào thế giới tưởng tượng:**

```python title="docs/scripts/moveit_scene_lab.py"
--8<-- "docs/scripts/moveit_scene_lab.py:box"
```

`is_diff=True` nghĩa là "chỉ thêm phần này, giữ nguyên phần còn lại". Quên nó, bạn vừa thay cả thế giới bằng một cái hộp.

**Hỏi một đường đi:**

```python title="docs/scripts/moveit_scene_lab.py"
--8<-- "docs/scripts/moveit_scene_lab.py:plan"
```

**Hỏi "tư thế này có chạm gì không", và cho phép một cặp chạm:**

```python title="docs/scripts/moveit_scene_lab.py"
--8<-- "docs/scripts/moveit_scene_lab.py:valid"
```

ACM là ma trận đối xứng: thêm một vật là thêm một **hàng và một cột**, và phải bật cả hai phía đường chéo.

## 20.3.4. Làm từng bước {#vi-du-so}

**Bước 1. Bật tay máy mẫu.** Panda 7 khớp, có sẵn cấu hình, không cần phần cứng:

```bash
sudo apt install ros-humble-moveit ros-humble-moveit-resources-panda-moveit-config
ros2 launch moveit_resources_panda_moveit_config demo.launch.py      # terminal 1
python3 docs/scripts/moveit_scene_lab.py                             # terminal 2
```

**Bước 2. Động học nghịch.** Hai điểm hai bên \((0.45,\pm0.35,0.30)\) m đều có nghiệm. Điểm \((1.2,0,0.30)\):

```text
IK at (1.2, 0.0, 0.3): NO_IK_SOLUTION
```

Tầm với của Panda là 0.855 m. Xa hơn thì không thuật toán nào cứu được. Luôn thử bằng phép tính này trước khi nghi phần mềm.

**Bước 3. Đường trong phòng trống, từ trái sang phải:**

| Bộ tìm đường | Thời gian nghĩ | Chiều dài (rad) |
| --- | --- | --- |
| RRTConnect | 13 ms | 2.36 |
| RRT* | 5001 ms | 2.36 |

RRT* dùng **hết** 5 giây được cho để tìm đường ngắn hơn, rồi trả về đường dài bằng nhau: trong phòng trống, đường thẳng đã là tốt nhất. Vì vậy RRTConnect là mặc định. Lý thuyết ở [bài 15.3](lay-mau.md).

**Bước 4. Dựng một bức tường ở giữa** (0.30 × 0.04 × 0.75 m) rồi hỏi lại năm lần:

| Lần | Kết quả | Nghĩ | Dài |
| --- | --- | --- | --- |
| tốt nhất | `SUCCESS` | 7 ms | 3.73 rad |
| tệ nhất | `SUCCESS` | 18 ms | 6.99 rad |
| một lần | **`INVALID_MOTION_PLAN`** | – | – |

Cùng một câu hỏi, năm câu trả lời, dài ngắn gần gấp đôi, và một lần hỏng. Đó là bản chất của phương pháp lấy mẫu ngẫu nhiên, không phải lỗi cài đặt. Ba cách sống chung với nó:

- hỏi nhiều lần rồi lấy đường ngắn nhất: `num_planning_attempts = 10`;
- kiểm tra mã lỗi và **hỏi lại**, đừng coi một lần hỏng là hết đường;
- chuyển động lặp đi lặp lại thì lưu sẵn đường tốt, đừng tìm mỗi lần.

`INVALID_MOTION_PLAN` xuất hiện khi đường tìm được bị phát hiện chạm sau khi làm mượt: hai mẫu liền nhau đều sạch nhưng khúc giữa quệt góc tường.

**Bước 5. Chạm có chủ ý.** Đặt khối 5 cm ngay giữa hai ngón kẹp:

```text
hand on the cube: [('cube', 'panda_leftfinger'), ('cube', 'panda_rightfinger')]
after allowing it: []
```

Trước khi cho phép, mọi kế hoạch tới tư thế này đều bị từ chối. Sau khi cho phép ba link của bàn tay chạm vào `cube`, kế hoạch chạy được, mà **cẳng tay vẫn bị cấm chạm**. Trình tự gắp vật chuẩn: tới gần (cấm chạm) → cho phép → tiến vào → đóng kẹp → **gắn** vật vào tay (`AttachedCollisionObject`) → nhấc lên, và từ đó va chạm được tính cả cho vật đang cầm.

**Bước 6. Ràng buộc.** Ngoài đích, bạn đòi được điều kiện suốt đường đi, ví dụ cốc nước không được nghiêng quá 10°: điền `path_constraints` bằng một `OrientationConstraint`. Phần lớn mẫu ngẫu nhiên sẽ vi phạm, nên thời gian nghĩ tăng từ mili giây lên giây. Đặt dung sai rộng nhất mà công việc chịu được.

## 20.3.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| `FRAME_TRANSFORM_FAILURE` | Thiếu cạnh TF từ `world` tới gốc tay máy. Sách gặp lỗi này khi chỉ bật `move_group` mà quên `static_transform_publisher` | Bật bằng `demo.launch.py`, hoặc phát cạnh đó |
| `NO_IK_SOLUTION` ở điểm trông rất gần | Hướng kẹp không với tới được, không phải vị trí | Thử hướng khác; nới dung sai góc |
| `START_STATE_IN_COLLISION` | Tay đang chạm vật trong cảnh, thường do quên cho phép | `/check_state_validity` in ra đúng cặp nào |
| Tay máy đi vòng vèo kỳ quặc | Nghiệm IK ở nhánh khác, phải lật khuỷu | Bắt đầu IK từ tư thế hiện tại; đặt đích bằng góc khớp |
| Kế hoạch đẹp, tay thật bám không kịp | Vận tốc, gia tốc mặc định quá cao | `max_velocity_scaling_factor` 0.1 cho lần đầu |
| Tay đâm vào cái bàn | Bàn không có trong planning scene | MoveIt không nhìn thấy gì nếu bạn không nói |

## 20.3.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Vì sao tìm đường trong không gian góc khớp chứ không trong không gian 3D?</summary>

Vì trạng thái đầy đủ của tay máy là các góc khớp. Một vị trí kẹp ứng với nhiều tư thế tay, có tư thế chạm có tư thế không. Trong không gian khớp, cả tay máy là **một điểm**, giống cách costmap coi xe là một điểm ở [bài 15.1](costmap.md).
</details>

<details markdown="1">
<summary>2. Sau khi thả vật xuống bàn, quên gỡ nó khỏi tay trong planning scene. Lần sau có gì lạ?</summary>

MoveIt tưởng tay vẫn đang cầm vật vô hình, nên đi vòng xa hơn cần thiết, hoặc báo va chạm ở chỗ trống. Thả vật xong phải `DETACH` và trả ACM về như cũ.
</details>

<details markdown="1">
<summary>3. Bài tập: đo tỉ lệ thành công của RRTConnect với tường, 50 lần, <code>num_planning_attempts</code> bằng 1 và bằng 5.</summary>

Sửa vòng `for` trong `main()`, đếm `SUCCESS`. Với xác suất hỏng \(p\) mỗi lần độc lập, 5 lần thử chỉ hỏng khi cả 5 cùng hỏng: \(p^5\). Từ 20 % còn 0.03 %. So số đo với công thức này.
</details>
