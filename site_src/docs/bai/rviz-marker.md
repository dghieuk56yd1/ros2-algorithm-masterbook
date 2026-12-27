# 6.7. Tự vẽ lên RViz bằng Marker

## 6.7.1. Tại sao cần {#tai-sao-can}

Cổng an toàn của [chương 3](../chuong/03/index.md) dừng xe đột ngột giữa phòng trống. Log chỉ nói `slowed by an obstacle`. Vật cản nào? Ở đâu? RViz có sẵn lớp vẽ tia laser, vẽ bản đồ, nhưng không có lớp nào vẽ **suy nghĩ của node bạn viết**.

Phải tự vẽ. Chỉ cần gửi một message kiểu `Marker`: "một hình hộp màu đỏ, ở đây, to chừng này". Viết mười lăm phút, và từ đó mỗi lần gỡ lỗi bạn nhìn thay vì đoán.

## 6.7.2. Hình dung {#hinh-dung}

Nghĩ tới bình luận viên bóng đá vẽ mũi tên lên màn hình. Trận đấu không đổi, cầu thủ không biết gì về mũi tên. Người xem thì hiểu ngay chuyện gì đang diễn ra.

```mermaid
flowchart LR
    S["/scan"] --> G["safety_gate<br/>quyết định"]
    S --> V["gate_view<br/>chỉ vẽ"]
    C["/cmd_vel"] --> V
    G --> C
    V -->|"/gate_view<br/>MarkerArray"| R["RViz"]
```

Node vẽ **đứng riêng**, không nằm trong cổng an toàn. Tắt nó đi, hay nó có lỗi, xe vẫn an toàn như cũ. Hai node dùng chung các hàm trong `gate_logic.py`, nên hình vẽ ra đúng là thứ cổng đang tính, chứ không phải một phép tính na ná.

## 6.7.3. Giải phẫu {#giai-phau}

**Một marker cần những gì?** Hàm sau điền đủ mọi ô mà quên thì RViz **không vẽ gì và thường cũng không báo gì**:

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/gate_view.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/gate_view.py:marker"
```

| Ô | Ý nghĩa | Quên thì |
| --- | --- | --- |
| `header.frame_id` | tọa độ tính trong khung nào | lớp báo đỏ, không vẽ |
| `ns` + `id` | tên của hình, phải là **duy nhất** | hai hình trùng tên thì hình sau đè mất hình trước |
| `color.a` | độ đục, 0 là trong suốt | mặc định 0: **vô hình** |
| `scale` | kích thước, mét | mặc định 0: **vô hình** |
| `pose.orientation.w` | phép quay "không quay" | bốn số 0 không phải phép quay; RViz cảnh báo hoặc bỏ qua |
| `action` | `ADD`, `DELETE`, `DELETEALL` | mặc định 0 là `ADD` |
| `lifetime` | tự xóa sau bao lâu | mặc định 0: ở lại **mãi mãi** |

**Các kiểu hình hay dùng**, và `scale` nghĩa là gì với từng kiểu:

| Kiểu | Vẽ | `scale` |
| --- | --- | --- |
| `CUBE`, `SPHERE`, `CYLINDER` | một khối | ba cạnh |
| `ARROW` với hai `points` | mũi tên từ điểm này tới điểm kia | thân, đầu, chiều dài đầu |
| `TEXT_VIEW_FACING` | chữ, luôn quay mặt về người xem | chỉ `z`: chiều cao chữ |
| `LINE_STRIP`, `LINE_LIST` | đường gấp khúc; từng cặp điểm một đoạn | chỉ `x`: bề rộng nét |
| `POINTS`, `CUBE_LIST`, `SPHERE_LIST` | hàng nghìn hình giống nhau trong **một** marker | kích thước mỗi hình |

Dòng cuối là chuyện tốc độ. Một nghìn marker `SPHERE` làm RViz ì ra; một marker `SPHERE_LIST` với một nghìn điểm thì không.

**Bốn hình cho cổng an toàn:** làn trống trước mũi xe, vạch đỏ ở vật cản, mũi tên tốc độ, và con số:

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/gate_view.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/gate_view.py:scene"
```

Hai chỗ dùng `DELETE`. Khi vật cản biến mất, **không gửi nữa là chưa đủ**: hình cũ vẫn treo ở đó. Phải bảo RViz xóa.

**Gửi lúc nào, trong khung nào?** Ngay khi có vòng quét mới, và chép nguyên `header` của nó:

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/gate_view.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/gate_view.py:scan"
```

Chép `header` cho ta hai thứ một lúc: đúng khung (`laser_frame`, nơi khoảng cách được đo) và đúng **giờ**. Nhờ vậy vạch đỏ nằm khít lên chấm laser kể cả khi xe đang quay.

## 6.7.4. Làm từng bước {#vi-du-so}

**Bước 1. Bốn terminal:**

```bash
ros2 launch my_robot_bringup sim.launch.py rviz:=false                              # 1: xe trong căn hộ
ros2 run my_robot safety_gate --ros-args -p use_sim_time:=true                      # 2: cổng an toàn
ros2 run my_robot gate_view --ros-args -p use_sim_time:=true                        # 3: node vẽ
rviz2 -d $(ros2 pkg prefix --share my_robot_bringup)/rviz/gate.rviz \
  --ros-args -p use_sim_time:=true                                                  # 4: xem
```

**Bước 2. Cho xe chạy thẳng vào tường** với 0.3 m/s, qua cổng an toàn:

```bash
ros2 topic pub -r 10 /cmd_vel_in geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
```

![Bốn lúc khi xe chạy tới tường: làn xanh, vạch đỏ hiện ra, làn cam, làn đỏ](../images/rviz-marker.jpg)

*Trái sang phải, trên xuống dưới: đường trống hơn 2 m; tường vào tầm 2 m, vạch đỏ hiện lên khít trên chấm laser; tốc độ cho phép xuống dưới 0.3 m/s nên làn chuyển cam và mũi tên ngắn lại; xe dừng, làn đỏ, mũi tên biến mất.*

Đọc con số trong hình: xe dừng khi còn cách khoảng 0.20 m. Đúng bằng `margin` mặc định của [bài 3.3](cong-an-toan.md).

**Bước 3. Nghịch cho hiểu.** Trong khi xe chạy, tắt `gate_view` bằng Ctrl+C. Xe vẫn dừng đúng chỗ. Còn hình vẽ thì **đứng im tại chỗ**, sai dần theo xe: chúng không có `lifetime`. Thêm dòng sau vào `marker()` thì hình tự biến mất nửa giây sau khi node chết:

```python
m.lifetime = Duration(nanosec=500_000_000)      # from builtin_interfaces.msg import Duration
```

Màn hình trống trơn còn hơn màn hình nói dối. Trên xe thật, nên có dòng này.

**Bước 4. Test cái không nhìn thấy.** Marker hỏng không sinh lỗi, nên ba lỗi hay gặp nhất được viết thành test: `alpha` khác 0, `scale` khác 0, quaternion có độ dài 1. Thêm một lỗi nữa mà ít ai ngờ: **một số vô cùng** (LiDAR trả `inf` khi không thấy gì) lọt vào tọa độ là cả marker bị bỏ.

```bash
colcon test --packages-select my_robot && colcon test-result --verbose
```

## 6.7.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Có message trên topic, RViz trống trơn, không báo lỗi | `color.a = 0` hoặc `scale = 0` | Viết một hàm như `marker()`, đừng điền tay từng lần |
| Lớp *MarkerArray* không nhận được gì | Thêm nhầm lớp *Marker*: hai kiểu message khác nhau | `ros2 topic info /gate_view` xem kiểu |
| Chỉ thấy hình cuối cùng | Mọi marker cùng `ns` và cùng `id` | Đánh số `id` |
| Hình cũ còn lại lung tung | Gửi ít marker hơn lần trước | Gửi `DELETE` cho cái thừa, hoặc `DELETEALL` đầu mỗi danh sách |
| Hình giật lùi phía sau xe | Đóng dấu bằng giờ hiện tại, hoặc sai khung | Chép `header` của dữ liệu gốc |
| Chữ hiện ra với khoảng trống rất rộng giữa các từ, từ đầu lọt ra ngoài màn hình | Cách RViz của Humble xử lý dấu cách trong `TEXT_VIEW_FACING` (gặp trên máy dựng sách này) | Viết liền: `0.62m`, hoặc thay dấu cách bằng `_` |
| RViz ì ạch | Hàng nghìn marker rời | Gộp vào `POINTS`, `CUBE_LIST` |

## 6.7.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Vì sao node vẽ nghe <code>/cmd_vel</code> chứ không nghe <code>/cmd_vel_in</code>?</summary>

`/cmd_vel_in` là điều người lái **muốn**. `/cmd_vel` là điều cổng **cho phép**, tức điều xe thật sự nhận. Muốn thấy cổng cắt bao nhiêu thì vẽ cả hai: thêm một mũi tên mờ cho `/cmd_vel_in`, với `id` khác.
</details>

<details markdown="1">
<summary>2. Bạn vẽ một marker trong khung <code>map</code> và một marker trong khung <code>laser_frame</code>, cùng chỗ. Xe chạy đi thì sao?</summary>

Cái trong `map` đứng yên giữa phòng. Cái trong `laser_frame` đi theo xe. Đánh dấu một vật trong phòng thì dùng `map`; vẽ cái xe đang thấy thì dùng khung cảm biến.
</details>

<details markdown="1">
<summary>3. Bài tập: vẽ quãng đường phanh.</summary>

Từ tốc độ \(v\), xe còn đi \(v\cdot t_r+\dfrac{v^2}{2a}\) trước khi dừng hẳn, với \(t_r\) là `reaction` và \(a\) là `decel` ([bài 3.3](cong-an-toan.md)). Ở 0.3 m/s: \(0.3\times0.35+\dfrac{0.09}{1.0}=0.195\) m. Vẽ thêm một `CUBE` dài đúng chừng đó, đậm hơn, chồng lên làn. Khi đầu của nó chạm vạch `margin` trước vật cản, cổng phải bắt đầu giảm tốc. Nếu hình và hành vi không khớp nhau, một trong hai đang sai, và giờ bạn nhìn thấy điều đó.
</details>
