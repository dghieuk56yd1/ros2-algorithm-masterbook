# 17.2. Tham số Nav2: từ thân xe tới file YAML

## 17.2.1. Tại sao cần {#tai-sao-can}

File tham số mẫu của Nav2 dài hơn 300 dòng và viết cho TurtleBot3. Chép về dùng luôn thì xe to hơn sẽ quệt cửa, xe nhỏ hơn sẽ từ chối khe đi lọt. Chỉnh từng số theo cảm giác thì không bao giờ xong.

Thật ra chỉ khoảng **15 con số** phụ thuộc vào xe của bạn, và gần hết tính được từ thước dây. Bài này đi qua đúng những con số đó, theo thứ tự nên chỉnh.

## 17.2.2. Hình dung {#hinh-dung}

```mermaid
flowchart LR
    A["1. Thân xe<br/>footprint"] --> B["2. Vùng đệm<br/>inflation"]
    B --> C["3. Tốc độ<br/>bánh ≥ làm mượt ≥ mong muốn"]
    C --> D["4. Nhìn trước<br/>lookahead"]
    D --> E["5. Coi là tới nơi<br/>goal tolerance"]
    E --> F["6. Coi là kẹt<br/>progress checker"]
```

Chỉnh từ trái sang phải. Mỗi ô dựa trên ô trước, nên chỉnh ngược chiều là phải làm lại.

## 17.2.3. Giải phẫu {#giai-phau}

**1. Footprint: hình chiếu của xe xuống sàn.** Đo từ `base_footprint` (giữa hai bánh), **không** phải từ tâm thân xe:

- trước: tâm thân lệch trước 0.02 m, nửa chiều dài 0.14 m, nên mép trước ở \(+0.16\) m;
- sau: \(0.02-0.14=-0.12\) m;
- hai bên: mặt ngoài bánh ở \(\frac{0.223}{2}+\frac{0.026}{2}=0.1245\) m, rộng hơn thân (0.09 m).

Thêm 0.5 tới 1 cm mỗi phía cho chắc: trước 0.17, sau −0.13, hai bên ±0.13.

```yaml
footprint: "[[0.17, 0.13], [0.17, -0.13], [-0.13, -0.13], [-0.13, 0.13]]"
```

Quên bánh xe thò ra ngoài thân là lỗi kinh điển, nên sách có một test giữ nó:

```python title="docs/scripts/my_robot_ws/src/my_robot_bringup/test/test_consistency.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/test/test_consistency.py:footprint"
```

**2. Inflation: vùng đệm quanh tường.** Hai số, và một điều hay bị hiểu nhầm: `inflation_radius` **không phải** khoảng cách an toàn. Nó là "tới đâu thì tường hết ảnh hưởng". Chi phí giảm dần theo công thức của [bài 15.1](costmap.md):

\[
c(d)=252\,e^{-k\,(d-r_{in})},\qquad r_{in}\le d\le R
\]

\(d\) là khoảng cách từ tâm xe tới vật (m), \(r_{in}\) bán kính đường tròn nội tiếp thân xe (ở đây 0.13 m), \(R\) là `inflation_radius`, \(k\) là `cost_scaling_factor` (1/m).

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/config/nav2.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/config/nav2.yaml:costmaps"
```

Khởi điểm hợp lý: \(R\) bằng **nửa bề rộng cửa hẹp nhất** cần đi qua, để giữa cửa luôn là chỗ rẻ nhất. Cửa 1 m thì \(R\approx0.45\).

**3. Ba tầng tốc độ phải lồng vào nhau:**

\[
v_{\text{mong muốn}}\le v_{\text{làm mượt}}\le v_{\text{controller bánh}}
\]

Ở đây \(0.30\le0.35\le0.40\) m/s. Nếu ngược lại, tầng dưới cắt bớt lệnh của tầng trên, xe đi chậm hơn `controller_server` tưởng và cắt góc cua.

**4. Bám đường (RPP):**

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/config/nav2.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/config/nav2.yaml:controller"
```

`lookahead_time` 1.5 s ở 0.3 m/s cho điểm nhắm cách 0.45 m. Nhìn quá gần: xe lắc. Nhìn quá xa: cắt góc. [Bài 16.5](bam-duong.md) chứng minh vì sao.

**5. Coi là tới nơi.** `xy_goal_tolerance` phải **lớn hơn** sai số định vị. AMCL trong phòng nhỏ sai vài cm; đặt 0.12 m là an toàn. Đặt 0.02 m thì xe xoay quanh đích mãi.

**6. Coi là kẹt.** Không nhích được 0.3 m trong 10 s thì báo thất bại, để cây hành vi lo tiếp. Xe rất chậm thì phải tăng thời gian.

**Phần còn lại,** chỉ sửa khi có lý do:

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/config/nav2.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/config/nav2.yaml:rest"
```

## 17.2.4. Làm từng bước {#vi-du-so}

**Bước 1. Đo ảnh hưởng của inflation bằng số.** Cùng một chuyến từ phòng khách \((0,0)\) tới bếp \((5.4,3.2)\), chỉ đổi một tham số mỗi lần, hỏi `/compute_path_to_pose`:

| `inflation_radius` (m) | Đường dài (m) | Chỗ hẹp nhất cách tường (m) |
| --- | --- | --- |
| 0.15 | 6.63 | **0.17** |
| 0.25 | 6.69 | 0.30 |
| **0.45** | 7.07 | 0.42 |
| 0.70 | 7.09 | 0.44 |
| 1.00 | 7.13 | 0.44 |

Từ 0.15 lên 0.45: đi xa thêm 0.44 m (7 %), đổi lại cách tường xa gấp 2.5 lần. Từ 0.45 lên 1.00: chẳng được gì thêm, vì cửa 1 m chỉ cho tối đa 0.5 m mỗi bên. Đường cong gãy đúng ở **nửa bề rộng cửa**.

**Bước 2. Đổi độ dốc,** giữ \(R=0.45\):

| `cost_scaling_factor` | Đường dài (m) | Hẹp nhất (m) |
| --- | --- | --- |
| 1 | 7.38 | 0.42 |
| **4** | 7.07 | 0.42 |
| 10 | 6.88 | 0.44 |

Số **nhỏ** nghĩa là chi phí giảm **chậm**, tường "đẩy" xa hơn, đường vòng dài hơn. Tên tham số gợi ý ngược lại, nên rất nhiều người chỉnh nhầm chiều.

**Bước 3. Khi nào hết đường?** Phóng to cả footprint lên 2, 3, 3.5 và 4 lần:

| Phóng to | Bề ngang (m) | Đường dài (m) | Cửa 1 m còn dư |
| --- | --- | --- | --- |
| 1 (xe thật) | 0.26 | 7.07 | 0.74 m, lọt |
| 2 | 0.52 | 7.20 | 0.48 m, lọt |
| 3 | 0.78 | 7.36 | 0.22 m, lọt |
| 3.5 | 0.91 | – | 0.09 m, **không có đường** |
| 4 | 1.04 | – | rộng hơn cửa |

Xe rộng 0.91 m, cửa 1.00 m, vẫn bảo không lọt. Tường trong bản đồ dày thêm khoảng nửa ô mỗi bên, và lưới 5 cm làm tròn về phía an toàn. Vì vậy hãy tính dư ra 15 tới 20 cm, tức 3 tới 4 ô lưới.

**Điều cần biết về NavFn:** nó chỉ dùng **bán kính đường tròn nội tiếp** của footprint, ở đây 0.13 m, coi xe như hình tròn. Với xe gần vuông thì ổn. Với xe dài (0.4 × 1.2 m), nó có thể vẽ đường qua một khúc cua mà đuôi xe sẽ quệt. Lúc đó cần Smac Hybrid-A* hoặc State Lattice, xem [bài 16.6](chon-planner.md).

**Bước 4. Chỉnh nóng, không cần khởi động lại:**

```bash
ros2 param set /global_costmap/global_costmap inflation_layer.inflation_radius 0.25
ros2 param set /controller_server FollowPath.desired_linear_vel 0.2
```

Nhìn RViz đổi ngay. Ưng rồi thì chép số vào YAML, vì `param set` mất khi tắt.

**Bước 5. Ghi bảng của riêng bạn.** Mỗi lần thử một dòng: đổi gì, từ mấy sang mấy, thời gian tới đích, số lần phục hồi. Đổi hai thứ cùng lúc là mất công cả hai.

## 17.2.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Xe quệt cạnh cửa bằng bánh | Footprint đo theo thân, quên bánh | Tính lại như phần 1 |
| Khe rộng hơn xe mà "không có đường" | Footprint quá rộng, hoặc tường trong bản đồ bị dày | Bảng ở Bước 3; vẽ lại bản đồ với LiDAR ít nhiễu |
| Xe đi sát tường | `inflation_radius` quá nhỏ hoặc `cost_scaling_factor` quá lớn | 0.45 và 4 là chỗ bắt đầu |
| Xe đứng giữa phòng trống, báo va chạm | LiDAR thấy chính thân xe, hoặc thấy sàn vì lắp nghiêng | Tăng `obstacle_min_range`, sửa giá lắp |
| Vật đã dời đi mà vết vẫn còn trên costmap | Tia laser không đi xuyên qua chỗ đó để xóa | `clearing: true`, `raytrace_max_range` ≥ `obstacle_max_range` |
| Tới đích rồi vẫn xoay qua xoay lại | `yaw_goal_tolerance` nhỏ hơn sai số góc của AMCL | Tăng lên 0.2 rad |
| `Control loop missed its desired rate` | Máy đuối | Giảm `controller_frequency` xuống 10, thu nhỏ local costmap |

## 17.2.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Xe của bạn tròn, bán kính 0.18 m, cửa hẹp nhất 0.75 m. Chọn <code>robot_radius</code> và <code>inflation_radius</code>.</summary>

`robot_radius: 0.19` (thêm 1 cm), `inflation_radius: 0.37` (nửa cửa). Xe tròn thì dùng `robot_radius`, đừng dùng `footprint` nhiều cạnh: tính nhanh hơn. Kiểm tra lọt cửa: \(0.75-0.38=0.37\) m, hơn 3 ô lưới, đạt.
</details>

<details markdown="1">
<summary>2. Đặt <code>desired_linear_vel: 0.6</code> trong khi controller bánh giới hạn 0.4. Chuyện gì xảy ra ở khúc cua?</summary>

RPP tính \(\omega=v\kappa\) với \(v=0.6\), nhưng bánh chỉ cho \(v=0.4\) mà vẫn quay \(\omega\) của 0.6. Độ cong thật bằng \(\frac{0.6}{0.4}=1.5\) lần mong muốn: xe cua gắt hơn đường vẽ, lệch vào trong.
</details>

<details markdown="1">
<summary>3. Bài tập: viết footprint cho xe của bạn chỉ bằng thước dây, rồi kiểm tra bằng RViz.</summary>

Đo từ **điểm giữa hai bánh chủ động** tới mép trước, sau, trái, phải xa nhất (kể cả bánh, ốc, dây). Bật Display *Polygon* với topic `/local_costmap/published_footprint` trong RViz. Khung phải bao kín mô hình xe. Mô hình thò ra ngoài khung ở đâu là quệt ở đó.
</details>
