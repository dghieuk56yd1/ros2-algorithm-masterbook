# Làm thêm: thay cả bộ tìm đường và bộ bám đường, rồi so bằng số

Đổi tham số xong thì tới đổi thuật toán. Nav2 cho làm việc đó mà không sửa dòng code nào: mỗi thuật toán là một plugin, tên plugin là một dòng trong YAML. Câu hỏi còn lại là đổi có **đáng** không, và câu đó chỉ trả lời được bằng số.

### Thí nghiệm A. Ba bộ tìm đường, cùng một đích

`planner_server` nạp được nhiều planner cùng lúc, mỗi cái một tên. File `planners.yaml` thêm hai cái vào bên cạnh NavFn:

```yaml title="docs/scripts/my_robot_ws/src/my_robot_bringup/config/planners.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/config/planners.yaml"
```

Lúc gửi yêu cầu thì nói tên planner. Chương trình `plans` hỏi từng cái năm lần, xe không chạy mét nào:

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/plans.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/plans.py:ask"
```

```bash
ros2 launch my_robot_bringup nav.launch.py \
  more:=$(ros2 pkg prefix --share my_robot_bringup)/config/planners.yaml
ros2 run my_robot_apps plans --ros-args -p use_sim_time:=true
```

Từ phòng khách \((0,0)\) tới bếp \((5.4,3.2)\):

| Planner | Thuật toán | Thời gian | Dài | Tổng góc rẽ | Gần tường nhất |
| --- | --- | --- | --- | --- | --- |
| NavFn | Dijkstra trên lưới | dưới 2 ms | 7.07 m | **1751°** | 0.42 m |
| Smac 2D | A\* 8 hướng có tính chi phí | 4 ms | 6.80 m | 165° | 0.43 m |
| Smac Hybrid | A\* trên \((x,y,\theta)\), bán kính quay 0.4 m | 10 ms | 6.99 m | 274° | 0.24 m |

Thời gian đo bằng đồng hồ mô phỏng, mỗi nhịp 2 ms, nên đừng đọc kỹ hơn thế. Đọc bảng:

- **1751° là gì?** Gần năm vòng tròn, trên một quãng đường chỉ có hai khúc cua. NavFn vẽ đường có răng cưa rất nhỏ. Mắt nhìn trong RViz không thấy, nhưng bộ bám đường nào lấy hướng từ hai điểm liền nhau sẽ thấy, và lắc theo. RPP ngắm một điểm cách 0.4 m nên răng cưa bị bỏ qua. Đó là lý do cặp NavFn và RPP chạy ổn với nhau.
- **Hybrid đi gần tường hơn.** Nó phải giữ bán kính quay 0.4 m, không được xoay tại chỗ, nên lượn rộng ở cửa. Xe hai bánh xoay tại chỗ được, nên ràng buộc đó chẳng mua được gì: chọn Hybrid cho xe có tay lái như ô tô.
- Cả ba đều xong trong khoảng 10 ms, trong khi đường chỉ vẽ lại mỗi giây một lần. Căn hộ 48 m² thì **tốc độ planner không phải lý do để chọn**. Kho 5000 m² thì khác.

Rồi vặn thử một núm và xem ai nhạy hơn:

| `inflation_radius` | NavFn: dài, cách tường | Smac 2D | Hybrid |
| --- | --- | --- | --- |
| 0.20 | 6.64 m, 0.22 m | 6.56 m, 0.17 m | 6.65 m, 0.16 m |
| 0.45 | 7.07 m, 0.42 m | 6.80 m, 0.43 m | 6.99 m, 0.24 m |
| 0.70 | 7.09 m, 0.44 m | 6.81 m, 0.38 m | 7.22 m, 0.28 m |

Tham số ở costmap ảnh hưởng tới **cả ba** planner, và nhiều hơn là đổi planner. Chỉnh costmap trước, đổi thuật toán sau.

### Thí nghiệm B. Hai bộ bám đường, chín chuyến mỗi bộ

Lần này xe chạy thật. `baseline` đi vòng ba điểm (sofa, bếp, phòng ngủ), ba vòng, ghi mỗi chuyến một dòng CSV. Bộ đo chỉ là ba callback:

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/baseline.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/baseline.py:meter"
```

```bash
ros2 run my_robot_apps baseline --ros-args -p use_sim_time:=true -p file:=rpp.csv
# tắt nav.launch.py, bật lại với more:=.../config/controller_dwb.yaml, rồi:
ros2 run my_robot_apps baseline --ros-args -p use_sim_time:=true -p file:=dwb.csv
```

Hai file dùng **cùng** giới hạn tốc độ và gia tốc, nếu không thì chỉ là so hai con số tốc độ. Số giữa của ba vòng:

| | RPP | DWB |
| --- | --- | --- |
| Tới đích | 9/9 | 9/9 |
| Tới sofa, khoảng 9.2 m | 34.0 s | 37.2 s |
| Tới bếp, khoảng 6.0 m | 24.3 s | 26.4 s |
| Tới phòng ngủ, khoảng 4.2 m | 23.5 s | 23.4 s |
| Lúc gần vật nhất (tia laser ngắn nhất) | 0.41 m | 0.36 m |
| Độ giật của lệnh quay (trung vị) | 0.015 rad/s | 0.030 rad/s |

Trong căn hộ không có người đi lại, RPP nhanh hơn một chút, êm gấp đôi và ít tham số hơn nhiều. Sách giữ RPP. DWB đáng giá khi có vật bất ngờ trên đường: nó tự lách, còn RPP dừng chờ đường mới ([[bam-duong]]).

**Vì sao lấy số giữa, không lấy trung bình?** Một chuyến DWB dài 1.4 m tốn 32 s, trong khi hôm khác chạy y hệt chỉ 8.4 s: lúc đó máy tính đang bận việc khác. Trung bình bị một chuyến như vậy kéo lệch, số giữa thì không. Và nếu không có cột ghi từng chuyến thì bạn chẳng bao giờ biết có chuyến đó.

### Thí nghiệm C. Khi plugin nạp được mà vẫn sai

Thử bộ thứ ba, MPPI, cài từ RoboStack. Log sạch, node `active`, tần số đúng. Gửi một đích **thẳng trước mặt 1.6 m**: xe **đi lùi** 1.3 m với 0.05 m/s, rồi kẹt vì sát tường sau. Thay bằng đúng bộ tham số mặc định của Nav2: vẫn lùi, 1.5 m.

Tham số nào làm xe lùi khi đích ở trước mặt? Không có cái nào. Khi **cả hai** bộ tham số cho cùng một kiểu sai thì hãy nghi file chương trình, không phải YAML. Bản RoboStack được dựng với thư viện `xtensor` 0.28, còn Ubuntu 22.04 dùng 0.23. Cùng mã nguồn, khác thư viện, khác hành vi.

Quy trình rút ra, cho mọi plugin mới:

1. Một đường **thẳng, trống, ngắn** trước. Đừng thử lần đầu ở khúc cua có vật cản.
2. Sai thì quay về **tham số mặc định**. Vẫn sai thì không phải lỗi chỉnh.
3. Đổi cách cài (apt, tự build, Docker) trước khi ngồi chỉnh trọng số cả buổi tối.

File `controller_mppi.yaml` của sách dành cho bản apt trên Ubuntu. Sách **chưa** chạy được nó trong căn hộ này, nên hãy làm bước 1 trước.

??? question "Bài tập 1. Đổi tốc độ thành 0.35 m/s và tầm ngắm thành 0.3 m. Bạn đoán cột nào của bảng B xấu đi? Chạy `baseline` để kiểm tra."
    Ngắm gần hơn thì xe bám sát đường răng cưa của NavFn hơn, nên **độ giật** tăng trước tiên. Thời gian giảm ít hơn bạn nghĩ, vì phần lớn thời gian mất ở cửa và lúc xoay tới hướng đích. Nhớ sửa cả `velocity_smoother` nếu vượt 0.35 m/s: ba tầng tốc độ phải lồng vào nhau.

??? question "Bài tập 2. Ba vòng có đủ để nói \(24.3\) s nhanh hơn \(26.4\) s không?"
    Ba chuyến bếp của RPP: 24.8, 23.8, 24.3. Của DWB: 27.9, 26.2, 26.4. Chuyến **chậm nhất** của RPP vẫn nhanh hơn chuyến **nhanh nhất** của DWB. Nếu hai bộ như nhau thì khả năng xảy ra cách xếp đó là \(1/\binom{6}{3}=1/20\). Đủ để tin tạm. Còn phòng ngủ (23.5 so với 23.4) thì không nói được gì, chạy thêm vòng cũng chưa chắc.
