# Làm thêm: để xe tự lau căn hộ

Lần này cắt mảnh, sắp thứ tự và chạy thật trong Gazebo, trên bản đồ đã lưu ở [[slam-thuc-hanh]]. Chương trình ghi lại xe đã đi qua đâu và tự chấm điểm: **bao nhiêu phần trăm sàn đã được chổi quét**.

**Xếp luống.** Trên bản đồ thật, cắt mảnh kiểu lý thuyết sinh ra rất nhiều mảnh vụn. Cách đơn giản hơn: kéo luống trên từng hàng, gặp vật thì ngắt thành hai luống, rồi luôn chọn luống có đầu **gần nhất** tính theo wavefront.

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/grid.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/grid.py:strips"
```

**Hai kiểu đi, hai công cụ.** Tới đầu luống thì nhờ Nav2 tìm đường (`goToPose`). Trong luống thì **không** tìm đường nữa: đưa thẳng cho bộ bám đường một đoạn thẳng, vì đi thẳng mới là quét:

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/clean.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/clean.py:line"
```

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/clean.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/clean.py:main"
```

**Chạy:**

```bash
ros2 launch my_robot_bringup all.launch.py                                   # terminal 1, đợi Nav2 active
ros2 run my_robot_apps clean --ros-args -p use_sim_time:=true                # terminal 2
```

**Ba lần chạy, mỗi lần sửa một điều.** Chổi 30 cm, cùng căn hộ:

| Lần | Tâm xe cách tường | Luống chồng nhau | Số luống | Luống hỏng | Phủ | Thời gian |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | 22 cm | 0 | 45 | 8 | 81 % | 978 s |
| 2 | 27 cm | 0 | 45 | 2 | 85 % | 787 s |
| 3 | 27 cm | 15 % | 52 | **0** | **94 %** | 988 s |

*Phần trăm tính trên phần sàn mà tâm xe đứng được: 28.0 m² ở lần 1, 25.2 m² ở lần 2 và 3. Đổi ra mét vuông: 22.7, 21.4 và 23.7 m². So hai lần 1 và 2 bằng phần trăm mà quên điều này là tự lừa mình: lần 2 phủ **ít sàn hơn** lần 1, chỉ là nó không cố vào những chỗ xe không vào nổi.*

**Lần 1 hỏng vì sao?** Góc thân xe xa nhất cách tâm quay \(\sqrt{0.17^2+0.13^2}=0.214\) m, theo `footprint` trong `nav2.yaml`. Giữ tâm cách tường 22 cm thì quay tại chỗ chỉ còn dư **6 mm**, trong khi một ô bản đồ đã là 5 cm. Bộ bám đường thấy sắp quệt nên phanh lại: log có 541 dòng `detected collision ahead`, và tám luống bỏ dở. Đặt 27 cm, dư hơn một ô, thì còn hai luống hỏng.

**Lần 2 sót vì sao?** Muốn biết phải so với một chiếc xe hoàn hảo. Cho một chấm chạy đúng 45 luống đó trên giấy:

| Giả sử | Phủ |
| --- | --- |
| đi hoàn hảo từ đầu tới cuối mỗi luống | 98 % |
| dừng sớm 5 cm ở mỗi đầu | 97 % |
| dừng sớm 10 cm | 96 % |
| dừng sớm 15 cm | 92 % |
| xe thật trong mô phỏng | 85 % |

Kế hoạch tốt (98 %), nên lỗi nằm ở chỗ **thực hiện**. Dừng sớm chỉ giải thích được vài phần trăm. Phần còn lại, ta suy ra, là do lệch ngang: hai luống cách nhau đúng một bề rộng chổi thì lệch 2 cm là lộ ra một vệt 2 cm. Suy luận chỉ là suy luận, nên phải thử.

**Lần 3 thử đúng điều đó.** Kéo các luống lại gần nhau, 25 cm thay vì 30 cm, không sửa gì khác. Được 94 %. Suy luận đứng vững. Cái giá: đường dài hơn 23 % (100.9 m thay vì 82.2 m) và lâu hơn 201 giây để lau thêm 2.3 m².

Đáng nhớ hơn con số là **cách đi**: đo, so với trường hợp hoàn hảo để biết còn lại bao nhiêu chỗ cải thiện, đoán một nguyên nhân, sửa **đúng một điều**, đo lại.

??? question "Bài tập 1. Chồng 33 % (luống cách nhau 20 cm) thì được gì, mất gì? Đoán trước rồi hãy chạy."
    66 luống, 123.2 m, tức dài thêm 22 % nữa. Xe hoàn hảo đi 66 luống đó phủ 99 %, và lần 3 đã ở 94 %, nên nhiều nhất được thêm 5 %. Chạy với `-p overlap:=0.33` và so với điều bạn đoán.

??? question "Bài tập 2. Chương trình tính phủ bằng vị trí nào, và vì sao con số có thể đẹp hơn sự thật?"
    Bằng vị trí xe **tin** là mình đang ở, lấy từ TF `map → base_footprint`. AMCL lệch 4 cm thì vệt chổi thật cũng lệch 4 cm mà chương trình không biết. Trong Gazebo lấy được vị trí thật để so. Ngoài đời, rắc một lớp bột mỏng lên sàn rồi chụp ảnh từ trên cao.

??? question "Bài tập 3. Ba phòng, mà xe cứ chạy qua chạy lại giữa hai phòng. Vì sao, và sửa thế nào?"
    “Luống gần nhất” không biết gì về phòng: hết một luống cạnh cửa thì luống gần nhất có thể ở phòng bên. Cộng thêm một khoản phạt khi luống mới thuộc phòng khác, hoặc cắt mảnh theo cửa như phần lý thuyết rồi lau xong mảnh này mới sang mảnh kia.

??? question "Bài tập 4. Pin chỉ đủ 10 phút. Lau tiếp phần còn lại ở lần sau thế nào?"
    Ghi `todo` ra file mỗi khi xong một luống, và khi khởi động thì đọc lại nếu có. Đừng ghi phần trăm: thứ cần để làm tiếp là **danh sách luống còn lại**, còn phần trăm tính lại được từ đó.
