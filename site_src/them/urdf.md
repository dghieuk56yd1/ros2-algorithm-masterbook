# Làm thêm: đọc URDF như đọc bản vẽ

Trước khi tự viết ở bài sau, tập đọc. Đây là một tay gắp hai khớp, viết thiếu phần hình cho gọn:

```xml
<robot name="reader">
  <link name="base"/>  <link name="arm"/>  <link name="tip"/>  <link name="camera"/>
  <joint name="shoulder" type="revolute">
    <parent link="base"/> <child link="arm"/>
    <origin xyz="0 0 0.10"/> <axis xyz="0 0 1"/> <limit lower="-1.57" upper="1.57" effort="2" velocity="3"/>
  </joint>
  <joint name="slide" type="prismatic">
    <parent link="arm"/> <child link="tip"/>
    <origin xyz="0.20 0 0"/> <axis xyz="1 0 0"/> <limit lower="0" upper="0.15" effort="5" velocity="0.2"/>
  </joint>
  <joint name="camera_mount" type="fixed">
    <parent link="tip"/> <child link="camera"/> <origin xyz="0 0 0.05" rpy="0 0.5236 0"/>
  </joint>
</robot>
```

Làm bốn việc, trên giấy:

1. **Vẽ cây.** Khung nào là gốc? Mỗi khung có đúng một cha không?
2. **Đếm.** Mấy cạnh lên `/tf_static`, mấy cạnh lên `/tf`?
3. **Tính.** `shoulder` = 90°, `slide` = 0.10 m. `camera` ở đâu so với `base`?
4. **Nhìn.** Trục \(x\) của camera chỉ đi đâu?

??? question "Lời giải"
    1. `base → arm → tip → camera`. Gốc là `base`, vì nó là khung duy nhất không làm `child` của ai.
    2. Một cạnh tĩnh (`camera_mount`), hai cạnh động.
    3. Đi từ gốc ra. Khớp vai đưa lên 0.10 m rồi quay 90° quanh \(z\). Từ đó, "ra trước theo \(x\) của tay" trở thành "theo \(y\) của base". Tay dài \(0.20+0.10=0.30\) m. Camera cao thêm 0.05 m:

        \[
        \mathbf p=(0,\ 0.30,\ 0.10+0.05)=(0,\ 0.30,\ 0.15)\ \text{m}
        \]

    4. `rpy="0 0.5236 0"` là quay +30° quanh \(y\). Theo quy tắc bàn tay phải, quay dương quanh \(y\) đưa trục \(x\) **chúc xuống**. Vậy camera nhìn ra xa vai và chúc xuống 30°. Muốn ngẩng lên thì dấu âm.

    Kiểm bằng máy: lưu thành `reader.urdf`, chạy `ros2 launch urdf_tutorial display.launch.py model:=reader.urdf` rồi kéo hai thanh trượt, và hỏi `ros2 run tf2_ros tf2_echo base camera`.

??? question "Bài tập. Đổi trục `1 0 0` của `slide` thành `0 1 0` thì `camera` ở đâu, với cùng hai giá trị khớp?"
    Trục trượt giờ là \(y\) của tay, sau khi quay 90° thành \(-x\) của base. Phần cố định 0.20 m không đổi hướng. Kết quả: \((-0.10,\ 0.20,\ 0.15)\) m.

    Một chữ số trong `axis` dời camera 14 cm. Vì vậy bước kiểm tra sau mỗi khớp mới là: kéo thanh trượt và **nhìn hướng nó chạy**.
