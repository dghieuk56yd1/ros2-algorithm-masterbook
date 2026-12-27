# Làm thêm: cố ý làm sai rồi tìm lại con số đúng

Hiệu chỉnh trên xe thật có cái khó: không biết đáp án. Trong mô phỏng thì biết. Ta khai sai \(L\) đi 5 %, xem triệu chứng, rồi dùng công thức của bài để tìm lại. Làm được ở đây thì tin được quy trình khi ra sàn thật.

**Bước 1. Làm sai.** Trong `controllers.yaml` đặt `wheel_separation_multiplier: 1.05`, rồi bật `sim.launch.py drive:=control`. Bộ điều khiển giờ tin \(L=0.234\) m; xe vẫn là 0.223 m.

**Bước 2. Triệu chứng.** Chạy hình vuông của [[odometry]]:

| | \(x\) (m) | \(y\) (m) | góc |
| --- | --- | --- | --- |
| Odometry nói | 0.000 | 0.000 | 0.06° |
| Thật | **0.167** | **−0.132** | **18.1°** |

Odometry không thấy gì lạ. Xe thì lệch 21 cm. Góc \(18.1°\) nói luôn nguyên nhân: xe quay bốn lần 90°, mỗi lần quá 5 %, \(360°\times0.05=18°\).

**Bước 3. Đo đúng bài.** Quay tại chỗ nhiều vòng cho sai số lớn lên, đọc cả hai góc:

```bash
ros2 topic pub -r 20 -t 250 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 1.0}}"
```

| | Góc đã quay |
| --- | --- |
| Odometry | 12.720 rad |
| Thật | 13.356 rad |

\[
L=L_{old}\,\frac{\theta_{odom}}{\theta_{true}}=0.23415\times\frac{12.720}{13.356}=0.2230\ \text{m}
\]

Ra đúng con số ban đầu.

**Đếm vòng cho đúng.** Hai vòng là 12.566 rad, nhưng `yaw` chỉ báo phần dư trong \((-\pi,\pi]\): 0.154 và 0.790 rad. Quên cộng hai vòng thì tỉ số là \(0.154/0.790=0.19\), vô lý tới mức nhận ra ngay. Trên xe thật, nhờ người đếm.

**Bước 4. Sửa và kiểm.** Ghi hệ số vào `wheel_separation_multiplier` (nhân thêm vào số đang có), chạy lại hình vuông. Trên xe thật luôn làm lại Bước 2 sau khi sửa: hiệu chỉnh mà không kiểm lại thì chưa xong.

??? question "Bài tập 1. Đi thẳng 3 m theo odometry, thước đo 2.94 m. Rồi quay 10 vòng theo odometry, thực tế 10.4 vòng. \(r\) và \(L\) đang nạp là 0.055 và 0.223. Tìm hai số mới."
    \(r=0.055\times2.94/3=0.0539\) m.

    Lần quay ghi khi vẫn còn dùng \(r\) cũ, nên phải có hệ số cuối: \(L=0.223\times\frac{10}{10.4}\times\frac{0.0539}{0.055}=0.2101\) m.

    Quên hệ số cuối thì ra 0.2144, sai 2 %: mỗi vòng lệch 7°.

??? question "Bài tập 2. Vì sao nên quay cả hai chiều rồi lấy trung bình?"
    Thảm có chiều sợi, bánh mắt trâu bị kéo lệch, sàn dốc. Những thứ đó làm một chiều quay dư, chiều kia quay thiếu, và triệt tiêu khi lấy trung bình. Hai chiều chênh nhau **nhiều** thì đừng lấy trung bình: hãy tìm nguyên nhân trước.
