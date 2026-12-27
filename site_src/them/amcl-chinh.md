# Làm thêm: làm cho xe lạc, rồi cứu nó

Đọc về "xe bị bế đi" thì dễ gật đầu. Làm một lần rồi sẽ không bao giờ tin mù quáng vào `/amcl_pose` nữa. Cần [[nav2-kien-truc]] để bật Nav2; nếu đang học lần đầu, quay lại đây sau khi xong bài đó.

**Bước 1.** Bật mô phỏng và Nav2 trên bản đồ có sẵn. Xe đứng ở gốc bản đồ, AMCL báo \((0,0)\). Đúng.

**Bước 2. Nói dối nó.** Bảo rằng xe đang ở phòng bên kia, \((5.0, 0.6)\), như khi bấm nhầm *2D Pose Estimate*:

```bash
ros2 topic pub -1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 5.0, y: 0.6}, orientation: {w: 1.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.07]}}"
```

**Bước 3. Cho xe quay một vòng tại chỗ** để AMCL có dữ liệu mà sửa, rồi xem nó nghĩ gì. Đáp số thật vẫn là \((0,0)\):

| | \(x\) (m) | \(y\) (m) | \(\sigma_x\) | \(\sigma_y\) |
| --- | --- | --- | --- | --- |
| AMCL báo | 3.96 | 0.14 | **0.08** | 0.22 |

Sai **4 mét**, mà tự tin tới 8 cm. Mọi hạt đều nằm trong phòng sai, nên bộ lọc chọn chỗ khớp nhất **trong phòng sai**. Độ lệch chuẩn nhỏ chỉ nói "các hạt đồng ý với nhau", không nói "các hạt đúng".

**Bước 4. Cứu.** Rải lại hạt khắp bản đồ, rồi quay thêm một vòng:

```bash
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty
```

| | \(x\) (m) | \(y\) (m) |
| --- | --- | --- |
| AMCL báo | 0.04 | 0.01 |

Về đúng chỗ, lệch 4 cm. Đây là một lần chạy, trong căn hộ có các phòng khác nhau rõ rệt. Ở hành lang dài với những cánh cửa giống hệt, nó có thể hội tụ vào cánh cửa sai.

**Vậy làm sao biết xe đang lạc**, khi `covariance` không nói? Hỏi thẳng câu này: *vòng quét có nằm trên tường không?* Đổi từng điểm quét sang khung `map`, đếm tỉ lệ điểm rơi trong vòng 10 cm quanh một ô tường. Xe đúng chỗ thì thường trên 80 %; xe lạc thì thấp hẳn. Con số đó làm được một mục rất đáng giá trong node chẩn đoán của [[chan-doan]].

??? question "Bài tập 1. Vì sao ở Bước 3 chỉ quay chứ không cho xe chạy bằng Nav2?"
    Nav2 lập đường từ chỗ AMCL **nói**. Nó sẽ lái theo một đường hợp lệ trong phòng sai, tức là lao vào tường của phòng thật. Lớp vật cản cục bộ có thể chặn kịp, nhưng đừng dựa vào nó. Quay tại chỗ gần như không cần khoảng trống.

??? question "Bài tập 2. Viết hàm tính tỉ lệ điểm quét nằm trên tường, từ mảng khoảng cách tới tường có sẵn."
    Dùng biến đổi khoảng cách của [[bien-doi-khoang-cach]], tính một lần khi nhận bản đồ:

    ```python
    def on_wall(points, wall_distance, origin, res, near=0.10):
        """Share of the scan points (N x 2, frame map) that lie within `near` metres of a wall."""
        j, i = ((points - origin) / res).astype(int).T
        h, w = wall_distance.shape
        inside = (i >= 0) & (i < h) & (j >= 0) & (j < w)
        return (wall_distance[i[inside], j[inside]] <= near).mean() if inside.any() else 0.0
    ```

    Người và đồ mới kê làm tỉ lệ giảm mà xe không lạc. Vì vậy báo động khi nó thấp **liên tục** vài giây, không phải ở một vòng quét.
