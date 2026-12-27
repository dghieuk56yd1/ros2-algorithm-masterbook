# Làm thêm: chạy một hình vuông

Bài kiểm tra odometry kinh điển: đi một hình vuông, về chỗ cũ, xem lệch bao nhiêu. Chương trình `square` làm việc đó **chỉ bằng odometry**, không nhìn LiDAR.

**Phần nghĩ**, tách riêng để test được. Muốn dừng đúng chỗ thì phải giảm tốc từ trước. Quãng đường phanh là \(d=v^2/2a\), nên ở cách đích \(d\) thì chỉ được chạy tối đa \(v=\sqrt{2ad}\):

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/square.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/square.py:logic"
```

`least` để xe không bò chậm mãi mà không bao giờ tới: \(\sqrt{2ad}\) về 0 khi \(d\) về 0.

**Phần ROS 2:**

```python title="docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/square.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_apps/my_robot_apps/square.py:node"
```

Trong `forward`, xe vẫn chỉnh hướng (`2.0 * wrap(...)`) khi đang đi thẳng. Bỏ dòng đó thì sai số góc nhỏ ở mỗi lần quay sẽ cộng dồn.

**Chạy:**

```bash
ros2 launch my_robot_bringup sim.launch.py drive:=control
ros2 run my_robot_apps square --ros-args -p use_sim_time:=true
ign model -m my_robot -p                        # vị trí thật trong mô phỏng
```

```text
odometry says: +0.000 m, -0.000 m, +0.06 deg from the start
```

Vị trí thật trước và sau: \((-2.1855,-0.8622)\) và \((-2.1854,-0.8625)\) m. Lệch 0.3 mm sau 4 m.

**Đừng mừng vội.** Con số này đẹp vì mô phỏng dùng đúng \(r\) và \(L\) mà bộ điều khiển tin. "Odometry nói mình đã về chỗ cũ" thì **luôn** đúng, vì chương trình lái cho tới khi odometry nói thế. Câu hỏi thật là: thước dây nói gì? [[hieu-chinh-banh]] làm sai \(L\) đi 5 % rồi chạy lại đúng hình vuông này.

??? question "Bài tập 1. Trên xe thật, dùng thước và phấn thì đo được những gì, và ghi thế nào?"
    Đánh dấu hai điểm trên sàn dưới thân xe (mũi và đuôi), để đo được cả vị trí lẫn góc. Chạy, đánh dấu lại. Ghi \((\Delta x,\Delta y,\Delta\theta)\) trong khung lúc xuất phát. Lặp 5 lần theo chiều trái, 5 lần theo chiều phải. Trung bình của mỗi nhóm nói về sai số **hệ thống** (sửa được bằng \(r\), \(L\)); độ tản trong nhóm nói về sai số **ngẫu nhiên** (chỉ mô tả được bằng covariance, [[covariance-odometry]]).

??? question "Bài tập 2. `turn` dừng khi còn 0.004 rad. Bốn góc cộng lại thì tệ nhất lệch ngang bao nhiêu sau cạnh cuối 1 m, nếu `forward` không chỉnh hướng?"
    Tệ nhất \(4\times0.004=0.016\) rad, sau 1 m là 16 mm. Có chỉnh hướng thì sai số không cộng dồn vì mỗi cạnh nhắm theo góc **tuyệt đối** `yaw0 + k·90°`, không phải "góc hiện tại cộng 90°".
