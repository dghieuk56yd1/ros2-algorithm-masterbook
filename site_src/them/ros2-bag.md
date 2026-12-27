# Làm thêm: phát lại lệnh, hay phát lại dữ liệu?

Bag ghi được cả hai: **lệnh** (`cmd_vel`) và **kết quả** (`pose`). Phát lại hai thứ đó khác nhau một trời một vực, và con rùa cho thấy điều đó trong năm phút.

**Bước 1. Một chương trình lái hình vuông chỉ bằng đồng hồ:** tiến 1 giây ở 2 m/s, quay 1 giây ở 90°/s, bốn lần. Lưu thành `square.py`:

```python
import math

import rclpy
from geometry_msgs.msg import Twist

rclpy.init()
node = rclpy.create_node("square")
pub = node.create_publisher(Twist, "/turtle1/cmd_vel", 10)
plan = ([(2.0, 0.0)] * 20 + [(0.0, math.pi / 2)] * 20) * 4 + [(0.0, 0.0)]


def tick():
    if pub.get_subscription_count() < 2:        # wait for the turtle and for the bag
        return
    if not plan:
        raise SystemExit
    msg = Twist()
    msg.linear.x, msg.angular.z = plan.pop(0)
    pub.publish(msg)


node.create_timer(0.05, tick)
rclpy.spin(node)
```

**Bước 2. Ghi.**

```bash
ros2 run turtlesim turtlesim_node                              # terminal 1
ros2 bag record -o rua1 /turtle1/cmd_vel /turtle1/pose         # terminal 2, Ctrl+C khi rùa dừng
python3 square.py                                              # terminal 3
```

```text
$ ros2 bag info rua1
Topic: /turtle1/cmd_vel | Type: geometry_msgs/msg/Twist | Count: 161
Topic: /turtle1/pose | Type: turtlesim/msg/Pose | Count: 1047
```

161 lệnh, đủ cả: \(4\times40+1\). Rùa **không** về đúng chỗ cũ: \((5.595,\,5.496)\) thay vì \((5.544,\,5.544)\), hướng 2.9°. Lái bằng đồng hồ là vậy, kể cả trong một thế giới không có ma sát: lệnh tới sớm hay muộn một nhịp 16 ms là lệch.

**Bước 3. Phát lại lệnh.** Đưa rùa về chỗ cũ, rồi:

```bash
ros2 service call /reset std_srvs/srv/Empty
ros2 bag play rua1 --topics /turtle1/cmd_vel
```

| Phát | Điểm cuối | Hình vẽ ra |
| --- | --- | --- |
| Lần đầu, chương trình lái | (5.595, 5.496), 2.9° | hình vuông 2 m |
| Lại lần 1, `-r 1` | (5.595, 5.496), 2.9° | y hệt |
| Lại lần 2, `-r 1` | (5.595, 5.496), 2.9° | y hệt |
| Chậm một nửa, `-r 0.5` | (5.544, 5.544), 0.0° | **không còn là hình vuông** |

Dòng cuối là cái bẫy. Phát chậm một nửa thì mỗi lệnh kéo dài gấp đôi: rùa đi thẳng 4 m thay vì 2 m, quay 180° thay vì 90°. Nó chạy tới chạy lui trên một đoạn thẳng, hai lượt, rồi về đúng chỗ. **Vận tốc không co theo thời gian.** Chỉ nhìn điểm cuối thì tưởng chạy chậm lại còn chính xác hơn!

**Kết luận:**

- Phát lại **cảm biến** (`/scan`, `/odom`, `/tf`) để gỡ lỗi thuật toán: đúng, kể cả khi đổi tốc độ, vì mọi message mang theo giờ của nó.
- Phát lại **`cmd_vel`** cho robot thật: gần như luôn sai. Robot trượt, pin yếu hơn, chỗ đứng khác. Trong mô phỏng thì được, và chỉ ở `-r 1`.
- Khi phát bag cho robot đang bật, **luôn** kiểm tra trong bag có `cmd_vel` không. Có người đã phát bag để xem lại bản đồ, và xe trên bàn phóng xuống đất.

??? question "Bài tập 1. Bỏ dòng `get_subscription_count` đi. Chuyện gì xảy ra?"
    Publisher vừa tạo đã phát, trong khi con rùa chưa kịp biết là có nó. Những lệnh đầu rơi mất. Lúc thử cho sách, rùa bỏ lỡ hai giây đầu, vẽ có ba cạnh, trong khi bag ghi được 160 trên 161 lệnh. Nhìn bag thì tưởng mọi thứ đều đúng.

??? question "Bài tập 2. Ghi cả `/turtle1/pose`. Phát lại cả bag thì rùa đi theo `pose` hay theo `cmd_vel`?"
    Theo `cmd_vel`. `pose` là topic rùa **phát ra**, nó không nghe. Nhưng giờ có hai nguồn cùng phát `/turtle1/pose`, là con rùa thật và bag, nên ai nghe topic đó sẽ thấy vị trí nhảy qua nhảy lại. Lọc bằng `--topics`, hoặc đổi tên bằng `-m`.
