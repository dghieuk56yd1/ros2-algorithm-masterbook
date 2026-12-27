# Làm thêm: mười phút với con rùa

`turtlesim` là một cửa sổ có con rùa, nhưng nói chuyện bằng đúng những topic mà robot thật dùng: nhận `cmd_vel`, phát `pose`. Làm sai không hỏng gì.

```bash
sudo apt install ros-humble-turtlesim
ros2 run turtlesim turtlesim_node          # terminal 1, để yên đó
```

**Bước 1. Hỏi nó có gì.** Luôn bắt đầu bằng câu này với bất kỳ node lạ nào:

```text
$ ros2 topic list -t
/turtle1/cmd_vel [geometry_msgs/msg/Twist]
/turtle1/color_sensor [turtlesim/msg/Color]
/turtle1/pose [turtlesim/msg/Pose]
$ ros2 topic hz /turtle1/pose
average rate: 62.503
$ ros2 topic echo --once /turtle1/pose
x: 5.544444561004639
y: 5.544444561004639
theta: 0.0
linear_velocity: 0.0
angular_velocity: 0.0
```

62.5 Hz là vì vòng lặp của nó chạy mỗi 16 ms. Con rùa đứng giữa sân rộng 11 đơn vị, coi mỗi đơn vị là 1 m.

**Bước 2. Một lệnh duy nhất.**

```bash
ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 2.0}}'
```

Ra lệnh 2 m/s. Đo được: \(x\) từ 5.544 tới **7.560**, tức đi 2.016 m rồi tự dừng. Suy ra con rùa giữ lệnh cuối trong **khoảng 1 giây**: \(2.016/2=1.008\) s. Đây là khóa an toàn khi mất liên lạc. Xe trong sách cũng có, chỉ khác số: 0.5 s. Vì thế muốn robot chạy đều thì phải phát lệnh **liên tục**, không phải một lần.

**Bước 3. Vẽ vòng tròn, đoán trước bán kính.** Xe vừa tiến với \(v\) vừa quay với \(\omega\) thì đi theo cung tròn bán kính \(R=v/\omega=2.0/1.0=2\) m.

```bash
ros2 topic echo --csv /turtle1/pose > c.csv &          # ghi lại, mỗi message một dòng
ros2 topic pub -r 10 -t 80 /turtle1/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 2.0}, angular: {z: 1.0}}'
kill %1
```

Tìm số nhỏ nhất và lớn nhất ở cột \(x\) và \(y\):

| | Nhỏ nhất | Lớn nhất | Bề rộng |
| --- | --- | --- | --- |
| \(x\) | 3.528 | 7.528 | 4.000 |
| \(y\) | 5.544 | 9.544 | 4.000 |

Bề rộng 4 m, bán kính 2 m, đúng như đoán. Tâm ở \((5.53,\,7.54)\): **bên trái** chỗ xuất phát, vì \(\omega>0\) là quay trái.

??? question "Bài tập 1. Muốn vòng tròn bán kính 1.5 m mà vẫn đi 2 m/s. Gửi gì? Đi hết một vòng mất bao lâu?"
    \(\omega=v/R=2/1.5=1.333\) rad/s. Một vòng: \(2\pi/1.333=4.71\) s. Kiểm tra cách khác: chu vi \(2\pi\times1.5=9.42\) m, chia cho 2 m/s, cũng ra 4.71 s.

??? question "Bài tập 2. Gửi 80 lệnh ở 10 Hz thì rùa đi bao lâu? 8 giây hay 9 giây?"
    Khoảng 9 giây. Lệnh cuối gửi ở giây thứ 7.9, rồi con rùa giữ nó thêm khoảng 1 giây. Quên phần đuôi này là lý do robot luôn dừng **quá** vạch một chút khi điều khiển bằng thời gian. Muốn dừng ngay thì gửi thêm một lệnh vận tốc 0.

??? question "Bài tập 3. Đẩy rùa vào tường. Topic `pose` báo gì, và terminal 1 in gì?"
    `pose` đứng lại ở mép sân dù `linear_velocity` vẫn là 2.0: đó là vận tốc **được ra lệnh**, không phải vận tốc thật. Terminal 1 in `Oh no! I hit the wall!`. Robot thật kẹt vào tường cũng vậy: lệnh vẫn có, bánh vẫn quay, chỉ có xe là đứng yên. [[bai-tap-bao-ket]] sẽ gặp lại chuyện này.
