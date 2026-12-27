# Làm thêm: gọi thử cả ba loại trên con rùa

Bật `ros2 run turtlesim turtlesim_node` ở terminal 1.

**Service: đẻ thêm một con rùa.** Đầu tiên hỏi kiểu, rồi hỏi mẫu, rồi mới gọi. Ba bước này dùng được cho mọi service lạ:

```text
$ ros2 service type /spawn
turtlesim/srv/Spawn
$ ros2 interface proto turtlesim/srv/Spawn
"x: 0.0
y: 0.0
theta: 0.0
name: ''
"
$ ros2 service call /spawn turtlesim/srv/Spawn '{x: 2.0, y: 2.0, theta: 0.0, name: ban}'
response:
turtlesim.srv.Spawn_Response(name='ban')
```

Gọi **lại y hệt** lần nữa:

```text
response:
turtlesim.srv.Spawn_Response(name='')
```

Lệnh vẫn "thành công", không có dòng lỗi nào ở terminal của bạn. Lỗi nằm ở terminal 1: `A turtle named [ban] already exists`. Server chỉ báo bằng một chuỗi rỗng. Bài học: **đọc nội dung response**, và khi tự viết service thì đừng làm vậy, hãy có hai ô `success` và `message`.

**Bẫy YAML.** Đổi bút của con rùa mới:

```text
$ ros2 service call /ban/set_pen turtlesim/srv/SetPen '{r: 255, g: 80, b: 0, width: 5, off: 0}'
Failed to populate field: attribute name must be string, not 'bool'
```

Không gõ sai gì cả. Trong YAML đời cũ, `off` không phải một chữ mà là **`false`**, cũng như `on`, `yes`, `no`. Tên trường bị đọc thành giá trị đúng sai. Để trong ngoặc kép là xong: `"off": 0`. Bẫy này còn gặp trong launch file và file tham số.

**Action: giao việc rồi đổi ý.**

```text
$ ros2 action send_goal -f /ban/rotate_absolute turtlesim/action/RotateAbsolute '{theta: 1.57}'
Goal accepted with ID: 5e5c16d6efca40bf95b1bbcb8a9de76a
Feedback:
    remaining: 1.5540000200271606
...
Feedback:
    remaining: 0.018000006675720215
Result:
    delta: -1.5520000457763672
Goal finished with status: SUCCEEDED
```

Mỗi feedback bớt 0.016 rad: rùa quay 1 rad/s, mỗi nhịp 16 ms. Gửi tiếp `theta: -1.57` rồi bấm Ctrl+C khi nó mới quay một nửa:

```text
    remaining: -1.4580000638961792
Canceling goal...
```

Có thể kèm một tràng `Traceback ... generator already executing`. Trông đáng sợ nhưng đó là lỗi của công cụ dòng lệnh trong Humble, không phải của rùa. Terminal 1 in `Rotation goal canceled`: việc hủy đã tới nơi, rùa đứng lại giữa chừng. Muốn biết chắc thì hỏi bên **server**, đừng tin tiếng kêu của bên client.

**Parameter: có giới hạn.**

```text
$ ros2 param set /turtlesim background_r 200
Set parameter successful
$ ros2 param set /turtlesim background_r 300
Setting parameter failed: Parameter {background_r} doesn't comply with integer range.
$ ros2 param get /turtlesim background_r
Integer value is: 200
```

Lần đặt sai bị từ chối và giá trị cũ còn nguyên. Hỏi giới hạn trước khi đặt: `ros2 param describe /turtlesim background_r`.

??? question "Bài tập 1. Vẽ một chữ L bằng rùa mà không dùng `cmd_vel`."
    Dùng service `/turtle1/teleport_relative` (kiểu `turtlesim/srv/TeleportRelative`, hai ô `linear` và `angular`). Gọi hai lần: `{linear: 3.0, angular: -1.57}`, rồi `{linear: 1.5, angular: 1.57}`. Bút vẫn hạ nên nó vẽ. Hỏi mẫu trước bằng `ros2 interface proto`.

??? question "Bài tập 2. Vì sao quay tới một góc là action, còn dịch chuyển tức thời là service?"
    Quay mất vài giây, có tiến độ, và có thể muốn dừng giữa chừng. Dịch chuyển tức thời xong ngay trong một nhịp: không có gì để báo tiến độ, cũng không kịp hủy. Cùng một câu hỏi đó dùng cho robot của bạn: "tôi có muốn dừng việc này giữa chừng không?"
