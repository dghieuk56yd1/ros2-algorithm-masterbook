# Làm thêm: gọi service từ trong node

`hold` ở trên là chương trình hỏi một lần rồi thoát, nên nó được phép đứng chờ. Trong một node đang chạy thì **không**: đứng chờ là mọi callback khác đứng theo. Mẫu dưới đây gửi câu hỏi rồi làm việc khác, khi có trả lời thì một callback khác nhận.

```python
class AutoHold(Node):
    """Holds the robot when the battery is low."""

    def __init__(self):
        super().__init__("auto_hold")
        self.client = self.create_client(SetBool, "safety_gate/hold")
        self.waiting = None                                             # the question that is on its way, if any
        self.create_subscription(BatteryState, "battery", self.on_battery, qos_profile_sensor_data)

    def on_battery(self, msg):
        if msg.voltage > 10.8 or self.waiting:                          # one question at a time
            return
        if not self.client.service_is_ready():                          # a look, not a wait
            self.get_logger().warn("safety_gate is not running", throttle_duration_sec=5.0)
            return
        self.waiting = self.client.call_async(SetBool.Request(data=True))
        self.waiting.add_done_callback(self.on_answer)

    def on_answer(self, future):
        self.waiting = None
        self.get_logger().info(f"gate says: {future.result().message}")
```

Bốn điểm khác với chương trình một lần:

| Chương trình một lần | Node đang chạy |
| --- | --- |
| `wait_for_service(timeout_sec=2.0)` | `service_is_ready()`: nhìn một cái, không chờ |
| `spin_until_future_complete(...)` | `add_done_callback(...)`: để lại số điện thoại |
| gọi một lần | nhớ là đang chờ, kẻo mỗi message pin lại gửi thêm một câu hỏi |
| lỗi thì `sys.exit` | lỗi thì ghi log, **thưa thôi** (`throttle_duration_sec`) |

**Server chết khi đang chờ thì sao?** `future` không bao giờ xong, `self.waiting` kẹt mãi, và node không hỏi lại nữa. ROS 2 không tự đặt hạn cho `call_async`. Bài tập dưới đây sửa chỗ đó.

??? question "Bài tập 1. Thêm hạn 2 giây cho câu hỏi, dùng một timer."
    Ghi giờ gửi, và cho một timer chạy mỗi 0.5 giây xem lại:

    ```python
    self.asked = self.get_clock().now()              # trong on_battery, sau call_async
    self.create_timer(0.5, self.on_check)            # trong __init__

    def on_check(self):
        if self.waiting and (self.get_clock().now() - self.asked).nanoseconds > 2e9:
            self.client.remove_pending_request(self.waiting)
            self.waiting = None                       # message pin kế tiếp sẽ hỏi lại
    ```

    `remove_pending_request` không phải cho đẹp: không gọi nó thì mỗi câu hỏi mất trả lời nằm lại trong bộ nhớ mãi.

??? question "Bài tập 2. Nhiều chương trình cùng gọi `hold`. Bàn phím gọi `hold on`, rồi node pin gọi `hold off` khi pin đầy. Chuyện gì xảy ra, và sửa giao diện thế nào?"
    Xe chạy tiếp dù người vận hành muốn giữ. `SetBool` không nói **ai** đang giữ. Cách sửa: tự định nghĩa một service có thêm trường `string who` ([[tu-dinh-nghia-interface]]), và server giữ một **tập hợp** tên. Xe chỉ được thả khi tập hợp rỗng.
