# Chương 4. Bên trong ROS 2

Ở chương 3 bạn chọn QoS và số thread theo mẫu có sẵn. Chương này mở nắp ra xem **vì sao** mẫu đó đúng, để khi message biến mất hay callback đứng im thì biết nhìn vào đâu. Bài cuối là danh sách mười lỗi hay gặp nhất, dùng mãi về sau.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Timer 10 Hz nhưng callback chạy mất 300 ms. Chuyện gì xảy ra?"
    Node chạy chậm hơn nhịp đã đặt: cứ 100 ms tới một lượt mà 300 ms mới xong một lượt. Quên thì xem lại [bài 3.2](../../bai/pub-sub-timer.md).

??? question "Hai máy cùng Wi-Fi mà không thấy topic của nhau. Kiểm tra gì trước?"
    `ping` trước, rồi tường lửa `ufw`, rồi xem multicast có đi qua được không. Quên thì xem lại [bài 1.5](../../bai/mang-robot.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Phòng tập {#phong-tap}

Dùng lại hai terminal của [chương 2](../../chuong/02/index.md): một bên chạy code của repo A, một bên chạy robot giả.

## Qua chương khi {#gate}

<!--GATE-->
