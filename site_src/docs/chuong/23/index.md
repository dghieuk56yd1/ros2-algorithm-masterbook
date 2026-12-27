# Chương 23. Nhiều robot và người đi lại

Từ một robot sang nhiều thứ cùng di chuyển: người đi lại, robot khác. Ba bài đầu theo một mạch: **biết** ai đang đi đâu, **lập lịch** cho cả đội khi có trung tâm điều phối, và **tự né** khi không có trung tâm. Bài cuối là phần dây nối: hai robot trên cùng một mạng ROS 2 mà không nghe nhầm lệnh của nhau.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Muốn dùng Kalman để theo một người đi bộ thì cần gì?"
    Một mô hình chuyển động (thường là vận tốc không đổi) và phép đo vị trí. Quên thì xem lại [bài 13.3](../../bai/kalman.md).

??? question "Thêm chiều thời gian vào A\* để làm gì?"
    Để tránh robot khác: ô trống lúc này có thể bị chiếm ở bước sau. Quên thì xem lại [bài 15.2](../../bai/tim-duong-do-thi.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
