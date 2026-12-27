# Chương 22. Điều khiển nâng cao

PID nhìn sai số **hiện tại** của **một** biến. Có trễ, có tải lạ, có nhiều biến dính nhau hay có vùng cấm thì nó đuối. Mỗi bài ở đây chữa đúng một chỗ đó: trễ (Smith), tải (ESO), nhiều biến và ràng buộc (LQR, MPC), hệ phi tuyến (iLQR), vùng cấm (CBF).

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Đường truyền trễ thêm thì \(K_p\) lớn nhất còn dùng được thay đổi thế nào?"
    Nhỏ đi. Trễ càng dài, vòng điều khiển càng sớm lắc. Quên thì xem lại [bài 8.6](../../bai/ro-le.md).

??? question "Windup là gì?"
    Khâu tích phân cứ cộng dồn trong lúc động cơ đã hết sức, nên vừa hết kẹt là xe lao đi. Quên thì xem lại [bài 8.5](../../bai/feedforward-windup.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
