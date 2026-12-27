# Chương 27. Từ mô phỏng ra robot thật

<p>Hệ số <span class="arithmatex">\(k_p\)</span> tốt nhất trong mô phỏng lý tưởng là 10. Thêm 120 ms trễ Wi-Fi, giới hạn ổn định tụt xuống 9.7, và robot lắc mãi không dừng. Mô phỏng không nói dối, nó chỉ không được hỏi về độ trễ. Chương này đo những thứ mô phỏng không biết, ghi chúng vào MJCF, và <strong>ngẫu nhiên hóa</strong> phần không đo được.</p>

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Ba con số nào mô tả động cơ ở bài 8.2?"
    Độ lợi \(K\), duty vừa đủ thắng ma sát \(u_0\), và hằng số thời gian \(\tau\). Quên thì xem lại [bài 8.2](../../bai/nhan-dang-dong-co.md).

??? question "Đo khoảng cách bánh **hiệu dụng** của xe bằng cách nào?"
    Cho xe quay tại chỗ một số vòng đếm được rồi so với số vòng odometry báo. Quên thì xem lại [bài 7.4](../../bai/hieu-chinh-banh.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
