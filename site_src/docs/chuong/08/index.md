# Chương 8. Bánh quay đúng tốc độ: PID

Chương 7 cho biết bánh **cần** quay bao nhiêu. Động cơ thì không tự nghe lời: pin yếu, lên dốc, bánh kẹt đều làm nó chậm đi. Thứ tự ở đây là làm sạch số đo, đo động cơ, đo tốc độ, rồi mới tới PID. Bỏ ba bước đầu thì chỉ còn cách chỉnh mò.

Hai bài cuối đưa vòng điều khiển đó vào `ros2_control`, khung mà robot công nghiệp dùng: cùng một file cấu hình chạy được bánh mô phỏng lẫn bánh thật.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Xe đi thẳng 0.2 m/s, bánh bán kính 0.055 m. Bánh quay bao nhiêu rad/s?"
    \(0.2/0.055\approx3.64\) rad/s. Quên thì xem lại [bài 7.1](../../bai/dong-hoc-vi-sai.md).

??? question "Lệnh đi thẳng mà bánh phải quay chậm hơn bánh trái. Xe lệch về bên nào?"
    Bên phải: \(\omega=(v_r-v_l)/L<0\). Quên thì xem lại [bài 7.1](../../bai/dong-hoc-vi-sai.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
