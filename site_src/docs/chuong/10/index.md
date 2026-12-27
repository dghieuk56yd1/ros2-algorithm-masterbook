# Chương 10. ESP32: đưa phần cứng lên ROS 2

Ba chương trước đều giả định dữ liệu **có mặt đúng lúc** trên laptop. Chương này trả món nợ đó: một con chip vài trăm kB RAM gửi encoder và LiDAR lên ROS 2 mà không rớt trong im lặng, không trễ lén. Xong chương này là xong "chiếc xe đầu tiên": mọi con số từ xe đều tin được.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Rớt một gói thì best effort và reliable khác nhau ở đâu?"
    Best effort bỏ luôn gói đó. Reliable gửi lại, nên những gói sau có thể phải chờ. Quên thì xem lại [bài 4.2](../../bai/qos.md).

??? question "Đo tốc độ bằng số xung chia cho \(T\). Vòng lặp dài hơn dự kiến 5 % mà vẫn chia cho \(T\) cũ thì sao?"
    Tốc độ đo sai 5 %, và PID chỉnh theo con số sai đó. Quên thì xem lại [bài 8.3](../../bai/do-toc-do.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
