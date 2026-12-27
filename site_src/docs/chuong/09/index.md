# Chương 9. LiDAR: từ byte đến vòng quét đúng

Xe đã chạy đúng lệnh nhưng vẫn mù. Chương này cho nó mắt: từ byte thô của LDS-006 tới một vòng quét đúng giờ, đúng hình. Khó nhất không phải là đọc khoảng cách, mà là biết mỗi tia được đo **lúc nào**, vì xe vẫn chạy trong khi LiDAR quay.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Xe quay 1 rad/s, LiDAR quét một vòng hết 0.2 s. Trong một vòng, xe quay bao nhiêu độ?"
    0.2 rad, khoảng 11.5°. Đó chính là độ méo phải nắn. Quên thì xem lại [bài 7.2](../../bai/odometry.md).

??? question "Hỏi TF ở một mốc giờ nằm giữa hai mẫu thì TF2 làm gì?"
    Nội suy giữa hai mẫu đó. Hỏi quá mẫu mới nhất thì nó báo lỗi, không đoán. Quên thì xem lại [bài 5.2](../../bai/tf2.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
