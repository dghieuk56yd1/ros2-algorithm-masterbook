# Chương 5. Hình học và khung tọa độ

Từ đây sách nói về thế giới thật. LiDAR bảo "tường cách tôi 1 m", bánh xe bảo "tôi đã đi 2 m": hai câu đó chỉ ghép được khi biết cảm biến nào gắn ở đâu. Chương này cho bạn ngôn ngữ chung là **khung tọa độ**; mọi chương sau đều dùng. Cần sin, cos và phép nhân ma trận.

Bài 5.1 và 5.2 là lý thuyết, bài 5.3 là hai node Python bạn tự gõ. Thấy phần công thức khó thì đọc lướt, làm bài 5.3, rồi quay lại.

Lượt 1 bỏ phần \(\exp\), \(\log\) ở bài 5.1. Quay lại đọc khi tới bài 13.8 hoặc 14.4.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Lệnh nào cho thấy cây khung tọa độ của một robot đang chạy?"
    `ros2 run tf2_tools view_frames`, hoặc bật TF trong RViz. Quên thì xem lại [bài 2.6](../../bai/cong-cu-xem.md).

??? question "Vì sao ngồi chờ một thứ ngay trong callback có thể làm node treo?"
    Thread đang bận chờ thì không ai chạy callback mang thứ đó về. Quên thì xem lại [bài 4.4](../../bai/executor.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
