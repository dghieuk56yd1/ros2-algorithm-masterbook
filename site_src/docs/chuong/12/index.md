# Chương 12. Định vị trên bản đồ có sẵn

Odometry trôi dần, còn LiDAR chỉ biết khoảng cách quanh xe. Ghép cả hai với bản đồ ở chương 11 thì tìm lại được vị trí thật. Cách làm: thả hàng trăm "bản sao" của xe lên bản đồ, cho từng bản sao đi thử, chấm điểm nó theo vòng quét, giữ lại những bản giỏi. Nav2 gọi nó là **AMCL**. Đây cũng là lần đầu bạn gặp vòng lặp đi suốt phần này: **đoán, đo, sửa**.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Odometry sai 3 %. Sau 10 m, vị trí lệch cỡ nào, và nó có tự hết không?"
    Khoảng 0.3 m. Không tự hết, vì odometry không nhìn ra ngoài. Quên thì xem lại [bài 7.4](../../bai/hieu-chinh-banh.md).

??? question "Biến đổi khoảng cách cho mỗi ô biết điều gì?"
    Ô đó cách vật cản gần nhất bao xa. AMCL dùng đúng bảng này để chấm điểm. Quên thì xem lại [bài 11.3](../../bai/bien-doi-khoang-cach.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
