# Chương 11. Bản đồ lưới và khoảng cách trên đó

Vòng quét đã đúng hình. Giờ cộng dồn nhiều vòng thành một **bản đồ**. Ở đây ta giả sử đã biết xe đứng ở đâu; bài toán khó hơn để dành cho chương 14. Ngay trên bản đồ vừa vẽ, hai phép "lan sóng" đơn giản cho biết đường về đích và khoảng cách tới tường. Định vị, tìm đường và né vật đều dùng lại hai thứ đó.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Vòng quét chưa khử méo mà đem vẽ bản đồ thì trông ra sao?"
    Tường dày lên hoặc thành hai lớp, rõ nhất ở chỗ xe quay. Quên thì xem lại [bài 9.4](../../bai/khu-meo.md).

??? question "Một điểm trong `laser_frame` muốn đặt lên bản đồ thì đi qua những khung nào?"
    `laser_frame` → `base_footprint` → `odom` → `map`. Quên thì xem lại [bài 5.2](../../bai/tf2.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
