# Chương 17. Nav2 từ đầu đến cuối

Bạn đã biết từng mảnh: AMCL cho vị trí, costmap cho chỗ được đi, A\* cho đường, bộ bám đường cho lệnh bánh. Nav2 là **khung** ráp chúng lại. Chương này bật khung đó lên trên chiếc xe của chương 6, trên bản đồ bạn đã vẽ ở chương 14.

Điều khác với đa số hướng dẫn trên mạng: ở đây bạn không chép file 300 dòng rồi cầu may. Mỗi tham số quan trọng đều tính ra từ kích thước và tốc độ của xe.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "AMCL phát ra cạnh TF nào, và vì sao không phải `map → base_link`?"
    `map → odom`. Khung `odom` đã có cha con với `base_footprint` do odometry phát; mỗi khung chỉ có một cha nên AMCL sửa ở tầng trên. Quên thì xem lại [bài 12.4](../../bai/amcl-chinh.md).

??? question "`inflation_radius` nhỏ hơn bán kính ngoại tiếp của xe thì chuyện gì xảy ra?"
    Ô ngay ngoài tường có chi phí thấp dù góc xe có thể chạm, nên đường đi ôm sát tường. Quên thì xem lại [bài 15.1](../../bai/costmap.md).

??? question "Vì sao đích của `NavigateToPose` là action chứ không phải service?"
    Việc kéo dài hàng chục giây, cần báo tiến độ và hủy được. Quên thì xem lại [bài 3.7](../../bai/viet-action.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
