# Chương 20. MoveIt 2: tay máy tự tìm đường

Chương trước trả lời "khớp nào quay bao nhiêu". Chương này trả lời câu tiếp theo: **đi tới đó bằng đường nào** để khuỷu tay không quệt tường. MoveIt 2 lo phần đường; bạn lo phần kể cho nó nghe thế giới có gì.

Nhân vật chính là tay 5 khớp có kích thước của repo C. Đi từ file trống: viết mô hình, lắp bộ điều khiển, cấu hình MoveIt, rồi cho nó gắp một khối vuông, vòng qua bức tường, đặt xuống bên kia. Tất cả chạy trên máy tính, chưa cần mua servo nào. Bài cuối là những gì phải làm thêm khi có tay thật.

![Bốn lúc: tay ở trên vật, vật được cầm, nhấc qua tường, đặt xuống](../../images/arm-pick-place.jpg)

*Đích của chương: tay tự tìm đường vòng qua bức tường.*

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "RRT tìm đường bằng cách nào khi có năm chiều?"
    Nó không vẽ bản đồ của cả không gian. Nó rải điểm ngẫu nhiên và mọc một cái cây về phía các điểm đó. Quên thì xem lại [bài 15.3](../../bai/lay-mau.md).

??? question "Có đường đi rồi, vì sao còn phải gán thời gian?"
    Đường đi chỉ nói **đi qua đâu**. Tốc độ và gia tốc của từng khớp có giới hạn, nên phải có người nói **đi lúc nào**. Quên thì xem lại [bài 15.5](../../bai/gan-thoi-gian.md).

??? question "Vì sao controller không đổi khi chuyển từ mô phỏng sang phần cứng thật?"
    Vì nó chỉ nói chuyện với các interface. Lớp dưới cùng, thứ khai trong thẻ `ros2_control`, mới là thứ được thay. Quên thì xem lại [bài 8.8](../../bai/ros2-control-xe.md).

??? question "Tay 5 khớp có tới được mọi vị trí với mọi hướng kẹp không?"
    Không. Vị trí cộng hướng là sáu điều kiện, năm khớp chỉ thỏa được năm. Quên thì xem lại [bài 19.4](../../bai/ik-giai-tich.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
