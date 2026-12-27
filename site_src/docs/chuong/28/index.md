# Chương 28. Đưa lên xe thật và vận hành

Trong mô phỏng, đâm tường thì bấm chạy lại. Ngoài đời thì gãy LiDAR. Chương này nói về những thứ mà sách thuật toán hay bỏ qua, nhưng chiếm phần lớn thời gian khi làm robot: chọn máy tính, kiểm tra trước khi chạy, biết robot có khỏe không, bảo đảm nó dừng khi một phần mềm chết, và cài y hệt nhau ở mọi máy.

Lượt 1 học năm bài: 27.1, 27.3, 27.4, 27.5 và 27.6.

!!! danger "Chương này không thay cho một nút dừng khẩn cấp"
    Các lớp bằng phần mềm ở đây giảm số lần bạn phải bấm nút đỏ. Nút đỏ cắt nguồn động cơ vẫn phải có, và phải thử trước mọi thứ khác.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Logic an toàn nên nằm trong callback hay trong một hàm riêng?"
    Hàm riêng, không biết gì về ROS. Khi đó test được mọi trường hợp trong vài mili giây. Quên thì xem lại [bài 3.3](../../bai/cong-an-toan.md).

??? question "Ai phát `odom → base_footprint` khi xe chạy bằng `ros2_control`?"
    `diff_drive_controller`, từ tốc độ hai khớp bánh. Không node nào khác được phát cạnh đó. Quên thì xem lại [bài 8.8](../../bai/ros2-control-xe.md).

??? question "Đồng hồ ESP32 lệch laptop 0.3 giây. Dấu hiệu nào hiện ra đầu tiên?"
    Nav2 và RViz bỏ vòng quét vì mốc giờ ở tương lai hoặc quá cũ so với TF. Quên thì xem lại [bài 10.2](../../bai/dong-bo-gio.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
