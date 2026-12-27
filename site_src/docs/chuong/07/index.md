# Chương 7. Xe lăn thế nào: động học và odometry

Ở chương 6, Gazebo cho không bạn vị trí của xe. Xe thật thì phải tự tính. Chương này điền con số cho cạnh đầu tiên của cây TF: `odom → base_footprint`. Ta đi từ lệnh `/cmd_vel` xuống tốc độ hai bánh, rồi từ xung encoder ngược lên vị trí xe. Quan trọng không kém: vị trí đó **sai cỡ bao nhiêu**. Code gốc để đối chiếu là firmware của repo A.

Lần đọc đầu, ở mỗi bài hãy đọc *Tại sao cần*, *Hình dung*, *Ví dụ tính số* và *Tự kiểm tra* trước. Phần dẫn xuất để sau cũng được.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "\(\mathbf T_{AB}\) đổi tọa độ từ khung nào sang khung nào?"
    Từ \(B\) sang \(A\): chỉ số thứ hai là khung của điểm đưa vào. Quên thì xem lại [bài 5.1](../../bai/so3-se3.md).

??? question "TF cần hai tên khung và một thứ nữa. Thứ gì?"
    Mốc giờ. Xe đang chạy nên phép đổi khung thay đổi theo thời gian. Quên thì xem lại [bài 5.2](../../bai/tf2.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
