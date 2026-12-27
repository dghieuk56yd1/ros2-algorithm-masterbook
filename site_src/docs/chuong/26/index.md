# Chương 26. Nối MuJoCo với ROS 2

<p>SLAM Toolbox của repo A không biết và không cần biết phía sau <code>/scan</code> là LDS-006 hay <code>mj_multiRay</code>. Chương này biến một file MJCF thành thứ mà phần mềm ROS 2 có sẵn không phân biệt được với robot thật: đúng topic, đúng đơn vị, đúng frame, và quan trọng nhất là <strong>đúng mốc thời gian</strong>.</p>

Phần `ros2_control` ở đây dùng lại [bài 8.7](../../bai/ros2-control-cli.md) và [bài 8.8](../../bai/ros2-control-xe.md).

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Vì sao mốc giờ của `/scan` phải là lúc đo, không phải lúc nhận?"
    TF được tra theo mốc đó. Giờ nhận đã cộng thêm trễ đường truyền, nên điểm bị đặt sai chỗ khi xe đang chạy. Quên thì xem lại [bài 9.3](../../bai/moc-thoi-gian.md).

??? question "Publisher best effort, subscriber đòi reliable. Có nối được không?"
    Không. Chiều ngược lại thì được. Quên thì xem lại [bài 4.2](../../bai/qos.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
