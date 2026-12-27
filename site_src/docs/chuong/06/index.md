# Chương 6. Dựng thân robot và cho nó sống trong mô phỏng

Từ chương này bạn có **một chiếc xe của riêng mình**. Nó chưa có thật, nhưng lái được, nhìn được, và phát đúng những topic mà xe thật sẽ phát. Mọi thuật toán ở các chương sau đều thử được trên nó.

Thứ tự là: hiểu URDF nói gì, tự viết một chiếc xe, rút gọn bằng Xacro, xem trong RViz, rồi thả vào Gazebo và gắn cảm biến. Bài cuối tự vẽ lên RViz điều node của bạn đang nghĩ. Code đầy đủ nằm trong `docs/scripts/my_robot_ws`, nhưng hãy gõ lại ít nhất hai bài đầu.

!!! note "Chưa cần phần cứng"
    Laptop không có card đồ họa rời vẫn chạy được, chỉ chậm hơn. Bài 6.5 chỉ cách chạy Gazebo không mở cửa sổ.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Trong cây TF, một khung có được phép có hai cha không?"
    Không. Hai nguồn cùng phát cha cho một khung thì khung đó nhảy qua nhảy lại. Quên thì xem lại [bài 5.2](../../bai/tf2.md).

??? question "Node nào nên phát `/tf_static`, và phát bao nhiêu lần?"
    Node biết chỗ gắn cảm biến, phát một lần với QoS transient local, để người tới sau vẫn nhận được. Quên thì xem lại [bài 5.3](../../bai/tf2-node.md).

??? question "Đổi tham số khi bật launch file thì gõ thế nào?"
    `ros2 launch <package> <file> ten:=gia_tri`. Quên thì xem lại [bài 3.8](../../bai/viet-launch.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Ký hiệu chung {#ky-hieu-chung}

Xe mẫu của sách: bán kính bánh \(r=0.055\) m, khoảng cách hai bánh \(L=0.223\) m, thân \(0.28\times0.18\times0.08\) m. Đó là số của repo A, để về sau so được với xe thật.

## Qua chương khi {#gate}

<!--GATE-->
