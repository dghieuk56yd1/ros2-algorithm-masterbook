# Chương 2. Dùng ROS 2 từ dòng lệnh

Chương 1 cho bạn điều khiển được máy tính. Giờ nhìn vào một robot đang chạy từ **bên ngoài**: có những node nào, gửi gì cho nhau, nhanh bao nhiêu. Chưa phải viết dòng code nào.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Gõ `ros2` mà shell báo `command not found`. Nhìn vào đâu trước?"
    Biến `PATH`. Shell chỉ tìm lệnh trong các thư mục ghi ở đó, và `source setup.bash` là thứ thêm thư mục của ROS 2 vào. Quên thì xem lại [bài 1.1](../../bai/cay-thu-muc.md).

??? question "Vì sao phải tắt hẳn node cũ trước khi bật node mới?"
    Node cũ vẫn phát lên cùng topic, nên robot nhận hai luồng lệnh trộn nhau. Quên thì xem lại [bài 1.3](../../bai/tien-trinh.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Chuẩn bị phòng tập {#chuan-bi-phong-tap}

<p>Không cần robot. Build workspace của repo A theo <a href="../../bai/workspace/">bài 2.1</a>, rồi mở hai terminal:</p>

<div class="language-bash highlight">

<pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>ros2<span class="w"> </span>launch<span class="w"> </span>amr_bringup<span class="w"> </span>bringup.launch.py<span class="w"> </span>agent:<span class="o">=</span>none<span class="w"> </span>rviz:<span class="o">=</span><span class="nb">false</span>
</span></code></pre></div>

<div class="language-bash highlight">

<pre><span></span><code><span id="__span-1-1"><a href="#__codelineno-1-1" id="__codelineno-1-1" name="__codelineno-1-1"></a>python3<span class="w"> </span>docs/scripts/fake_esp32_base.py
</span></code></pre></div>

<p>Hai lệnh này cho đúng cây node của robot thật, chỉ thiếu phần cứng.</p>

## Qua chương khi {#gate}

<!--GATE-->
