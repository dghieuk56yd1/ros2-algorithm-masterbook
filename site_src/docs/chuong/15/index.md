# Chương 15. Tìm đường và lên lịch chạy

Robot đã biết mình ở đâu và quanh nó có gì. Câu hỏi tiếp theo: **đi đường nào**. Wavefront ở bài 11.2 đã trả lời cho trường hợp đơn giản nhất. Chương này thêm dần: ô đắt ô rẻ, gợi ý hướng về đích, thân robot có kích thước, và tốc độ mà động cơ chịu nổi.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Wavefront cho đường ngắn nhất với điều kiện gì?"
    Mọi bước đi có giá như nhau. Quên thì xem lại [bài 11.2](../../bai/wavefront.md).

??? question "Robot tròn bán kính 0.2 m. Một ô cách tường 0.15 m. Tâm robot đứng ở đó được không?"
    Không. Khoảng cách tới tường nhỏ hơn bán kính thì thân xe đã chạm. Quên thì xem lại [bài 11.3](../../bai/bien-doi-khoang-cach.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Ký hiệu chung {#ky-hieu-chung}

<p>Đơn vị SI. pose <span class="arithmatex">\(\mathbf q=(x,y,\theta)\)</span> trong frame <code>map</code>, m và rad. <span class="arithmatex">\(v\)</span> (m/s), <span class="arithmatex">\(\omega\)</span> (rad/s) là lệnh trong <code>base_link</code>. <span class="arithmatex">\(h\)</span> là cạnh ô lưới (m). <span class="arithmatex">\(\kappa=\omega/v\)</span> là độ cong (1/m), <span class="arithmatex">\(R=1/\kappa\)</span> là bán kính quay (m). <span class="arithmatex">\(T\)</span> là chu kỳ điều khiển (s).</p>

<div class="admonition tip">
<p class="admonition-title">Chạy nền song song</p>
<p>Khóa <a href="https://www.udemy.com/course/ros2-nav2-stack/">ROS2 Nav2 with SLAM and Navigation</a> của Edouard Renard dạy thao tác Nav2. Học khóa đó để quen công cụ, dùng sách này để biết mỗi tham số nằm ở đâu trong công thức. Tác giả sách mới xem trang giới thiệu nên không ghi số bài giảng.</p>
</div>

## Qua chương khi {#gate}

<!--GATE-->
