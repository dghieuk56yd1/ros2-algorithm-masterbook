# Chương 14. SLAM: vừa vẽ bản đồ vừa định vị

Chương 11 vẽ bản đồ khi đã biết vị trí. Chương 12 tìm vị trí khi đã có bản đồ. Giờ **không có cả hai**. Mẹo chung của mọi hệ SLAM: khớp hai vòng quét để biết xe vừa dời bao nhiêu, nối các bước đó thành một chuỗi, và khi quay lại chỗ cũ thì kéo cả chuỗi cho khớp.

Bài cuối là thực hành: vẽ bản đồ căn hộ ảo bằng SLAM Toolbox, rồi so từng ô với sự thật. File bản đồ đó dùng tiếp ở chương 17.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "AMCL cần thứ gì mà SLAM không được cho sẵn?"
    Một bản đồ đúng. Quên thì xem lại [bài 12.1](../../bai/amcl-y-tuong.md).

??? question "Gating trong bộ lọc Kalman để làm gì?"
    Bỏ phép đo lệch quá xa so với độ bất định, để một số đo sai không kéo hỏng cả ước lượng. Quên thì xem lại [bài 13.3](../../bai/kalman.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Ký hiệu chung {#ky-hieu-chung}

<p>Đơn vị SI. <span class="arithmatex">\(T_i\in SE(3)\)</span> là pose thứ <span class="arithmatex">\(i\)</span> của robot trong <code>map</code>. <span class="arithmatex">\(T_{ij}=T_i^{-1}T_j\)</span> đưa tọa độ từ frame <span class="arithmatex">\(j\)</span> về frame <span class="arithmatex">\(i\)</span>. <span class="arithmatex">\(\operatorname{Exp},\operatorname{Log}\)</span> nối <span class="arithmatex">\(\mathbb R^6\)</span> với <span class="arithmatex">\(SE(3)\)</span>, vector 6 chiều xếp <span class="arithmatex">\((\mathbf v,\boldsymbol\omega)\)</span>, m và rad. <span class="arithmatex">\(\Omega=\Sigma^{-1}\)</span> là ma trận thông tin.</p>

<div class="admonition tip">
<p class="admonition-title">Chạy nền song song</p>
<p>Khóa <a href="https://www.udemy.com/course/ros2-nav2-stack/">ROS2 Nav2 with SLAM and Navigation</a> của Edouard Renard có phần dựng bản đồ bằng <code>slam_toolbox</code>. Học phần đó để quen thao tác, dùng sách này để hiểu bên trong. Tác giả sách mới xem trang giới thiệu nên không ghi số bài giảng. Với robot của repo A: <code>ros2 launch amr_bringup slam.launch.py</code> (<code>_references/esp32-4wd-amr-ros2-humble/buoi/buoi10_slam_ve_ban_do.md:85</code>).</p>
</div>

## Qua chương khi {#gate}

<!--GATE-->
