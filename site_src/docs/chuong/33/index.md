# Chương 33. Chuyển sang bánh Mecanum

<p>Bốn bánh, con lăn nghiêng 45°, xe đi được mọi hướng mà không cần quay đầu. Chương này trả lời ba câu: đổi được gì, mất gì, và phải sửa <strong>chính xác</strong> những dòng nào trong repo A.</p>

<div class="admonition danger">
<p class="admonition-title">Toàn bộ trang là <code>[Đề xuất mới - chưa có trong repo gốc]</code></p>
<p>Repo A là xe hai bánh vi sai với một bánh tự lựa (<a href="../../bai/repo-a-kien-truc/">bài 29.1</a>). Chuyển sang Mecanum là làm lại khung, thêm hai động cơ và hai encoder. Cấu hình đề xuất: <span class="arithmatex">\(r=0.05\)</span> m, <span class="arithmatex">\(l_x=0.10\)</span> m, <span class="arithmatex">\(l_y=0.1115\)</span> m (nửa vệt bánh của repo, <code>_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:4</code>), 3.5 kg.</p>
</div>

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Xe Mecanum có bốn tốc độ bánh, thân xe có ba vận tốc. Dư ra một thì dùng làm gì?"
    Để kiểm tra chéo: bốn bánh nói không khớp nhau thì có bánh đang trượt hoặc hỏng. Quên thì xem lại [bài 7.5](../../bai/moi-loai-de.md).

??? question "EKF thích nghi làm gì khi thấy bánh trượt?"
    Tăng nhiễu của phép đo encoder, tức là bớt tin bánh trong lúc đó. Quên thì xem lại [bài 32.3](../../bai/ekf-thich-nghi.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
