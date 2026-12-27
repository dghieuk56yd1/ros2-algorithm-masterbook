# Chương 32. Nâng cấp thuật toán cho xe 4WD

<p>Chương này trả lời một câu: từ một cấu hình Nav2 chuẩn, sửa cái gì thì được bao nhiêu? Mỗi nâng cấp được đo riêng, trên cùng một bài chạy, rồi cộng dồn thành bảng ablation ở <a href="../../bai/ablation/#ablation">mục 32.7.1</a>.</p>

<div class="admonition danger">
<p class="admonition-title">Tiền đề phải nói trước: repo gốc không phải 4WD</p>
<p>Tên repo có chữ "4wd" nhưng code chỉ lái <strong>hai</strong> bánh vi sai, bánh thứ ba là bánh tự lựa (<code>_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:3-4</code>, <code>_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:52-53</code>; xem <a href="../../bai/repo-a-kien-truc/">bài 29.1</a>). Vì vậy toàn bộ phần "4WD skid-steer" dưới đây là <code>[Đề xuất mới - chưa có trong repo gốc]</code>: giữ nguyên <span class="arithmatex">\(r=0.055\)</span> m, <span class="arithmatex">\(L=0.223\)</span> m của repo, <strong>giả định</strong> thêm cầu bánh thứ hai cách 0.16 m, khối lượng 3.0 kg, <span class="arithmatex">\(\mu=0.6\)</span>.</p>
</div>

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Có mốc baseline rồi, mỗi thử nghiệm được đổi mấy thứ?"
    Đúng **một**. Đổi hai thứ thì không biết cái nào có công. Quên thì xem lại [mốc baseline](../../roadmap.md#baseline).

??? question "Innovation của bộ lọc Kalman là gì?"
    Phép đo trừ đi giá trị mà bộ lọc dự đoán. Quên thì xem lại [bài 13.3](../../bai/kalman.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Qua chương khi {#gate}

<!--GATE-->
