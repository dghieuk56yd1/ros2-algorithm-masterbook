# Chương 30. Repo B: đội AGV phân loại hàng

Một xe đã rõ. Giờ là bốn mươi xe.

<p>Bốn mươi AGV hai bánh, sàn lưới 62 × 26 ô, 15 băng tải, robot nghiêng khay đổ kiện xuống lỗ. <strong>Không có cánh tay</strong>, không có camera nhận dạng, không có behavior tree. Cái khó của repo này nằm ở chỗ khác: cho 40 robot chạy chung một mặt sàn mà không đâm nhau. Chương này tìm ra nguyên nhân gốc của lần chạm khay đã ghi ở bản kiểm kê, và một giới hạn tải mà bản thiết kế chưa thấy.</p>

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Xe hai bánh vi sai muốn sang hàng bên cạnh thì phải làm gì?"
    Quay, vì nó không đi ngang được. Quay cũng tốn thời gian trong lịch chạy. Quên thì xem lại [bài 7.1](../../bai/dong-hoc-vi-sai.md).

??? question "Hai robot muốn đổi chỗ cho nhau ở hai ô liền kề. Chỉ cấm trùng ô thì đủ chưa?"
    Chưa. Phải cấm cả việc đi ngược chiều nhau trên cùng một cạnh. Quên thì xem lại [bài 23.2](../../bai/cbs.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Ký hiệu chung {#ky-hieu-chung}

<p><span class="arithmatex">\(c=0.8\)</span> m cạnh ô, <span class="arithmatex">\(\Delta=0.8\)</span> s một bước kế hoạch (<code>_references/sorting-robot-sim/sim/traffic.py:19</code>), <span class="arithmatex">\(s=0.52\)</span> m cạnh khay, <span class="arithmatex">\(r=0.085\)</span> m, <span class="arithmatex">\(b=0.511\)</span> m bán kính bánh và khoảng cách bánh, <span class="arithmatex">\(\theta\)</span> (rad) góc nghiêng khay.</p>

## Qua chương khi {#gate}

<!--GATE-->
