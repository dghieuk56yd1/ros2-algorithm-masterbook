# Chương 24. MuJoCo: mô hình robot

Bạn đã có đủ thuật toán. Phần này dựng chỗ để **thử** chúng mà không sợ hỏng robot, và bắt đầu từ file mô hình.

<p>Một mô phỏng sai thường không sai ở bộ giải, mà ở file mô hình: một link nặng 33 g mang quán tính của khối hộp 13 cm, một cái khay bị bọc kín bằng bao lồi, một robot di động quên khớp tự do nên bị hàn chặt vào thế giới. Chương này đi từ con số 0 đến một file MJCF đúng cho ba robot trong <code>_references/</code>.</p>

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "URDF mô tả robot bằng hai loại thẻ chính. Mỗi loại nói gì?"
    `link` là một khối có hình dạng, khối lượng, quán tính. `joint` nói hai khối nối với nhau ra sao. Quên thì xem lại [bài 6.1](../../bai/urdf.md).

??? question "Khai khối lượng tay gấp đôi thật thì mô-men giữ tay tính ra sai thế nào?"
    Cũng gấp đôi: mô-men trọng lực tỉ lệ với khối lượng. Quên thì xem lại [bài 19.7](../../bai/dong-luc-hoc.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Ký hiệu chung {#ky-hieu-chung}

<p><span class="arithmatex">\(\mathbf q\)</span> là vị trí khớp (rad hoặc m), <span class="arithmatex">\(\mathbf v\)</span> là vận tốc suy rộng (rad/s hoặc m/s), <span class="arithmatex">\(m\)</span> khối lượng (kg), <span class="arithmatex">\(\mathbf I\)</span> tensor quán tính tại trọng tâm (kg·m²), <span class="arithmatex">\(\tau\)</span> mô-men (N·m). Frame thế giới <span class="arithmatex">\(w\)</span> có trục <span class="arithmatex">\(z\)</span> hướng lên.</p>

## Qua chương khi {#gate}

<!--GATE-->
