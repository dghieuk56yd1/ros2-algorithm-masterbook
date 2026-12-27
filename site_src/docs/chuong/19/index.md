# Chương 19. Tay máy: động học và động lực học

Phần xe đã trọn vẹn. Giờ đổi sang cánh tay: thay cho hai bánh là năm khớp nối tiếp. Hai câu hỏi vẫn y như xe: khớp quay thế này thì kẹp tới đâu, và muốn kẹp tới đó thì khớp quay bao nhiêu. Cái mới là **Jacobian**, thứ nối tốc độ khớp với tốc độ kẹp. Ví dụ xuyên suốt là tay 5 khớp của repo C.

Bài cuối lấy khối lượng và quán tính từ bản vẽ CAD, để công thức có số thật mà tính. Chương sau dùng tất cả để cho tay đi gắp vật.

Chỉ quan tâm xe thì bỏ qua phần này được; bài nào về sau cần tới Jacobian sẽ ghi rõ ở khung đầu bài.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "\(\mathbf T_{AB}\,\mathbf T_{BC}\) bằng gì?"
    \(\mathbf T_{AC}\). Động học thuận chỉ là nhân nối tiếp như vậy qua từng khớp. Quên thì xem lại [bài 5.1](../../bai/so3-se3.md).

??? question "Trong URDF, thẻ `<origin>` của một joint nói điều gì?"
    Khung của link con nằm ở đâu so với link cha khi khớp ở góc 0. Quên thì xem lại [bài 6.1](../../bai/urdf.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Ký hiệu chung {#ky-hieu-chung}

<p><span class="arithmatex">\(n\)</span> là số khớp, <span class="arithmatex">\(\mathbf q\in\mathbb R^n\)</span> góc khớp (rad), <span class="arithmatex">\(\dot{\mathbf q}\)</span> (rad/s), <span class="arithmatex">\(\boldsymbol\tau\)</span> mô-men khớp (N·m). Mọi vector viết trong <code>base_link</code> trừ khi ghi khác. Twist xếp theo thứ tự <span class="arithmatex">\((\mathbf v,\boldsymbol\omega)\)</span> như <code>geometry_msgs/Twist</code>.</p>

## Qua chương khi {#gate}

<!--GATE-->
