# Chương 29. Repo A: xe AMR dùng ESP32

Mọi mảnh đã học nằm chung trong một chiếc xe có thật. Chương này đọc code của repo A bằng đúng các công thức ở chương 7 đến 16, rồi chỉ ra chỗ hỏng.

<p>Tên repo có chữ "4wd", nhưng code mô tả một xe <strong>2 bánh chủ động và 1 bánh mắt trâu</strong>. Mọi kết luận dưới đây lấy theo code. Lỗi đáng sửa trước nhất cũng không nằm ở PID hay Nav2: firmware đổi vận tốc đặt tức thì, bánh trượt, và encoder không thể biết điều đó.</p>

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Bánh trượt tại chỗ. Encoder báo gì?"
    Báo xe đang đi. Nó đếm vòng quay của bánh, không đếm quãng đường của thân xe. Quên thì xem lại [bài 7.2](../../bai/odometry.md).

??? question "Costmap lấy vật cản từ đâu?"
    Từ `/scan`, đổi sang khung của costmap bằng TF ở đúng mốc giờ của vòng quét. Quên thì xem lại [bài 15.1](../../bai/costmap.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Ký hiệu chung {#ky-hieu-chung}

<p><span class="arithmatex">\(r=0.055\)</span> m bán kính bánh, <span class="arithmatex">\(L=0.223\)</span> m khoảng cách hai bánh, <span class="arithmatex">\(v\)</span> (m/s) và <span class="arithmatex">\(\omega\)</span> (rad/s) vận tốc thân xe trong <code>base_footprint</code>, <span class="arithmatex">\(\omega_L,\omega_R\)</span> (rad/s) tốc độ bánh, <span class="arithmatex">\(u\in[-1,1]\)</span> duty, <span class="arithmatex">\(T=0.02\)</span> s chu kỳ điều khiển, <span class="arithmatex">\(a=v/L_d\)</span> với <span class="arithmatex">\(L_d\)</span> (m) là khoảng nhìn trước của pure pursuit.</p>

## Qua chương khi {#gate}

<!--GATE-->
