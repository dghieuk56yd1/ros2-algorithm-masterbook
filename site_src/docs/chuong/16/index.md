# Chương 16. Né vật và bám đường

Bộ tìm đường vạch đường mỗi giây một lần, trên bản đồ hơi cũ. Giữa hai lần đó có người bước ra, bánh trượt, đường cong gấp. Chương này ra lệnh **mỗi 0.1 giây**: từ cách né vật không cần bản đồ (Bug2) tới các bộ bám đường của Nav2.

Chương này giải thích từng thuật toán. Bật cả hệ thống lên và chỉnh nó là việc của [chương 17](../../chuong/17/index.md).

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Trong costmap của Nav2, ô có chi phí 253 nghĩa là gì?"
    Tâm robot ở đó thì chắc chắn chạm vật cản. Quên thì xem lại [bài 15.1](../../bai/costmap.md).

??? question "Lệnh làm một bánh vượt tốc độ tối đa. Giảm thế nào để xe vẫn đi đúng cung cũ?"
    Giảm \(v\) và \(\omega\) theo **cùng** một tỉ lệ. Quên thì xem lại [bài 7.1](../../bai/dong-hoc-vi-sai.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Ký hiệu chung {#ky-hieu-chung}

<p>Đơn vị SI. pose <span class="arithmatex">\(\mathbf q=(x,y,\theta)\)</span> trong frame <code>map</code>, m và rad. <span class="arithmatex">\(v\)</span> (m/s), <span class="arithmatex">\(\omega\)</span> (rad/s) là lệnh trong <code>base_link</code>. <span class="arithmatex">\(h\)</span> là cạnh ô lưới (m). <span class="arithmatex">\(\kappa=\omega/v\)</span> là độ cong (1/m), <span class="arithmatex">\(R=1/\kappa\)</span> là bán kính quay (m). <span class="arithmatex">\(T\)</span> là chu kỳ điều khiển (s).</p>

## Qua chương khi {#gate}

<!--GATE-->
