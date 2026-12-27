# Chương 31. Repo C: tay máy có camera ở cổ tay

Cùng cách mổ xẻ, nhưng rời mặt sàn lên một cánh tay.

<p>Tay 5 trục servo hobby, camera USB gắn ở cổ tay, YOLO tìm vật, IBVS kéo vật về đúng pixel rồi hạ xuống gắp. Robot thật đã gắp được chai nằm (nhật ký của tác giả), dù file URDF đặt camera lệch cỡ 3 cm và tiêu cự trong repo sai 21 %. Chương này giải thích <strong>vì sao nó vẫn chạy</strong>, chỗ nào sai số tự triệt tiêu, và chỗ nào không.</p>

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "IBVS cần biết gì để đổi sai số điểm ảnh ra vận tốc camera?"
    Ma trận tương tác. Trong đó có tiêu cự và độ sâu \(Z\) của vật. Quên thì xem lại [bài 21.4](../../bai/dieu-khien-theo-anh.md).

??? question "DLS đánh đổi gì lấy gì?"
    Bỏ một chút chính xác để vận tốc khớp không vọt lên khi gần điểm kỳ dị. Quên thì xem lại [bài 19.5](../../bai/ik-so.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Ký hiệu chung {#ky-hieu-chung}

<p><span class="arithmatex">\(\mathbf q\in\mathbb R^5\)</span> (rad) góc khớp, <span class="arithmatex">\(f\)</span> (px) tiêu cự, <span class="arithmatex">\(Z\)</span> (m) độ sâu dọc trục quang, <span class="arithmatex">\((x,y)\)</span> tọa độ ảnh chuẩn hóa (không đơn vị), <span class="arithmatex">\({}^A\mathbf T_B\)</span> pose của khung <span class="arithmatex">\(B\)</span> trong khung <span class="arithmatex">\(A\)</span>.</p>

## Qua chương khi {#gate}

<!--GATE-->
