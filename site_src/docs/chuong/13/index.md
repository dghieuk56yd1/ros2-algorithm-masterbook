# Chương 13. Gộp cảm biến: họ bộ lọc Kalman

Bộ lọc hạt mạnh nhưng tốn máy. Khi sai số có dạng một quả chuông thì chỉ cần giữ **hai thứ**: giá trị và độ chắc chắn. Đó là họ bộ lọc Kalman. Chương đi từ dễ lên: RLS (thứ cần ước lượng đứng yên), Kalman (nó di chuyển), EKF (nó di chuyển theo đường cong), rồi tới hướng 3D từ IMU.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "EMA lọc mạnh hơn thì được gì, mất gì?"
    Số đo mượt hơn nhưng trễ hơn. Kalman giống một EMA tự chọn mức lọc ở mỗi bước. Quên thì xem lại [bài 8.1](../../bai/loc-tin-hieu.md).

??? question "Covariance của odometry cứ lớn dần. Khi nào nó mới nhỏ lại?"
    Khi có phép đo từ bên ngoài, như vòng quét khớp với bản đồ. Quên thì xem lại [bài 7.3](../../bai/covariance-odometry.md).

??? question "Trong bộ lọc hạt, đi và đo làm đám hạt thay đổi thế nào?"
    Đi làm đám hạt loãng ra, đo làm nó co lại. Quên thì xem lại [bài 12.1](../../bai/amcl-y-tuong.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Ký hiệu chung {#ky-hieu-chung}

<table>
<thead>
<tr>
<th>Ký hiệu</th>
<th>Ý nghĩa</th>
</tr>
</thead>
<tbody>
<tr>
<td><span class="arithmatex">\(\mathbf x\in\mathbb R^n\)</span>, <span class="arithmatex">\(P\in\mathbb R^{n\times n}\)</span></td>
<td>Trạng thái ước lượng và hiệp phương sai của sai số</td>
</tr>
<tr>
<td><span class="arithmatex">\(\mathbf x^-,P^-\)</span> và <span class="arithmatex">\(\mathbf x^+,P^+\)</span></td>
<td>Trước và sau khi dùng phép đo</td>
</tr>
<tr>
<td><span class="arithmatex">\(\mathbf z\in\mathbb R^m\)</span>, <span class="arithmatex">\(h(\cdot)\)</span>, <span class="arithmatex">\(H\)</span></td>
<td>Phép đo, hàm dự đoán phép đo, đạo hàm <span class="arithmatex">\(\partial h/\partial\mathbf x\)</span></td>
</tr>
<tr>
<td><span class="arithmatex">\(f(\cdot)\)</span>, <span class="arithmatex">\(F\)</span></td>
<td>Mô hình chuyển động, đạo hàm <span class="arithmatex">\(\partial f/\partial\mathbf x\)</span></td>
</tr>
<tr>
<td><span class="arithmatex">\(Q\)</span>, <span class="arithmatex">\(R\)</span></td>
<td>Hiệp phương sai nhiễu chuyển động, nhiễu đo. Từ bài 13.8, <span class="arithmatex">\(\mathbf R\)</span> in đậm là ma trận quay</td>
</tr>
<tr>
<td><span class="arithmatex">\(\boldsymbol\nu\)</span>, <span class="arithmatex">\(S\)</span>, <span class="arithmatex">\(K\)</span></td>
<td>Innovation, hiệp phương sai của nó, độ lợi Kalman</td>
</tr>
<tr>
<td><span class="arithmatex">\([\mathbf a]_\times\)</span></td>
<td>Ma trận phản đối xứng: <span class="arithmatex">\([\mathbf a]_\times\mathbf b=\mathbf a\times\mathbf b\)</span></td>
</tr>
</tbody>
</table>

## Qua chương khi {#gate}

<!--GATE-->
