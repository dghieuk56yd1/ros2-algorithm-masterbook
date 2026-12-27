# Chương 25. MuJoCo: vật lý và tiếp xúc

<p>Một khối hộp nằm yên trên sàn MuJoCo thật ra đang lún 0.37 mm. Kẹp chặt nó bằng lực gấp 16 lần mức cần thiết, nó vẫn trôi xuống 17 mm mỗi giây. Cả hai đều không phải lỗi, chúng là hệ quả tính được của mô hình tiếp xúc mềm. Chương này dẫn ra các công thức đó, kiểm lại bằng mô phỏng, rồi dùng chúng để cấu hình tay kẹp, xe 4 bánh và bánh Mecanum.</p>

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Xe trong MJCF quên khai khớp tự do thì sao?"
    Nó bị gắn chặt vào thế giới, bánh quay mà xe không đi. Quên thì xem lại [bài 24.3](../../bai/worldbody.md).

??? question "Tay máy đứng yên thì trong \(\mathbf M\dot{\mathbf v}+\mathbf C\mathbf v+\mathbf g=\boldsymbol\tau\) còn lại gì?"
    \(\boldsymbol\tau=\mathbf g\): mô-men chỉ để đỡ trọng lực. Quên thì xem lại [bài 19.7](../../bai/dong-luc-hoc.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Ký hiệu chung {#ky-hieu-chung}

<p><span class="arithmatex">\(h\)</span> là <code>timestep</code> (s), <span class="arithmatex">\(\mathbf M\)</span> ma trận khối lượng, <span class="arithmatex">\(\mathbf v\)</span> vận tốc suy rộng, <span class="arithmatex">\(\mathbf a=\dot{\mathbf v}\)</span>, <span class="arithmatex">\(\mathbf J\)</span> Jacobian của ràng buộc, <span class="arithmatex">\(\mathbf f\)</span> lực ràng buộc (N), <span class="arithmatex">\(r\)</span> độ vi phạm (m, âm khi xuyên vào nhau), <span class="arithmatex">\(\mu\)</span> hệ số ma sát (không đơn vị). Trọng lực <span class="arithmatex">\(g=9.81\)</span> m/s².</p>

## Qua chương khi {#gate}

<!--GATE-->
