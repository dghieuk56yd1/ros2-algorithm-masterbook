# Chương 21. Thị giác cho robot

Tay đã biết đi tới một điểm, nhưng điểm đó ở đâu? Camera trả lời bằng **điểm ảnh**. Chương này đi từ điểm ảnh ra mét: hiệu chuẩn camera, tìm tư thế vật, biết camera gắn ở đâu trên tay, rồi lái tay bằng chính ảnh.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Khung quang học của camera khác `base_link` ở chỗ nào?"
    Trục \(z\) ra trước, \(x\) sang phải, \(y\) xuống dưới. Quên thì xem lại [bài 2.6](../../bai/cong-cu-xem.md).

??? question "Gần điểm kỳ dị, kẹp chỉ nhích nhẹ thì khớp ra sao?"
    Có khớp phải quay rất nhanh. Quên thì xem lại [bài 19.3](../../bai/ky-di.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Ký hiệu chung {#ky-hieu-chung}

<p>Đơn vị SI. <span class="arithmatex">\(\mathbf T_{AB}\)</span> đưa tọa độ từ frame <span class="arithmatex">\(B\)</span> sang <span class="arithmatex">\(A\)</span>. Frame: <span class="arithmatex">\(b\)</span> là đế tay máy, <span class="arithmatex">\(g\)</span> là mặt bích (gripper), <span class="arithmatex">\(c\)</span> là <strong>frame quang học</strong> của camera (<span class="arithmatex">\(x\)</span> sang phải, <span class="arithmatex">\(y\)</span> xuống, <span class="arithmatex">\(z\)</span> ra trước), <span class="arithmatex">\(t\)</span> là bàn cờ hoặc marker, <span class="arithmatex">\(o\)</span> là vật. <span class="arithmatex">\((u,v)\)</span> là tọa độ điểm ảnh (px), <span class="arithmatex">\((x,y)\)</span> là tọa độ chuẩn hóa (không đơn vị). Trong chương này twist của camera viết theo thứ tự <span class="arithmatex">\((\mathbf v,\boldsymbol\omega)\)</span>, m/s và rad/s.</p>

<div class="admonition tip">
<p class="admonition-title">Công cụ có sẵn</p>
<p><code>camera_calibration</code> (nút CALIBRATE), <code>easy_handeye2</code> và <code>cv2.aruco</code> là bộ công cụ nên thử trước khi đọc phần toán. <code>./scripts/calib_camera.sh</code> của repo C đã đóng gói bước đầu tiên (<code>_references/esp32-eye-in-hand-arm-ros2-humble/scripts/calib_camera.sh:9-11</code>).</p>
</div>

## Qua chương khi {#gate}

<!--GATE-->
