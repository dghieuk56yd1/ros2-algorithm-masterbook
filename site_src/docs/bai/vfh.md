# 16.3. VFH+: chọn khe trong đám vật

## 16.3.1. Tại sao cần {#tai-sao-can}

Trường thế cộng hết các lực thành **một** vector, và thông tin "bên trái có khe" mất trong phép cộng. VFH+ giữ lại cả vòng tròn 360°, tìm các khe rồi mới chọn. Vẫn không cần bản đồ, chỉ cần một vòng quét.

## 16.3.2. Hình dung {#hinh-dung}

Đứng giữa đám đông, quay một vòng và tô đen những hướng bị chắn. Phần còn trắng là các khe. Chọn khe gần hướng muốn đi nhất, ưu tiên khe gần hướng đang đi để khỏi quay qua quay lại.

## 16.3.3. Giải phẫu {#giai-phau}

**Bước 1: biểu đồ cực.** Chia 360° thành 72 ô 5°. Mỗi điểm LiDAR ở khoảng cách \(r\) che không chỉ một hướng: robot bán kính \(R\) (cộng lề \(m\)) đi theo hướng lệch \(\gamma\) sẽ chạm điểm đó nếu \(r\sin\gamma<R+m\). Vậy mỗi điểm tô đen một cung

\[
\pm\gamma=\pm\arcsin\frac{R+m}{r}
\]

Nhờ bước này, phần còn lại coi robot như một điểm.

**Bước 2: hai ngưỡng (hysteresis).** Mật độ trên \(\tau_{high}\) thì chặn, dưới \(\tau_{low}\) thì thông, ở giữa thì **giữ nguyên** kết quả lần trước. Một ngưỡng duy nhất sẽ làm khe chớp tắt vì nhiễu.

**Bước 3: ứng viên.** Khe hẹp hơn \(s_{max}\) ô: đi chính giữa. Khe rộng: ba ứng viên, bám mép phải, bám mép trái (cách mép \(s_{max}/2\) ô), và đi thẳng tới đích nếu hướng đích nằm trong khe.

**Bước 4: chọn** ứng viên có giá nhỏ nhất:

\[
g(c)=\mu_1\,\lvert c-c_{\text{đích}}\rvert+\mu_2\,\lvert c-c_{\text{đang đi}}\rvert
\]

Cần \(\mu_1>\mu_2\), nếu không robot sẽ thích đi thẳng hơn là tới đích.

## 16.3.4. Mã giả và code {#ma-gia-va-code}

```text
for mỗi điểm quét gần hơn tầm nhìn: tô các ô trong khoảng +-arcsin((R+m)/r)
nhị phân hóa bằng hai ngưỡng
liệt kê khe -> ứng viên -> chọn giá nhỏ nhất;  không còn khe: dừng
```

```python title="docs/scripts/basic_algorithms.py"
--8<-- "docs/scripts/basic_algorithms.py:vfh"
```

## 16.3.5. Ví dụ số {#vi-du-so}

\(R+m=0.23\) m. Điểm cách 1.2 m che ±11.1°, cách 0.8 m che ±16.7°, cách 0.4 m che ±35.1°. Càng gần, khe càng khép lại.

![Trường thế kẹt, VFH+ đi qua](../images/local.svg)

Cùng 100 bãi cọc ở mục trước: VFH+ tới đích **100**, kẹt 0, chạm 0, quãng đường trung vị 5.65 m (đường thẳng là 5.40 m).

**Nhưng** với bẫy chữ U nó cũng kẹt, tại (2.04, 2.08). VFH+ chữa được bệnh "cộng mất khe", không chữa được bệnh "chỉ nhìn gần".

## 16.3.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Đứng trước đích mà không vào | Vật nằm **sau** đích vẫn được tính | Giới hạn tầm nhìn bằng khoảng cách tới đích, như trong mô phỏng |
| Khe qua hướng 180° bị cắt đôi | Quét từ −π tới π | Bắt đầu duyệt từ một ô đang bị chặn |
| Lượn sóng khi có hai khe ngang nhau | \(\mu_2\) quá nhỏ | Tăng \(\mu_2\), vẫn giữ \(\mu_1>\mu_2\) |
| Va đuôi xe khi xe dài | VFH+ coi robot là hình tròn | Dùng đường tròn ngoại tiếp, hoặc chuyển sang DWB có kiểm tra footprint |

## 16.3.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Khe cửa 0.60 m, robot bán kính 0.18, lề 0.05. Từ cách cửa 0.5 m, ngay chính giữa, khe còn mở bao nhiêu độ?</summary>

Mép cửa cách \(\sqrt{0.5^2+0.3^2}=0.583\) m, ở góc \(\arctan(0.3/0.5)=31.0°\). Mỗi mép che thêm \(\arcsin(0.23/0.583)=23.2°\). Khe còn \(2(31.0-23.2)=15.6°\), khoảng ba ô 5°. Tăng lề lên 0.12 thì \(\arcsin(0.3/0.583)=31.0°\): khe đóng hẳn.
</details>
