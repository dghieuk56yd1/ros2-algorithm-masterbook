# 11.4. TSDF: bản đồ khoảng cách có dấu

## 11.4.1. Tại sao cần {#tai-sao-can}

Lưới chiếm chỗ 5 cm chỉ nói "ô này có tường". Tường nằm chỗ nào **trong** ô thì không biết. TSDF lưu khoảng cách tới bề mặt, nên lấy được mặt tường chính xác tới vài mm với cùng ô 5 cm. Dựng lại vật 3D từ camera depth hầu như đều dùng nó.

## 11.4.2. Hình dung {#hinh-dung}

Mỗi ô giữ một cái thước, ghi "mặt tường cách tôi +3 cm" (tôi ở phía trống) hoặc "−2 cm" (tôi ở sau tường). Nhiều lần đo thì lấy trung bình. Mặt tường là chỗ con số đổi dấu.

## 11.4.3. Giải phẫu {#giai-phau}

Ô \(\mathbf x\), cảm biến ở \(\mathbf o\), tia đi qua ô đo được \(r\). Khoảng cách có dấu **theo tia**, chặn ở \(\pm\tau\):

\[
d(\mathbf x)=\operatorname{clip}\!\left(\frac{r-\lVert\mathbf x-\mathbf o\rVert}{\tau},\,-1,\,1\right),\qquad \text{bỏ qua nếu } r-\lVert\mathbf x-\mathbf o\rVert<-\tau
\]

Phần sau tường quá \(\tau\) thì không đo được gì, nên không ghi. Hợp nhất bằng trung bình chạy:

\[
D\leftarrow\frac{WD+w\,d}{W+w},\qquad W\leftarrow W+w
\]

**Vì sao trung bình là đúng.** \(D\) là nghiệm của \(\min_D\sum_iw_i(D-d_i)^2\): đạo hàm bằng 0 cho ngay \(D=\sum w_id_i/\sum w_i\). Với nhiễu Gauss, đó là ước lượng hợp lý cực đại. Phương sai là \(\sigma^2/n\).

**Lấy bề mặt.** Hai ô kề có \(D_a>0>D_b\): nội suy tuyến tính, mặt nằm ở tỉ lệ \(t=\frac{D_a}{D_a-D_b}\). Trong 3D, làm điều này trên từng khối lập phương là Marching Cubes.

**Chọn \(\tau\).** Nhỏ quá (dưới một ô) thì hai ô kề không cùng nằm trong dải, nội suy hỏng. Lớn quá thì hai mặt của một tấm ván mỏng đè lên nhau. Thường lấy 3 đến 5 lần cạnh ô.

## 11.4.4. Mã giả và code {#ma-gia-va-code}

```text
for mỗi ô trong tầm:
    s <- r(tia qua ô) - khoảng cách tới cảm biến
    nếu s > -tau:  D <- (W D + min(1, s/tau)) / (W+1);  W <- W+1
bề mặt <- mọi cặp ô kề đổi dấu, nội suy
```

```python title="docs/scripts/advanced_algorithms.py"
--8<-- "docs/scripts/advanced_algorithms.py:tsdf"
```

## 11.4.5. Ví dụ số {#vi-du-so}

**Tính tay**: ba lần đo 0.04, 0.10, 0.07 m, trọng số 1. \(D\): 0.04 → 0.07 → 0.07.

**Phòng chữ L**, ô 5 cm, \(\tau=15\) cm, nhiễu 20 mm, trung bình 10 seed:

![TSDF của phòng chữ L](../images/tsdf.svg)

| Số vòng quét | TSDF, sai số RMS (mm) | Tâm các ô bị chiếm (mm) |
| --- | --- | --- |
| 1 | 12.3 | 24.3 |
| 4 | 6.0 | 34.3 |
| 16 | 3.1 | 39.3 |
| 64 | **1.6** | 40.7 |

Mỗi lần gấp 4 số vòng quét, sai số còn một nửa: đúng \(1/\sqrt n\). Lưới chiếm chỗ thì **tệ đi**, vì nhiễu làm tường dày thêm (cột này đánh dấu mọi ô từng có điểm rơi vào, chưa có bước log-odds xóa bớt).

\(\tau=3\) cm (nhỏ hơn một ô) cho 9.9 mm; 6 cm cho 4.1; 15 và 40 cm đều 3.1.

## 11.4.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Tường mỏng biến mất | Quét từ hai phía, dấu ngược nhau cộng vào nhau | Giảm \(\tau\) xuống dưới nửa bề dày |
| Mặt phồng ở chỗ quét xiên | Khoảng cách **theo tia** dài hơn khoảng cách vuông góc \(1/\cos\) lần | Nhân với \(\cos\) góc tới, hoặc giảm trọng số tia xiên |
| Vật đã dời đi vẫn còn | \(W\) quá lớn, số mới không lay được | Chặn \(W_{max}\) |

**Trên ROS 2**: [`isaac_ros_nvblox`](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_nvblox/index.html) dựng TSDF 3D trên GPU, rồi xuất bản đồ khoảng cách làm costmap cho Nav2.

## 11.4.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Ô ở x = 1.00 có D = 0.4, ô ở x = 1.05 có D = −0.1 (đã chia τ = 0.15). Mặt tường ở đâu?</summary>

\(t=0.4/0.5=0.8\), \(x=1.00+0.8\cdot0.05=1.04\) m. Không cần biết \(\tau\).
</details>
