# 8.6. Tự chỉnh PID bằng rơ-le

## 8.6.1. Tại sao cần {#tai-sao-can}

Cách ở [bài 8.4](pid.md) cần mô hình động cơ. Cách Ziegler–Nichols cổ điển thì tăng \(K_p\) tới khi hệ **sắp mất ổn định**: nguy hiểm trên máy thật. Thí nghiệm rơ-le (Åström–Hägglund) lấy được cùng thông tin đó bằng một dao động nhỏ, biên độ do bạn quyết định.

## 8.6.2. Hình dung {#hinh-dung}

Thay PID bằng công tắc: thấp hơn đích thì đẩy \(+d\), cao hơn thì đẩy \(-d\). Hệ sẽ lắc đều như con lắc. **Lắc nhanh hay chậm** cho biết hệ trễ bao nhiêu, **lắc rộng hay hẹp** cho biết hệ nhạy bao nhiêu.

## 8.6.3. Giải phẫu {#giai-phau}

**Bước 1: vì sao nó lắc.** Tín hiệu rơ-le là sóng vuông biên độ \(d\). Khai triển Fourier, thành phần bậc nhất có biên độ \(\frac{4d}{\pi}\). Động cơ là bộ lọc thông thấp nên các bậc 3, 5... bị dập gần hết; đầu ra gần như hình sin biên độ \(a\). Vậy rơ-le hành xử như một bộ khuếch đại có hệ số

\[
N(a)=\frac{4d}{\pi a}
\]

**Bước 2: dao động tự duy trì** khi \(N(a)\,G(j\omega)=-1\). Pha phải là \(-180°\), nên hệ tự tìm đến đúng **tần số tới hạn** \(\omega_u\). Biên độ cho **hệ số tới hạn**:

\[
K_u\approx\frac{4d}{\pi a},\qquad T_u=\text{chu kỳ đo được}
\]

**Bước 3: đổi ra PI.** Ziegler–Nichols: \(K_p=0.45K_u,\ T_i=T_u/1.2\). Tyreus–Luyben êm hơn: \(K_p=K_u/3.2,\ T_i=2.2T_u\). Trong đó \(K_i=K_p/T_i\).

**Sai số của phép xấp xỉ.** Với \(G=\frac{K}{\tau s+1}e^{-Ls}\), dao động giải được chính xác: trong mỗi nửa chu kỳ đầu ra là một đoạn hàm mũ, và rơ-le chỉ kịp có tác dụng sau \(L\):

\[
a=Kd\,(1-e^{-L/\tau}),\qquad T_u=2\tau\ln(2e^{L/\tau}-1)
\]

Ta dùng nó để kiểm tra bước 2 sai bao nhiêu.

## 8.6.4. Mã giả và code {#ma-gia-va-code}

```text
u <- +d nếu y < đích, ngược lại -d;  chờ dao động đều
a, Tu <- biên độ, chu kỳ;  Ku <- 4d / (pi a)
Kp, Ki <- theo bảng quy tắc
```

```python title="docs/scripts/intermediate_algorithms.py"
--8<-- "docs/scripts/intermediate_algorithms.py:relay"
```

## 8.6.5. Ví dụ số {#vi-du-so}

Động cơ của chương 8 (\(K=15.385\), \(\tau=0.08\) s), thêm trễ 40 ms, rơ-le \(d=0.2\) duty.

- Đo được \(a=1.218\) rad/s, \(T_u=0.134\) s. Công thức chính xác: 1.211 rad/s, 0.133 s.
- \(K_u=\frac{4\cdot0.2}{\pi\cdot1.218}=0.209\). Giá trị đúng (giải \(\omega L+\arctan\omega\tau=\pi\)) là 0.247: phép xấp xỉ **thấp hơn 16 %**, vì sóng ra ở đây giống răng cưa hơn là hình sin. \(T_u\) chỉ lệch 2 %.

| Quy tắc | \(K_p\), \(K_i\) | Vọt lố | Ổn định sau (s) | Động cơ mạnh hơn 30 % |
| --- | --- | --- | --- | --- |
| Ziegler–Nichols | 0.094, 0.842 | 19 % | 0.31 | 44 %, 0.48 s |
| Tyreus–Luyben | 0.065, 0.222 | 0 % | 1.16 | 0 %, 0.95 s |
| SIMC (cần mô hình) | 0.065, 0.812 | 15 % | 0.29 | 30 %, 0.35 s |

Không quy tắc nào thắng mọi cột. Ziegler–Nichols nhanh nhưng dễ vọt, Tyreus–Luyben chắc nhưng chậm gấp gần bốn. Coi chúng là **điểm xuất phát**.

## 8.6.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Rơ-le bật tắt liên tục, không ra chu kỳ rõ | Nhiễu đo làm đổi dấu | Thêm vùng trễ (hysteresis) \(\pm\varepsilon\) lớn hơn 3 lần nhiễu |
| Bánh không quay khi \(-d\) | Vùng chết ma sát (\(u_0=0.35\) của repo A) | Chạy rơ-le quanh một điểm làm việc: \(u=u_{ff}\pm d\) |
| Lắc lệch, nửa trên dài hơn nửa dưới | Có tải một chiều | Dời điểm làm việc cho tới khi hai nửa bằng nhau |

## 8.6.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. d = 0.1, dao động biên độ 0.8 rad/s, chu kỳ 0.2 s. PI theo Tyreus–Luyben?</summary>

\(K_u=\frac{0.4}{\pi\cdot0.8}=0.159\). \(K_p=0.0497\), \(T_i=0.44\) s, \(K_i=0.113\).
</details>

<details markdown="1">
<summary>2. Hệ bậc nhất không trễ thì thí nghiệm này ra gì?</summary>

Pha của \(\frac{K}{\tau s+1}\) không bao giờ tới \(-180°\). Rơ-le chuyển mạch nhanh vô hạn, biên độ về 0, \(K_u=\infty\). Trên máy thật luôn có chu kỳ lấy mẫu làm trễ, nên thứ đo được là trễ của **vòng lặp**, không phải của động cơ.
</details>
