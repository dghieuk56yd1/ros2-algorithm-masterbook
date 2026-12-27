# 19.9. Từ bản vẽ CAD sang URDF

## 19.9.1. Tại sao cần {#tai-sao-can}

Xe hình hộp thì viết URDF bằng tay ([bài 6.2](urdf-viet-tay.md)). Nhưng tay máy 6 khớp có vỏ cong, trọng tâm lệch, thì đo bằng thước không xong. Bản vẽ CAD đã có sẵn mọi thứ: hình dạng, khối lượng, quán tính, trục khớp. Vấn đề là lấy ra cho **đúng**, vì công cụ xuất tự động sẽ vui vẻ xuất cả những chỗ sai của bạn.

Trình tự trong bài dựa trên Phụ lục A của [ROS 2: Zero to Robot](https://pouya-mansournia.github.io/ros2-zero-to-robot/) (Pouya Mansournia, CC BY 4.0), rút gọn, thêm phép kiểm tra bằng số. Sách này **chưa chạy** SolidWorks; phần kiểm tra sau khi xuất thì dùng được cho mọi URDF.

## 19.9.2. Hình dung {#hinh-dung}

```mermaid
flowchart LR
    A["Cụm lắp ráp<br/>200 chi tiết"] -->|"gom theo:<br/>cái gì đứng yên so với nhau?"| B["6–8 link"]
    B -->|"đặt hệ trục ROS<br/>ở mỗi khớp"| C["SW2URDF hoặc<br/>onshape-to-robot"]
    C --> D["URDF + mesh"]
    D -->|"5 phép kiểm tra"| E["dùng được"]
```

## 19.9.3. Giải phẫu {#giai-phau}

**Quy tắc gom link:** những chi tiết không bao giờ chuyển động so với nhau là **một** link. Khung, nắp, pin, mạch, ốc: một `base_link`. Hai trăm chi tiết thành sáu link.

**Hệ trục.** ROS quy ước \(x\) ra trước, \(y\) sang trái, \(z\) lên trên. CAD thường để \(y\) lên trên. Đặt một hệ trục riêng ở **mỗi khớp**, gốc nằm đúng trên trục quay, \(z\) trùng trục quay. Bỏ qua bước này, công cụ tự đoán, và bạn được một robot nằm ngửa.

**Ba bộ hình, ba mục đích:**

| | Dùng cho | Nên có | Định dạng |
| --- | --- | --- | --- |
| Hình nhìn | RViz | dưới 20 000 tam giác mỗi link | DAE, STL |
| Hình va chạm | mô phỏng, MoveIt | hộp, trụ, cầu; hoặc bao lồi dưới 200 tam giác | nguyên khối, STL |
| Khối lượng, quán tính | vật lý | số từ CAD | số |

Dùng luôn hình nhìn làm hình va chạm là lỗi đắt nhất: MoveIt kiểm va chạm hàng nghìn lần cho mỗi đường đi, chậm đi cả trăm lần. Cách phân rã hình lõm ở [bài 24.6](mesh-coacd.md).

**Khối lượng trong CAD là bao nhiêu?** Đúng bằng thể tích nhân khối lượng riêng của vật liệu bạn **chọn**. Quên chọn vật liệu, nhiều phần mềm mặc định 1000 kg/m³ (nước). Chi tiết in 3D ruột rỗng 20 % thì CAD báo nặng gấp ba lần thật. Cân thật từng khối lắp được, rồi sửa khối lượng riêng cho khớp.

## 19.9.4. Làm từng bước {#vi-du-so}

**Bước 1. Dọn cụm lắp ráp.** Khung cố định (*Fix*). Mỗi khớp có đúng hai ràng buộc: đồng trục (*Concentric*) và khoảng cách (*Coincident* hoặc *Distance*), **không** khóa xoay. Kéo bằng chuột: khớp phải quay trơn quanh trục của nó.

**Bước 2. Cài và chạy công cụ xuất:** [SW2URDF](https://github.com/ros/solidworks_urdf_exporter) cho SolidWorks, [onshape-to-robot](https://github.com/Rhoban/onshape-to-robot) cho Onshape. Khai cây link, chọn hệ trục và trục quay cho từng khớp, đặt giới hạn góc.

**Bước 3. Chuyển thành package ROS 2.** Một số bản SW2URDF xuất package kiểu ROS 1. Bạn chỉ cần lấy `urdf/` và `meshes/` bỏ vào package `ament_cmake` của mình, sửa đường dẫn thành `package://my_arm_description/meshes/...`, và thêm:

```cmake
install(DIRECTORY urdf meshes launch rviz DESTINATION share/${PROJECT_NAME})
```

**Bước 4. Năm phép kiểm tra,** làm theo thứ tự, dừng ở phép đầu tiên hỏng:

1. `check_urdf arm.urdf` in đúng **một** gốc và đủ số link.
2. **Kích thước.** Trong RViz bật Grid 0.1 m. Tay dài 0.6 m phải phủ 6 ô. Trông to gấp 1000 lần: mesh ở mm, thêm `scale="0.001 0.001 0.001"`.
3. **Trục quay.** Kéo từng thanh trượt trong `joint_state_publisher_gui`. Mỗi khớp quay tại chỗ, đúng chiều dương bạn muốn. Link văng ra xa khi quay nghĩa là gốc khớp không nằm trên trục.
4. **Tổng khối lượng.** Cộng các `<mass>`, so với cân. Lệch quá 10 % thì tìm vật liệu sai.
5. **Quán tính.** Mỗi link: ba trị riêng dương, tổng hai số lớn hơn số còn lại, và **bán kính hồi chuyển** phải nhỏ hơn kích thước vật:

\[
k=\sqrt{\frac{I}{m}},\qquad 0.2\,\ell\lesssim k\lesssim 0.6\,\ell
\]

với \(\ell\) là nửa chiều dài lớn nhất của link (m). Ví dụ cẳng tay 0.35 kg dài 0.25 m, CAD báo \(I=1.8\) với đơn vị ghi là "kg·mm²"... mà bạn chép thẳng vào URDF: \(k=\sqrt{1.8/0.35}=2.27\) m, dài gấp 9 lần cái tay. Đổi đúng đơn vị: \(1.8\times10^{-3}\) kg·m² (nếu CAD báo 1800 kg·mm²) cho \(k=0.072\) m, hợp lý với \(\ell=0.125\).

Phép tính này bắt được gần hết lỗi đơn vị (g·mm², kg·mm², lb·in²) trong mười giây.

**Bước 5. Thả rơi.** Đưa vào mô phỏng, tắt động cơ. Tay phải rũ xuống như dây xích rồi đứng yên. Rung hoặc nổ: quán tính quá nhỏ hoặc hai hình va chạm lồng vào nhau.

## 19.9.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| `Two root links found` | Một link chưa có khớp nối, thường là camera | Thêm khớp `fixed` |
| `Could not load resource [package://...]` | Sai tên package, sai chữ hoa chữ thường, hoặc quên `install(DIRECTORY meshes ...)` | Kiểm tra trong `install/.../share` |
| Robot nằm ngửa | Hệ trục CAD có \(y\) lên trên | Sửa hệ trục trong CAD, xuất lại. Đừng vá bằng `rpy` ở khớp đầu: mọi IK sau đó phải nhớ miếng vá |
| Kích thước đúng mà quán tính sai \(10^{6}\) hay \(10^{9}\) lần | Mesh có `scale`, còn quán tính thì không | Phép kiểm tra 5 |
| RViz nặng, giật | Mỗi con ốc là một mesh 5000 tam giác | Bỏ ốc, làm giảm lưới trong MeshLab hoặc Blender |
| Sửa bản vẽ, xuất lại, mất hết phần sửa tay | Sửa thẳng vào file xuất | Để file xuất nguyên, phần thêm (`ros2_control`, cảm biến) đặt ở một Xacro bọc bên ngoài |

## 19.9.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Bánh xe và trục động cơ quay cùng nhau. Mấy link?</summary>

Một. Chúng không chuyển động so với nhau. Vỏ động cơ thì thuộc về `base_link`, vì nó bắt vít vào khung.
</details>

<details markdown="1">
<summary>2. Một link 0.5 kg dài 0.3 m có <code>izz = 0.0000004</code>. Hỏng chỗ nào?</summary>

\(k=\sqrt{4\times10^{-7}/0.5}=0.0009\) m: gần như một điểm. Có lẽ đã chia cho \(10^{9}\) hai lần. Mô phỏng sẽ rung dữ dội vì khớp gần như không có quán tính.
</details>

<details markdown="1">
<summary>3. Bài tập: viết hàm <code>check_inertia(urdf)</code> in ra k của từng link và cảnh báo khi k lớn hơn nửa đường chéo của hình va chạm.</summary>

Lấy khung từ `test_consistency.py`: duyệt `link`, đọc `mass` và `inertia`, tính trị riêng bằng `numpy.linalg.eigvalsh`. Với `box`, nửa đường chéo là \(\frac12\sqrt{x^2+y^2+z^2}\). Mọi vật đặc đều có \(k\) nhỏ hơn số đó, nên vượt là chắc chắn sai.
</details>
