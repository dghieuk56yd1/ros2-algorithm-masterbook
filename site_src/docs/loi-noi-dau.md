# Lời nói đầu

## Sách này dành cho ai {#ai}

Cho người muốn tự làm một con robot biết đi, một mình, và muốn hiểu **vì sao** nó chạy. Bạn không cần biết trước ROS 2, Linux hay lý thuyết điều khiển. Bạn cần:

- **Python cơ bản**: hàm, class, vòng lặp. Biết C++ thì tốt, không biết thì bỏ qua được các bài C++ ở lượt đầu.
- **Toán lớp 12**: sin, cos, đạo hàm. Ma trận và xác suất được nhắc lại từ đầu ở chỗ cần dùng.
- **Kiên nhẫn với con số**. Mỗi bài có một ví dụ tính tay. Đó là chỗ kiến thức dính lại.

Đã biết ROS 2 rồi thì làm mục *Nhớ lại* ở đầu mỗi chương. Trả lời được hết thì sang chương sau.

## Cần chuẩn bị gì {#chuan-bi}

| Cho | Tối thiểu | Thoải mái |
| --- | --- | --- |
| Chương 1 đến 18 | Máy 64 bit, 4 nhân, RAM 8 GB, 40 GB đĩa trống, Ubuntu 22.04 | 8 nhân, RAM 16 GB, card đồ họa rời |
| Không có Ubuntu 22.04 | Docker ([bài 28.6](bai/docker.md)), hoặc RoboStack ([Code chạy kèm sách](scripts.md)) | Cài Ubuntu 22.04 song song |
| Xe thật (chương 28, 29) | ESP32, hai động cơ có encoder, driver, LiDAR 2D, pin | thêm IMU, một máy tính nhỏ trên xe |

Không cần mua phần cứng trước chương 28. Mọi bài trước đó chạy được trong mô phỏng.

## Một bài trông thế nào {#mot-bai}

| Mục | Trả lời câu |
| --- | --- |
| Khung đầu bài | Cần bài nào trước? Học xong làm được gì? Xem video nào? |
| Tại sao cần | Không có nó thì hỏng chỗ nào? |
| Hình dung | Nói bằng lời thường và một hình, chưa có công thức |
| Giải phẫu | Từng dòng lệnh, từng số hạng, từng tham số |
| Ví dụ số, hoặc Làm từng bước | Tính tay, rồi để máy tính lại |
| Bẫy hay gặp | Triệu chứng, nguyên nhân, cách sửa |
| Tự kiểm tra | Trả lời trước, mở đáp án sau |
| Làm thêm | Thử ngay trên chiếc xe mẫu, và bài tập có lời giải |

## Quy ước trình bày {#quy-uoc}

- Lệnh bắt đầu bằng `$` là gõ vào terminal, **không gõ dấu `$`**. Dòng không có `$` ngay dưới là kết quả in ra. Khối chỉ có lệnh thì không ghi `$`.
- `...` trong kết quả nghĩa là đã cắt bớt cho gọn.
- Đường dẫn ghi trên khối code là file có thật trong repo của sách. Mở nó ra để xem cả file.
- `_references/...` là code của ba robot thật mà sách mổ xẻ, kèm số dòng.
- Từ tiếng Anh nào bạn sẽ gặp y nguyên trong code hay thông báo lỗi thì sách giữ nguyên. Tra ở [Thuật ngữ](thuat-ngu.md).
- **Mức kiểm chứng**: con số nào chưa chạy thật thì sách nói ngay tại chỗ là dự đoán hoặc lấy từ tài liệu. Danh sách đầy đủ ở [Kiểm chứng và nguồn](nguon.md).

## Ký hiệu và đơn vị {#ky-hieu}

Cả quyển dùng hệ SI và quy ước của ROS ([REP-103](https://www.ros.org/reps/rep-0103.html)): \(x\) ra trước, \(y\) sang trái, \(z\) lên trên, góc dương là **ngược chiều kim đồng hồ** nhìn từ trên xuống.

| Ký hiệu | Nghĩa | Đơn vị |
| --- | --- | --- |
| \(x, y, \theta\) | vị trí và hướng của xe trên mặt phẳng | m, m, rad |
| \(v, \omega\) | vận tốc dài, vận tốc quay của thân xe | m/s, rad/s |
| \(r, L\) | bán kính bánh, khoảng cách hai bánh | m |
| \(\dot\phi_l, \dot\phi_r\) | tốc độ quay của bánh trái, bánh phải | rad/s |
| \(\mathbf R_{AB}, \mathbf T_{AB}\) | phép xoay, phép biến đổi đưa điểm **từ khung \(B\) sang khung \(A\)** | – |
| \(\mathbf x, \mathbf z, \mathbf u\) | trạng thái, phép đo, lệnh điều khiển | tùy bài |
| \(\mathbf P, \mathbf Q, \mathbf R\) | hiệp phương sai của trạng thái, của nhiễu mô hình, của phép đo | bình phương đơn vị gốc |
| \(\sigma\) | độ lệch chuẩn | đơn vị gốc |
| \(\Delta t\), \(T\) | bước thời gian, chu kỳ | s |
| \(\mathbf J\) | ma trận Jacobian | tùy bài |

\(\mathbf R\) có hai nghĩa: ma trận xoay khi có chỉ số khung, hiệp phương sai phép đo trong các bài về bộ lọc. Chương nào dùng thêm ký hiệu riêng thì ghi ở đầu chương.

## Nguồn và lời cảm ơn {#cam-on}

Phần thực hành URDF, Gazebo, Nav2, MoveIt 2, Docker và ra xe thật dựa trên trình tự và danh sách lỗi của [*ROS 2: Zero to Robot*](https://pouya-mansournia.github.io/ros2-zero-to-robot/) của **Pouya Mansournia**, phát hành theo giấy phép [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Sách viết lại bằng tiếng Việt cho ROS 2 Humble, đổi robot mẫu, viết lại code và đo lại các con số.

Cạnh các bài về TF, URDF, Gazebo và Nav2 có ghi phần tương ứng trong hai khóa học của **Edouard Renard**. Sách không dùng nội dung của khóa; xem [Cách học, mục 8](roadmap.md#udemy).

Từng công thức, thuật toán lấy từ bài báo hay sách nào thì ghi ở [Kiểm chứng và nguồn](nguon.md).
