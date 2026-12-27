# Cách học

Sách có 9 phần, 33 chương, 201 bài. Chỉ có một quy tắc: **bài nào cũng chỉ cần những bài đứng trước nó**. Quy tắc này được kiểm bằng máy mỗi lần dựng lại sách. Khung ở đầu mỗi bài ghi rõ cần bài nào, học xong làm được gì, và **xem video nào** nếu bạn có một trong hai khóa Udemy ở [mục 8](#udemy).

Trong bài thỉnh thoảng có link kèm chữ nhỏ *sau*. Nó dẫn tới chỗ đào sâu ở một bài phía sau; chưa cần mở.

## 1. Hai lượt {#passes}

- **Lượt 1, 98 bài**: chương 1 đến 18, rồi chương 28 và 29. Đủ để tự dựng một xe tự hành trong mô phỏng, đưa nó lên xe thật, và hiểu vì sao từng dòng cấu hình có con số đó. Không bài nào ở lượt này cần tới bài của Lượt 2.
- **Lượt 2, 103 bài**: tay máy, camera, điều khiển nâng cao, nhiều robot, MuJoCo, nghiên cứu, và các bài mở rộng của phần xe. Chọn theo mục tiêu ở [mục 5](#goals), không cần học hết.

Bài thuộc Lượt 2 có dấu cộng nhỏ ở thanh bên trái.

```mermaid
flowchart TB
    P1["Phần 1. Công cụ<br/>chương 1 đến 4"] --> P2["Phần 2. Chiếc xe đầu tiên<br/>chương 5 đến 10"]
    P2 -->|"dữ liệu đúng, đúng giờ"| P3["Phần 3. Biết mình ở đâu<br/>chương 11 đến 14"]
    P3 -->|"bản đồ và vị trí"| P4["Phần 4. Tự đi tới đích<br/>chương 15 đến 18"]
    P4 -->|"chạy được trong mô phỏng"| R["Chương 28, 29<br/>ra xe thật"]
    R -.->|"Lượt 2"| P5["Phần 5. Tay máy, camera<br/>chương 19 đến 21"]
    R -.->|"Lượt 2"| P6["Phần 6. Điều khiển nâng cao,<br/>nhiều robot: chương 22, 23"]
    P5 --> P7["Phần 7. Mô phỏng MuJoCo<br/>chương 24 đến 27"]
    P6 --> P8["Phần 8, 9. Hai robot còn lại,<br/>nghiên cứu: chương 30 đến 33"]
    P7 --> P8
```

**Vì sao Gazebo đứng sớm, ở chương 6, còn MuJoCo mãi chương 24?** Gazebo ở đây là *chỗ thử*: bật lên, lái, lấy `/scan`. Có nó sớm thì mọi thuật toán về sau đều thử được ngay. MuJoCo ở phần 7 là *môn học riêng* về vật lý tiếp xúc, cần tới động lực học và camera.

## 2. Lịch theo tuần {#weeks}

Ước lượng 12 đến 15 giờ mỗi tuần, gồm cả chạy code. Con số này là dự đoán của người viết, chưa có ai học thử. Tuần nào chưa đạt cột cuối thì ở lại thêm, đừng đi tiếp.

**Lượt 1**

| Tuần | Học gì, và qua tuần khi làm được |
| --- | --- |
| **1** | [Chương 1](chuong/01/index.md), [chương 2](chuong/02/index.md) (13 bài)<br>Bật từng lỗi trong bốn lỗi của [`fake_esp32_base.py`](https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/fake_esp32_base.py) và tìm ra bằng dòng lệnh |
| **2** | [Chương 3](chuong/03/index.md) (10 bài)<br>Node [`stuck_detector`](bai/bai-tap-bao-ket.md) bạn tự viết đỗ test |
| **3** | [Chương 4](chuong/04/index.md), [chương 5](chuong/05/index.md) (9 bài)<br>Nói được vì sao publisher best effort không nối được với subscriber reliable; vẽ lại cây TF của repo A mà không nhìn |
| **4** | [Chương 6](chuong/06/index.md) (7 bài)<br>Lái chiếc xe **bạn tự gõ** trong căn hộ ảo, thấy vòng quét khớp với tường, và tự vẽ được lên RViz điều cổng an toàn đang nghĩ |
| **5** | [Chương 7](chuong/07/index.md), [chương 8](chuong/08/index.md) (11 bài)<br>Tính tay: bán kính bánh sai 2 % thì sau 10 m odometry sai bao nhiêu; giải thích vì sao bánh kẹt 0.8 s làm xe chạy lố |
| **6** | [Chương 9](chuong/09/index.md), [chương 10](chuong/10/index.md), [chương 11](chuong/11/index.md) (9 bài)<br>Vì sao xe quay thì vòng quét méo; kể được dữ liệu encoder đi qua những khâu nào tới `/odom`; tự viết lại wavefront |
| **7** | [Chương 12](chuong/12/index.md) (4 bài)<br>Giải thích vì sao AMCL cần xe chạy một đoạn mới hội tụ, và cứu xe khi bị lạc |
| **8** | [Chương 13](chuong/13/index.md) (7 bài)<br>Tự viết EKF ba trạng thái cho encoder và gyro, so với [`estimation_ekf2d.py`](https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/estimation_ekf2d.py). Tuần này nặng toán nhất |
| **9** | [Chương 14](chuong/14/index.md) (5 bài)<br>Vẽ và lưu được bản đồ căn hộ, nói được nó lệch bao nhiêu cm |
| **10** | [Chương 15](chuong/15/index.md), [chương 16](chuong/16/index.md) (7 bài)<br>Chạy tay A\* trên lưới 5×5; nhìn quỹ đạo mà đoán được đó là bộ bám đường nào |
| **11** | [Chương 17](chuong/17/index.md) (5 bài)<br>**Mốc baseline**: Nav2 đi 12 chuyến trong Gazebo, có rosbag và số đo ([mục 3](#baseline)) |
| **12** | [Chương 18](chuong/18/index.md), [chương 28](chuong/28/index.md) (7 bài)<br>Giết từng node, đo xe dừng sau bao lâu, và so với con số bạn đã đoán |
| **13** | [Chương 29](chuong/29/index.md) (4 bài)<br>Chỉ ra ba lỗi đáng sửa nhất của repo A theo thứ tự, và sửa một lỗi trong mô phỏng, đo trước và sau |

**Lượt 2**, nếu học hết thì khoảng chín tuần nữa. Mỗi dòng dưới đây học riêng được, miễn là các dòng trên nó mà khung đầu bài đòi đã xong.

| Tuần | Học gì, và ghi chú |
| --- | --- |
| **14** | [Chương 19](chuong/19/index.md)<br>Bắt buộc nếu làm tay máy |
| **15** | [Chương 20](chuong/20/index.md)<br>Xong khi tay 5 khớp tự gắp khối vuông, vòng qua tường, mười vòng liền |
| **16** | [Chương 21](chuong/21/index.md)<br>Bắt buộc nếu dùng camera |
| **17** | Các bài mở rộng của chương 3 đến 18, và ba bài còn lại của [chương 28](chuong/28/index.md)<br>Chọn bài hợp với robot của bạn; [bài 13.6](bai/ukf.md), [bài 14.2](bai/ekf-slam.md) và [bài 15.3](bai/lay-mau.md) hay được hỏi nhất |
| **18** | [Chương 22](chuong/22/index.md), [chương 23](chuong/23/index.md)<br>Đọc phần *Hình dung* của mọi bài, học kỹ hai bài |
| **19** | [Chương 24](chuong/24/index.md), [chương 25](chuong/25/index.md)<br>Xong khi xe đứng yên trên sàn, không lún, không trôi |
| **20** | [Chương 26](chuong/26/index.md), [chương 27](chuong/27/index.md)<br>Xong khi thấy `/scan`, `/odom` từ MuJoCo trong RViz |
| **21** | [Chương 30](chuong/30/index.md), [chương 31](chuong/31/index.md)<br>Chọn một |
| **22** | [Chương 32](chuong/32/index.md), [chương 33](chuong/33/index.md)<br>Xong khi có bảng ablation của riêng bạn và một trang đề cương theo [mục 7](#thesis) |

## 3. Mốc baseline ở tuần 11 {#baseline}

Mọi câu "tốt hơn" ở phần 8 và 9 đều cần một con số để so. Tuần 11 tạo ra con số đó.

1. Chạy Nav2 của [chương 17](chuong/17/index.md) trên bản đồ đã lưu ở tuần 9.
2. Gửi cùng những đích, cùng thứ tự, lặp lại nhiều vòng, bằng chương trình `baseline` ([bài 17.2, phần Làm thêm](bai/nav2-tham-so.md)). Nó ghi mỗi chuyến một dòng CSV. Đồng thời ghi rosbag:

    ```bash
    ros2 run my_robot_apps baseline --ros-args -p use_sim_time:=true -p rounds:=4 -p file:=baseline.csv
    ```

3. Đổi vị trí thật (từ Gazebo) và vị trí ước lượng sang file TUM, rồi chạy:

    ```bash
    python3 docs/scripts/bench_metrics.py ate truth.tum estimate.tum
    ```

4. Ghi lại: số đích tới được, ATE (m), thời gian tới đích (s), khoảng cách nhỏ nhất tới vật cản (m). Để so sánh, đây là số của sách, 9 chuyến trong căn hộ mẫu: 9/9 tới đích; sofa 34.0 s, bếp 24.3 s, phòng ngủ 23.5 s (số giữa); gần vật nhất 0.41 m.

Từ đây **không sửa** cấu hình baseline nữa. Mỗi thử nghiệm sau này là một bản sao, chỉ đổi một thứ.

## 4. Cách học một bài {#how}

1. **Đọc khung đầu bài.** Thiếu bài nào ở dòng "Cần có trước" thì quay lại bài đó.
2. **Đọc lý do và hình dung.** Lần đầu có thể lướt phần chứng minh.
3. **Làm lại ví dụ số bằng tay**, che kết quả. Đây là bước không nên bỏ.
4. **Chạy script** của bài. Đổi một tham số, **đoán trước** kết quả, rồi chạy lại.
5. **Trả lời câu tự kiểm tra** trước khi mở đáp án. Sai quá nửa thì đọc lại.
6. **Đánh dấu đã học** ở cuối bài. Trang chủ sẽ nhớ bài kế tiếp trên trình duyệt này.

Mở mỗi chương mới bằng mục **Nhớ lại** ở trang đầu chương. Vấp câu nào thì link ở câu đó dẫn về đúng bài cần ôn.

## 5. Đường tắt theo mục tiêu {#goals}

Danh sách dưới đây do máy tính từ quan hệ "cần có trước": đi đúng các bài này, theo thứ tự này, là đủ để tới đích và không thiếu bài nền nào.

<!--GOALS-->

## 6. Một ý đi xuyên qua các phần {#threads}

Khi thấy một khái niệm khó, tra bảng này để quay về chỗ nó xuất hiện lần đầu ở dạng đơn giản.

| Ý | Gặp lần đầu | Dạng tổng quát | Trên robot thật | Đẩy tới cùng |
| --- | --- | --- | --- | --- |
| Bánh xe → chuyển động của thân | [Bài 7.1](bai/dong-hoc-vi-sai.md) hai bánh | [Bài 7.5](bai/moi-loai-de.md) mọi loại bánh | [Bài 29.2](bai/repo-a-thuat-toan.md) | [Bài 32.1](bai/icr-truot.md) trượt, [bài 33.2](bai/mecanum-dong-hoc.md) Mecanum |
| Sai số cộng dồn | [Bài 7.3](bai/covariance-odometry.md) covariance | [Bài 13.4](bai/ekf.md) EKF | [Bài 29.4](bai/repo-a-nang-cap.md) thêm IMU | [Bài 32.3](bai/ekf-thich-nghi.md) thích nghi, [bài 33.5](bai/mecanum-odometry.md) |
| Vòng phản hồi | [Bài 8.4](bai/pid.md) PID | [Bài 22.3](bai/lqr-mpc.md) LQR, MPC | [Bài 29.2](bai/repo-a-thuat-toan.md) | [Bài 32.4](bai/tang-banh-rtos.md), [bài 32.6](bai/nmpc-banh.md) NMPC |
| Dữ liệu này đo **lúc nào** | [Bài 9.3](bai/moc-thoi-gian.md) mốc giờ vòng quét | [Bài 10.2](bai/dong-bo-gio.md) đồng bộ giờ | [Bài 29.2](bai/repo-a-thuat-toan.md), [bài 31.2](bai/repo-c-loi.md) | [Bài 32.2](bai/tre-encoder-imu.md) trễ encoder và IMU |
| Đoán, đo, sửa | [Bài 12.1](bai/amcl-y-tuong.md) bộ lọc hạt | [Bài 13.2](bai/bayes-gauss.md) Bayes | [Bài 29.2](bai/repo-a-thuat-toan.md) | [Bài 33.6](bai/mecanum-nav2.md) AMCL đi mọi hướng |
| Tìm tham số khớp số liệu nhất | [Bài 8.2](bai/nhan-dang-dong-co.md) đo động cơ | [Bài 14.4](bai/do-thi-tu-the.md) đồ thị, [bài 19.5](bai/ik-so.md) IK | [Bài 31.1](bai/repo-c-thuat-toan.md) IBVS | [Bài 32.1](bai/icr-truot.md) tìm ICR từ rosbag |
| Lan ra từ một điểm | [Bài 11.2](bai/wavefront.md) wavefront | [Bài 15.2](bai/tim-duong-do-thi.md) A\* | [Bài 30.1](bai/repo-b-thuat-toan.md) A\* cho 40 xe | [Bài 23.2](bai/cbs.md) CBS, [bài 18.3](bai/q-learning.md) Q-learning |

## 7. Chọn đồ án tốt nghiệp {#thesis}

`[Đề xuất mới - chưa có trong repo gốc]` Năm hướng dưới đây lấy từ điểm yếu **đã đo được** ở phần 8 và 9. Mọi con số là mô phỏng.

| Đề tài | Nền trong sách | Cần phần cứng | Số đo chính | Rủi ro lớn nhất |
| --- | --- | --- | --- | --- |
| **A. Odometry chịu trượt cho xe ESP32**: giới hạn gia tốc, EKF encoder và IMU có cổng chống trượt | [Bài 29.4](bai/repo-a-nang-cap.md), [bài 32.3](bai/ekf-thich-nghi.md) | Xe repo A, IMU 6 trục | ATE; sai số một lần đảo chiều | Cần cách đo vị trí thật độc lập với xe |
| **B. Tăng năng suất đội AGV** | [Bài 30.3](bai/repo-b-nang-cap.md) | Không | Kiện/giờ, số lần chạm, trên nhiều seed | Năng suất dao động lớn giữa các seed, phải chạy đủ nhiều |
| **C. Gắp bằng camera cổ tay có hiệu chuẩn** | [Bài 31.3](bai/repo-c-nang-cap.md), [bài 21.3](bai/hand-eye.md) | Tay repo C | Tỉ lệ gắp kèm khoảng tin cậy | Servo hobby không báo vị trí thật |
| **D. Xe Mecanum phát hiện bánh hỏng** | [Bài 33.3](bai/mecanum-hong-banh.md), [bài 33.5](bai/mecanum-odometry.md) | Mô phỏng trước; khung mới, 4 động cơ có encoder, IMU | ATE khi có sự cố, sai số bám đường | Cơ khí: hệ treo giữ bốn bánh chạm sàn |
| **E. Mô phỏng sát robot thật** cho một trong ba robot | [Chương 27](chuong/27/index.md) | Robot để lấy log | Sai số giữa mô phỏng và log trên bài chưa dùng để khớp | Dễ khớp đẹp một bài rồi sai ở bài khác |

```mermaid
flowchart TB
    Q1{"Có robot thật trong tay?"}
    Q1 -->|"không"| Q2{"Thích điều phối<br/>hay động học?"}
    Q2 -->|"điều phối"| B["Đề tài B"]
    Q2 -->|"động học"| D["Đề tài D, bản mô phỏng"]
    Q1 -->|"có xe"| Q3{"Có cách đo vị trí thật?"}
    Q3 -->|"có"| A["Đề tài A"]
    Q3 -->|"chưa"| E["Đề tài E"]
    Q1 -->|"có tay máy"| C["Đề tài C"]
```

**Đề cương một trang** cần đủ năm dòng: câu hỏi có thể trả lời bằng số; baseline là gì; số đo và cách lấy; một thay đổi duy nhất cho mỗi thử nghiệm; kết quả nào thì coi là **thất bại**.

**Tự kiểm tra**

??? question "Đề cương này thiếu gì? “Áp dụng MPPI cho xe Mecanum để điều hướng mượt hơn trong kho.”"
    Thiếu cả năm dòng. "Mượt hơn" không đo được, không nói mượt hơn **cái gì**, và đổi hai thứ cùng lúc: bánh xe và bộ bám đường.

    Viết lại: "Trên cùng một xe Mecanum mô phỏng, cùng đường hình số 8 ở 0.45 m/s, MPPI có giảm sai lệch RMS so với DWB không? Thất bại nếu chênh lệch nhỏ hơn dao động giữa 10 seed."

## 8. Hai khóa Udemy {#udemy}

Cả hai của Edouard Renard. Cách học ghép: **đọc bài trong sách trước, xem video sau, rồi làm bài tập của sách**. Video cho thấy thao tác trên màn hình; sách nói vì sao và cho con số để kiểm tra.

Cạnh tên bài trong mỗi trang chương có dấu <span class="video">▶ TF 3</span> hoặc <span class="video">▶ Nav2 5</span>: xem phần 3 của khóa TF, hoặc phần 5 của khóa Nav2. Khung đầu mỗi bài ghi đúng tên từng video.

<!--VIDEOS-->

**Phần nên bỏ qua:** phần 9 của khóa TF, "OLD Gazebo (Classic) Content" (25 video, 4.3 giờ). Gazebo Classic đã ngừng hỗ trợ; sách dùng Gazebo Fortress.

!!! note "Những ghi chú này lấy từ đâu"
    Tên phần và tên từng video lấy từ mục lục công khai của hai khóa (đọc ngày 26/12/2026). Số video và thời lượng của khóa TF được đối chiếu với trang giới thiệu lại khóa học (CourseDuck). Người viết **chưa xem** video, nên "bài này đi với video kia" là ghép theo tên và chủ đề.

    Khóa được cập nhật thì tên hoặc số phần có thể đổi. Khi đó hãy tìm theo chủ đề. Sách không dùng nội dung của khóa, và học sách không bắt buộc phải mua khóa.

## 9. Mã bài và link cũ {#codes}

"Bài 8.4" là bài thứ 4 của chương 8. "Mục 8.4.2" là mục thứ 2 trong bài đó. Mỗi con số chỉ một chỗ duy nhất trong cả quyển, và số nhỏ hơn luôn học trước.

Link cũ dạng `book/05_planning_control/#sampling` vẫn chạy: trang cũ tự chuyển sang đúng bài mới.
