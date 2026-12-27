# Kiểm chứng và nguồn

Mỗi khối dưới đây là một nhóm bài dùng chung code và nguồn. Khối ghi rõ ba điều: **phần nào đã chạy** và chạy bằng gì, lệnh để bạn chạy lại, và tài liệu đã dựa vào.

!!! warning "Chưa có phép đo nào trên robot thật"
    Số liệu trong sách lấy từ mô phỏng hoặc từ code gốc của ba repo chạy trên máy tính.

**Các mục "Làm thêm"** ở cuối một số bài: output lấy từ lần chạy thật trên ROS 2 Humble bản RoboStack, `turtlesim` 1.4.2, Gazebo Fortress, hoặc bash trên Ubuntu. Ngoại lệ duy nhất là [bài 4.7](bai/micro-ros-agent.md), viết theo tài liệu vì không có bo mạch.

## Linux {#lx}

**Dùng cho:** <!--USED:LX-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: output trong trang lấy từ hai máy Ubuntu 22.04.5 + ROS 2 Humble dạng container có <code>systemd</code>, nối chung một mạng, chạy <strong>workspace thật của repo A</strong> và một ESP32 giả (<a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/fake_esp32_base.py"><code>fake_esp32_base.py</code></a>). Dòng quá dài được cắt bớt. Script có 14 test (<a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_linux_ros2_tools.py"><code>test_linux_ros2_tools.py</code></a>).</li>
<li><strong>Minh họa, ghi rõ tại chỗ</strong>: <code>lsusb</code>, <code>dmesg</code> khi cắm USB và phần khớp mã USB của luật <code>udev</code>, vì máy thử không có cổng USB. Cú pháp luật và việc tạo symlink đã thử trên một cổng <code>tty</code> thật.</li>
<li><strong>Chưa chạy</strong>: Terminator, tắt power save của card Wi-Fi, đăng xuất rồi đăng nhập lại trên máy có màn hình.</li>
<li><strong>Chỉ đọc</strong>: script và nhật ký của ba repo.</li>
</ul>

**Nguồn**

<ul>
<li>Repo A: <code>_references/esp32-4wd-amr-ros2-humble/README.md</code>, <code>_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/save_map.sh</code>, <code>_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py</code>.</li>
<li>Repo C: <code>_references/esp32-eye-in-hand-arm-ros2-humble/scripts/_env.sh</code>, <code>_references/esp32-eye-in-hand-arm-ros2-humble/scripts/robot_real.sh</code>, <code>_references/esp32-eye-in-hand-arm-ros2-humble/scripts/camera.sh</code>, <code>_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md</code>.</li>
<li>Trang <code>man</code> trên Ubuntu 22.04: <code>bash</code>, <code>ps</code>, <code>kill</code>, <code>find</code>, <code>grep</code>, <code>udev</code>, <code>udevadm</code>, <code>systemd.service</code>, <code>systemd.kill</code>, <code>ufw</code>, <code>ssh_config</code>, <code>ip</code>, <code>ss</code>.</li>
</ul>

## Dòng lệnh ROS 2 {#cl}

**Dùng cho:** <!--USED:CL-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong> trên ROS 2 Humble (Ubuntu 22.04.5, <code>ros2cli</code> 0.18.19), hai máy nối mạng thật, với code của repo A, B, C. Output được cắt bớt dòng thừa.</li>
<li><strong>Thay phần cứng</strong>: ESP32 của repo A thay bằng <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/fake_esp32_base.py"><code>fake_esp32_base.py</code></a>, cùng topic, QoS và frame như firmware. Tay máy repo C chạy <code>use_mock_hardware:=true</code>. micro-ROS agent là bản thật, nói chuyện với một XRCE-DDS client thật chạy trên PC, qua UDP và qua một cặp cổng serial ảo.</li>
<li><strong>Mất gói Wi-Fi</strong> được giả bằng cách vứt ngẫu nhiên 5 % gói IP. Chưa đo trên sóng Wi-Fi thật.</li>
<li><strong>Chưa chạy</strong>: ESP32 thật; plugin <code>mcap</code> của bag.</li>
</ul>

**Nguồn**

<ul>
<li>Repo A: <code>_references/esp32-4wd-amr-ros2-humble/README.md</code>, <code>_references/esp32-4wd-amr-ros2-humble/ros2_ws/README.md</code>, <code>_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/bringup.launch.py</code>, <code>_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/config/lidar_bridge.yaml</code>.</li>
<li>Repo B: <code>_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py</code>.</li>
<li>Repo C: <code>_references/esp32-eye-in-hand-arm-ros2-humble/scripts/_env.sh</code>, <code>_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/config/controllers.yaml</code>.</li>
<li>Trợ giúp <code>-h</code> của từng lệnh <code>ros2</code> và <code>colcon</code> trong bản cài Humble dùng để đo.</li>
<li>Tài liệu cấu hình Fast DDS 2.6 và Cyclone DDS 0.10.</li>
</ul>

## Tự viết node {#nd}

**Dùng cho:** <!--USED:ND-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong> trên ROS 2 Humble (<code>rclpy</code> 3.3.22, bản dựng RoboStack, không phải gói <code>apt</code> của Ubuntu 22.04): build bằng <code>colcon</code>, 18 test logic và 8 test chạy node thật. Mọi output trong trang là output thật, cắt bớt dòng thừa.</li>
<li><strong>Robot giả</strong>: <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/fake_esp32_base.py"><code>fake_esp32_base.py</code></a> làm theo lệnh tức thì, không có quán tính. Khoảng dừng đo ở đây chỉ kiểm tra <strong>phép tính</strong>, không chứng minh xe thật dừng kịp.</li>
<li><strong>Chưa chạy</strong>: ESP32 thật, xe thật.</li>
</ul>

**Nguồn**

<ul>
<li>Repo A: <code>_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py</code>, <code>_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/setup.py</code>, <code>_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro</code>, <code>_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h</code>.</li>
<li>Repo C: <code>_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py</code>.</li>
<li>REP-103 (chiều trục): <a href="https://www.ros.org/reps/rep-0103.html">https://www.ros.org/reps/rep-0103.html</a>, REP-117 (<code>nan</code>, <code>inf</code> trong khoảng cách): <a href="https://www.ros.org/reps/rep-0117.html">https://www.ros.org/reps/rep-0117.html</a>.</li>
<li>Tài liệu ROS 2 Humble, mục <em>Tutorials</em>: <a href="https://docs.ros.org/en/humble/Tutorials.html">https://docs.ros.org/en/humble/Tutorials.html</a>.</li>
</ul>

## Bên trong ROS 2, hình học, TF2 {#ar}

**Dùng cho:** <!--USED:AR-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/se3_quaternion_slerp.py"><code>se3_quaternion_slerp.py</code></a> và 31 test trong <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_architecture_dds_tf2.py"><code>test_architecture_dds_tf2.py</code></a>. 14 test chạy trên thư viện thật của ROS 2 Humble (<code>rclpy</code> 3.3.22, <code>tf2</code> 0.25.24, Fast DDS), không phải bản mô phỏng.</li>
<li><strong>Đã chạy, không kèm code trong sách</strong>: chương trình C++ đo thứ tự callback và số lần cấp phát của <code>rclcpp</code>; so <code>robot_state_publisher</code> với động học của repo C; ma trận QoS và hành vi lúc chạy trên Cyclone DDS; trễ khi mất gói giữa hai container; RAM và CPU của node ở bài 4.6.</li>
<li><strong>Chỉ đọc code</strong>: firmware và node của ba repo.</li>
<li><strong>Chưa chạy</strong>: RViz2, Gazebo, robot thật, kernel realtime.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>numpy<span class="w"> </span>pytest
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/se3_quaternion_slerp.py
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_architecture_dds_tf2.py
</span></code></pre></div>

**Nguồn**

<ul>
<li>Code và số liệu của ba repo: đường dẫn ghi tại chỗ trích.</li>
<li>Object Management Group, <a href="https://www.omg.org/spec/DDSI-RTPS/2.2/PDF"><em>DDSI-RTPS</em></a>: công thức cổng mặc định. Chỉ đọc qua kết quả tìm kiếm, đã kiểm lại bằng cổng thật.</li>
<li>Tài liệu ROS 2: <a href="https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html">QoS</a>, <a href="https://docs.ros.org/en/humble/Concepts/Intermediate/About-Domain-ID.html">Domain ID</a>. Mạng của phiên viết chặn <code>docs.ros.org</code>, nên ma trận QoS lấy từ chạy thật, không chép từ trang này.</li>
<li>T. Foote, "tf: The Transform Library", <em>IEEE TePRA</em>, 2013.</li>
<li>K. Shoemake, "Animating Rotation with Quaternion Curves", <em>SIGGRAPH</em>, 1985: SLERP.</li>
<li>K. M. Lynch, F. C. Park, <em>Modern Robotics</em>, Cambridge University Press, 2017, chương 8: <span class="arithmatex">\(SO(3)\)</span>, <span class="arithmatex">\(SE(3)\)</span>, <span class="arithmatex">\(\exp\)</span> và <span class="arithmatex">\(\log\)</span>. Sách đó xếp twist theo thứ tự <span class="arithmatex">\((\boldsymbol\omega,\mathbf v)\)</span>, ngược với chương này.</li>
<li>Edouard Renard, <a href="https://www.udemy.com/course/ros2-tf-urdf-rviz-gazebo/">ROS 2 for Beginners Level 2</a>: tài liệu học song song, chỉ đọc phần giới thiệu.</li>
<li>Website <em>ROS 2: Zero to Robot</em>, Pouya Mansournia, giấy phép CC BY 4.0 (<code>_references/ros2-zero-to-robot</code>): chỉ dùng làm ví dụ về hai nguồn phát cùng một TF. Website viết cho ROS 2 Jazzy.</li>
</ul>

## Chiếc xe mẫu, Gazebo và ros2_control {#sm}

**Dùng cho:** <!--USED:SM-->

**Mức kiểm chứng**

- **Đã chạy** trên ROS 2 Humble bản RoboStack, Gazebo Fortress, `ign_ros2_control`: mọi lệnh và mọi con số đo trong các bài này. Máy thử không có card đồ họa; LiDAR vẽ bằng CPU.
- **Đã chạy với bo mạch giả**: driver C++ cho bánh thật nói chuyện với [`fake_board.py`](https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/my_robot_ws/src/my_robot_hardware/test/fake_board.py) qua một cổng serial ảo, kể cả khi bo mạch ngừng trả lời.
- **Đã chạy trong ảnh `ros:humble-ros-base`**: build và 44 test của bốn package không cần Gazebo.
- **Chưa chạy**: ESP32 và động cơ thật.

**Chạy lại**

```bash
cd docs/scripts/my_robot_ws && rosdep install --from-paths src --ignore-src -y && colcon build
source install/setup.bash && ros2 launch my_robot_bringup sim.launch.py
```

**Nguồn**

- Pouya Mansournia, [*ROS 2: Zero to Robot*](https://pouya-mansournia.github.io/ros2-zero-to-robot/), giấy phép [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/): thứ tự URDF, Xacro, Gazebo, `ros2_control`, và ý đặt thông số ở một chỗ. Sách viết lại toàn bộ code cho Humble và Fortress, dùng số đo của repo A.
- [REP-103](https://www.ros.org/reps/rep-0103.html) và [REP-105](https://www.ros.org/reps/rep-0105.html): đơn vị, chiều trục, tên khung.
- [Bảng phát hành của Gazebo](https://gazebosim.org/docs/all/releases). Tài liệu [ros2_control cho Humble](https://control.ros.org/humble/index.html).
- Tên phần và tên video của hai khóa Udemy, lấy từ mục lục công khai: xem [Cách học, mục 8](roadmap.md#udemy). Không dùng nội dung của khóa.

## Động học vi sai và odometry {#d1}

**Dùng cho:** <!--USED:D1-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: toàn bộ code và số liệu trong khối này (<a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/diff_drive.py"><code>diff_drive.py</code></a>, 13 test trong <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_diff_drive.py"><code>test_diff_drive.py</code></a>). Có một test biên dịch <code>amr_diff_drive.cpp</code> gốc bằng g++ trên máy tính và so từng kết quả với code của sách. Số trong các bước tính tay và phần tự kiểm tra: <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_first_robot_examples.py"><code>test_first_robot_examples.py</code></a>.</li>
<li><strong>Chỉ đọc code</strong>: vòng điều khiển FreeRTOS, phần publish micro-ROS và node Nav2.</li>
<li><strong>Chưa chạy</strong>: ROS 2 và robot thật. Số đo thực địa trong các ví dụ là số giả định, có ghi rõ.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>numpy<span class="w"> </span>pytest
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/diff_drive.py
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts
</span></code></pre></div>

**Nguồn**

<ul>
<li>J. Borenstein, L. Feng, "Measurement and Correction of Systematic Odometry Errors in Mobile Robots", <em>IEEE Transactions on Robotics and Automation</em>, 12(5), 1996, <a href="https://doi.org/10.1109/70.544770">doi:10.1109/70.544770</a>. Sách chỉ đọc phần tóm tắt, chưa đọc toàn văn.</li>
<li><a href="https://reps.openrobotics.org/rep-0105/">REP 105</a>: quan hệ <code>map</code>, <code>odom</code>, <code>base_link</code>.</li>
<li><a href="https://docs.ros.org/en/humble/p/nav_msgs/interfaces/msg/Odometry.html"><code>nav_msgs/msg/Odometry</code> (Humble)</a>.</li>
<li>Pouya Mansournia, <a href="https://pouya-mansournia.github.io/ros2-zero-to-robot/">ROS2 Zero to Robot</a>, <a href="https://creativecommons.org/licenses/by/4.0/">CC BY 4.0</a>: ví dụ 5 m và 4.8 m ở mục 7.4.1.5, đã sửa lại chiều của hệ số.</li>
</ul>

## Tay máy và các loại đế {#ki}

**Dùng cho:** <!--USED:KI-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/manipulator_dls_ik.py"><code>manipulator_dls_ik.py</code></a> (khoảng 25 s) và 22 test trong <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_manipulator_dls_ik.py"><code>test_manipulator_dls_ik.py</code></a>. Test đối chiếu động học với module gốc của repo C, đối chiếu mô-men, Jacobian và độ trượt của xe bốn bánh với MuJoCo.</li>
<li><strong>Chỉ đọc code</strong>: node IBVS, planner, cấu hình MoveIt của repo C.</li>
<li><strong>Chưa chạy</strong>: MoveIt, MoveIt Servo, tay máy thật. Khối lượng lấy từ URDF của repo C, quán tính trong URDF đó là số tạm <span class="arithmatex">\(10^{-4}\)</span> (<code>_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:97</code>).</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>numpy<span class="w"> </span>pytest
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/manipulator_dls_ik.py
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_manipulator_dls_ik.py
</span></code></pre></div>

**Nguồn**

<ul>
<li>Code và số liệu của các repo: đường dẫn ghi tại chỗ trích.</li>
<li>S. R. Buss, <a href="https://mathweb.ucsd.edu/~sbuss/ResearchWeb/ikmethods/iksurvey.pdf"><em>Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods</em></a>: transpose, DLS và phân tích bằng SVD. Chỉ đọc qua kết quả tìm kiếm; công thức trong chương được dẫn xuất và test lại.</li>
<li>A. Mandow và cộng sự, "Experimental kinematics for wheeled skid-steer mobile robots", <em>IROS</em>, 2007, trang 1222-1227; J. L. Martínez và cộng sự, <a href="https://journals.sagepub.com/doi/abs/10.1177/0278364905058239">"Approximating Kinematics for Tracked Mobile Robots"</a>, <em>IJRR</em> 24, 2005, trang 867-878: mô hình ICR. Chỉ đọc phần tóm tắt.</li>
<li>K. M. Lynch, F. C. Park, <em>Modern Robotics</em>, Cambridge University Press, 2017: PoE, Jacobian, động lực học. Sách đó xếp twist theo <span class="arithmatex">\((\boldsymbol\omega,\mathbf v)\)</span>.</li>
<li>B. Siciliano và cộng sự, <em>Robotics: Modelling, Planning and Control</em>, Springer, 2009: DH, CLIK, Lagrange, Newton-Euler.</li>
<li>G. Campion, G. Bastin, B. d'Andréa-Novel, "Structural properties and classification of kinematic and dynamic models of wheeled mobile robots", <em>IEEE T-RA</em> 12(1), 1996: phân loại đế theo độ cơ động. R. W. Brockett, "Asymptotic Stability and Feedback Stabilization", 1983. Nhắc theo kiến thức chung, chưa đọc lại bản gốc trong phiên này.</li>
<li>Mệnh đề 4 về <span class="arithmatex">\(\chi\)</span> và ngưỡng tải được dẫn xuất trong chương này và kiểm bằng MuJoCo 4.2.0, không trích từ bài báo nào.</li>
<li>T. Yoshikawa, "Manipulability of Robotic Mechanisms", <em>IJRR</em> 4(2), 1985; Y. Nakamura, H. Hanafusa, "Inverse Kinematic Solutions With Singularity Robustness for Robot Manipulator Control", <em>ASME JDSMC</em>, 1986: chỉ số manipulability và damping thích nghi.</li>
</ul>

## Thuật toán nhập môn {#b7}

**Dùng cho:** <!--USED:B7-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: mọi con số lấy từ <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/basic_algorithms.py"><code>basic_algorithms.py</code></a>, với 23 test. Test đối chiếu với SciPy (Butterworth, biến đổi khoảng cách), Dijkstra và lời giải bình phương tối thiểu cả lô. Hình vẽ bằng <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/plot_algorithms.py"><code>plot_algorithms.py</code></a> từ cùng code đó.</li>
<li><strong>Chỉ tra qua trích đoạn</strong>: các bài báo ở mục Nguồn.</li>
<li><strong>Chưa chạy</strong>: robot thật, node ROS 2.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>numpy<span class="w"> </span>pytest
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/basic_algorithms.py<span class="w">                </span><span class="c1"># khoảng 15 giây; từng mục: filter bfs bug rls edt apf vfh stanley</span>
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_basic_algorithms.py
</span></code></pre></div>

**Nguồn**

<ul>
<li>P. Felzenszwalb, D. Huttenlocher, <a href="https://theoryofcomputing.org/articles/v008a019">Distance Transforms of Sampled Functions</a>, Theory of Computing 8, 2012.</li>
<li>I. Ulrich, J. Borenstein, <a href="https://www2.cs.sfu.ca/~vaughan/teaching/415/papers/VFH+.pdf">VFH+: Reliable Obstacle Avoidance for Fast Mobile Robots</a>, ICRA 1998. Code ở đây rút gọn: không có phần kiểm tra bán kính quay của bài gốc.</li>
<li>G. Hoffmann, C. Tomlin, M. Montemerlo, S. Thrun, <a href="https://dblp.org/rec/conf/acc/HoffmannTMT07">Autonomous Automobile Trajectory Tracking for Off-Road Driving</a>, ACC 2007.</li>
<li>V. Lumelsky, A. Stepanov (Bug1, Bug2, 1987) và O. Khatib (trường thế, 1986): tên và năm ghi theo hiểu biết chung, chưa mở lại bài gốc.</li>
</ul>

## PID tốc độ bánh {#d2}

**Dùng cho:** <!--USED:D2-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: toàn bộ code và số liệu (<a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/wheel_pid.py"><code>wheel_pid.py</code></a>, 14 test trong <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_wheel_pid.py"><code>test_wheel_pid.py</code></a>). Có một test biên dịch <code>amr_pid.cpp</code> và <code>amr_open_loop.h</code> gốc bằng g++ rồi so từng bước với code của sách. Số trong các bước tính tay và phần tự kiểm tra: <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_first_robot_examples.py"><code>test_first_robot_examples.py</code></a>.</li>
<li><strong>Mô phỏng, không phải robot thật</strong>: mọi đáp ứng vòng kín dùng động cơ giả lập với <span class="arithmatex">\(K\)</span>, <span class="arithmatex">\(u_0\)</span> suy từ cấu hình repo A và <span class="arithmatex">\(\tau\)</span> lấy từ test của repo A. Chưa ai đo ba số này trên robot, nên hãy đọc các tỉ lệ vọt lố như so sánh giữa các thuật toán.</li>
<li><strong>Chỉ đọc code</strong>: phần FreeRTOS, ngắt encoder, PWM và log Serial.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>numpy<span class="w"> </span>pytest
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/wheel_pid.py
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts
</span></code></pre></div>

**Nguồn**

<ul>
<li>K. J. Åström, T. Hägglund, <em>Advanced PID Control</em>, ISA, 2006: các phương pháp chống windup, theo dẫn nguồn của <a href="https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html">tài liệu Simulink về anti-windup</a>. Chưa đọc trực tiếp cuốn này.</li>
<li>T. Ohmae, T. Matsuda, K. Kamiyama, M. Tachikawa, "A Microprocessor-Controlled High-Accuracy Wide-Range Speed Regulator for Motor Drives", <em>IEEE Transactions on Industrial Electronics</em>, IE-29(3), 1982: phương pháp M/T. Chỉ đọc phần tóm tắt.</li>
<li><a href="https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/system/esp_timer.html">ESP-IDF: ESP Timer</a>: <code>esp_timer_get_time()</code> và gọi trong ngắt.</li>
</ul>

## Thuật toán bậc trung {#b8}

**Dùng cho:** <!--USED:B8-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: mọi con số lấy từ <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/intermediate_algorithms.py"><code>intermediate_algorithms.py</code></a>, với 32 test. Test đối chiếu với scikit-learn (DBSCAN), SciPy và duyệt vét cạn (Hungarian), nghiệm giải tích (rơ-le, giới hạn ổn định). Hình vẽ bằng <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/plot_algorithms.py"><code>plot_algorithms.py</code></a>.</li>
<li><strong>Chỉ tra qua trích đoạn</strong>: các bài báo và trang package ở mục Nguồn.</li>
<li><strong>Chưa chạy</strong>: robot thật; <code>opennav_coverage</code> và <code>explore_lite</code> chỉ mới đọc phần giới thiệu.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>numpy<span class="w"> </span>pytest
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/intermediate_algorithms.py<span class="w">         </span><span class="c1"># khoảng 45 giây; từng mục: relay lines prm smith eso frontier cover track</span>
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_intermediate_algorithms.py
</span></code></pre></div>

**Nguồn**

<ul>
<li>S. Skogestad, <a href="https://skoge.folk.ntnu.no/publications/2003/tuningPID/">Simple analytic rules for model reduction and PID controller tuning</a>, J. Process Control 13, 2003.</li>
<li>H. Choset, <a href="https://publications.ri.cmu.edu/coverage-of-known-spaces-the-boustrophedon-cellupdar-decomposition">Coverage of Known Spaces: The Boustrophedon Cellular Decomposition</a>, Autonomous Robots 9, 2000.</li>
<li>Package: <a href="https://github.com/open-navigation/opennav_coverage"><code>opennav_coverage</code></a> và <a href="https://docs.nav2.org/configuration/packages/configuring-coverage-server.html">tài liệu Coverage Server</a>, <a href="https://github.com/robo-friends/m-explore-ros2"><code>m-explore-ros2</code></a>.</li>
<li>Ghi theo hiểu biết chung, chưa mở lại bài gốc: Åström và Hägglund (rơ-le, 1984), Smith (1957), Han (ADRC), Ester và cộng sự (DBSCAN, 1996), Kavraki và cộng sự (PRM, 1996), Karaman và Frazzoli (PRM*, 2011), Yamauchi (frontier, 1997), Kuhn (Hungarian, 1955).</li>
</ul>

## LiDAR và khử méo {#d3}

**Dùng cho:** <!--USED:D3-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: toàn bộ code và số liệu (<a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/lidar_scan.py"><code>lidar_scan.py</code></a>, 26 test trong <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_lidar_scan.py"><code>test_lidar_scan.py</code></a>). Một test biên dịch <code>amr_lds006.cpp</code> và <code>amr_scan_packet.cpp</code> gốc rồi so từng khung, từng tia; một test gọi hàm gốc trong <code>bridge_node.py</code>. Số trong các bước tính tay và phần tự kiểm tra: <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_first_robot_examples.py"><code>test_first_robot_examples.py</code></a>.</li>
<li><strong>Đã chạy trên ROS 2 Humble của RoboStack</strong> (conda, Python 3.14, không phải Ubuntu 22.04): node <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/lidar_deskew_node.py"><code>lidar_deskew_node.py</code></a>, phép thử <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/lidar_laser_geometry.cpp"><code>lidar_laser_geometry.cpp</code></a> với <code>laser_geometry</code> 2.4.1, và 36 test chức năng gốc của <code>amr_lidar_bridge</code> (đều pass).</li>
<li><strong>Mô phỏng, không phải robot thật</strong>: sai số méo tính trên một phòng 6 m x 4 m giả lập, tia không nhiễu.</li>
<li><strong>Chưa chạy</strong>: firmware và cảm biến thật; ảnh hưởng của khử méo lên slam_toolbox. Ảnh hưởng lên AMCL đo ở <a href="../bai/amcl-chinh/#tham-so-chinh-dinh">mục 12.4.1.2</a>.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>numpy<span class="w"> </span>pytest
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/lidar_scan.py
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts<span class="w">          </span><span class="c1"># test của node tự bỏ qua nếu không có rclpy</span>
</span></code></pre></div>

**Nguồn**

<ul>
<li><a href="https://docs.ros.org/en/ros2_packages/humble/api/sensor_msgs/msg/LaserScan.html">sensor_msgs/LaserScan (Humble)</a>: đọc trực tiếp file <code>LaserScan.msg</code> trong gói <code>ros-humble-sensor-msgs</code> 4.9.2 của RoboStack.</li>
<li><a href="https://index.ros.org/p/laser_geometry/">laser_geometry</a>: đọc header <code>laser_geometry.hpp</code> trong gói <code>ros-humble-laser-geometry</code> 2.4.1 của RoboStack.</li>
<li><a href="https://reps.openrobotics.org/rep-0117/">REP 117: Informational Distance Measurements</a>. Chỉ đọc qua kết quả tìm kiếm.</li>
<li><a href="https://api.nav2.org/nav2-humble/html/obstacle__layer_8cpp_source.html">Nav2 Humble, <code>obstacle_layer.cpp</code></a>. Chỉ đọc trích đoạn qua kết quả tìm kiếm.</li>
<li><a href="https://micro.ros.org/docs/tutorials/programming_rcl_rclc/micro-ROS">micro-ROS utilities</a>: đồng bộ thời gian dựa trên NTP. Chỉ đọc qua kết quả tìm kiếm.</li>
<li>O. Salem, E. Giacomini, L. Brizi, L. Di Giammarino, G. Grisetti, <a href="https://arxiv.org/abs/2303.07312">Enhancing LiDAR performance: Robust De-skewing Exclusively Relying on Range Measurements</a>, 2023: khử méo LiDAR 2D giá rẻ không cần odometry. Chỉ đọc phần tóm tắt.</li>
</ul>

## Thị giác và micro-ROS {#pe}

**Dùng cho:** <!--USED:PE-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: các kết quả mô phỏng và ví dụ chính lấy từ <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/handeye_axxb.py"><code>handeye_axxb.py</code></a> và <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/perception_microros.py"><code>perception_microros.py</code></a>, với 55 test. Các test đối chiếu với OpenCV: chiếu và khử méo, hiệu chuẩn Zhang, EPnP, P3P, hand-eye.</li>
<li><strong>Đã chạy, không kèm code trong sách</strong>: biên dịch file C gốc <code>stream_framing_protocol.c</code> của Micro XRCE-DDS Client. Bộ đóng khung trong sách cho đúng từng byte trên 500 gói, bộ tách khung cho cùng kết quả trên 180 luồng có và không có lỗi bit. Kích thước message đo bằng <code>rclpy</code> Humble. Client Micro XRCE-DDS thật nối với <code>micro_ros_agent</code> Humble thật qua một đường UDP cố ý làm trễ và làm mất gói, cả hai trên Linux (<a href="../bai/micro-ros/">bài 10.1</a>). Thời gian chạy của OpenCV ở <a href="../bai/chon-thi-giac/">bài 21.7</a>.</li>
<li><strong>Chỉ đọc</strong>: firmware của repo A và C, node thị giác của repo C, mã nguồn <code>rmw_microxrcedds</code>, <code>rclc</code> (nhánh <code>humble</code>), <code>micro_ros_platformio</code> đúng commit repo A dùng.</li>
<li><strong>Chỉ tra qua trích đoạn</strong>: các bài báo và tài liệu ESP-IDF ở mục Nguồn.</li>
<li><strong>Chưa chạy</strong>: camera thật, cánh tay thật, ESP32 thật. Các giá trị thời gian ngắt trên ESP32 là giả định, có ghi rõ tại chỗ.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>numpy<span class="w"> </span>pytest
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/handeye_axxb.py<span class="w">              </span><span class="c1"># khoảng 25 giây; từng mục: small solve noise degenerate gain setups</span>
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>docs/scripts/perception_microros.py<span class="w">       </span><span class="c1"># khoảng 1.5 phút; từng mục: camera zhang pnp p3p flat servo filter moving link clock isr</span>
</span><span id="__span-0-4"><a href="#__codelineno-0-4" id="__codelineno-0-4" name="__codelineno-0-4"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_handeye_axxb.py<span class="w"> </span>docs/scripts/test_perception_microros.py
</span></code></pre></div>

**Nguồn**

<p><strong>Code và cấu hình đã đọc hoặc chạy</strong></p><ul>
<li>Repo A: <code>_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:30-406</code>, <code>_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:19-172</code>, <code>_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/encoders.cpp:11-79</code>, <code>_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/motor_driver.cpp:10-68</code>, <code>_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:34-79</code>.</li>
<li>Repo C: <code>_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs.py:1-91</code>, <code>_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:182-264</code>, <code>_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/target_selector.py:31-103</code>, <code>_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/shape.py:8-23</code>, <code>_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:1-205</code>.</li>
<li><a href="https://github.com/eProsima/Micro-XRCE-DDS-Client">Micro XRCE-DDS Client</a> commit <code>6fe3511</code>: biên dịch cả thư viện với MTU 512 cho phép đo mất gói; đọc <code>stream_framing_protocol.c</code>, <code>output_reliable_stream.c</code>, <code>write_access.c</code>, <code>session.c</code>. <a href="https://github.com/micro-ROS/rmw_microxrcedds">rmw_microxrcedds</a> nhánh <code>humble</code>: đọc <code>rmw_publish.c</code>, <code>memory.c</code>, <code>types.h</code>. <a href="https://github.com/ros2/rclc">rclc</a> nhánh <code>humble</code>: đọc <code>executor.c</code>. <a href="https://github.com/micro-ROS/micro_ros_platformio">micro_ros_platformio</a> đúng commit repo A dùng: đọc <code>colcon.meta</code> và lớp transport.</li>
<li>Phép đo mất gói: image <code>microros/micro-ros-agent:humble</code>. Nhánh <code>ros2</code> của client, nhánh mà <code>micro_ros_platformio</code> tải về, cũng có heartbeat mặc định 100 ms.</li>
<li>Thư viện đối chiếu: <a href="https://opencv.org/">OpenCV</a> 5.1.</li>
</ul><p><strong>Bài báo và tài liệu, chỉ tra qua trích đoạn, chưa đọc toàn văn.</strong> Công thức trong chương được dẫn xuất lại và kiểm tra bằng test:</p><ul>
<li>Z. Zhang, <a href="https://www.microsoft.com/en-us/research/?p=145334">A Flexible New Technique for Camera Calibration</a>, IEEE TPAMI 22, 2000.</li>
<li>V. Lepetit, F. Moreno-Noguer, P. Fua, <a href="https://link.springer.com/doi/10.1007/s11263-008-0152-6">EPnP: An Accurate O(n) Solution to the PnP Problem</a>, IJCV 81, 2009. T. Collins, A. Bartoli, <a href="https://github.com/tobycollins/IPPE">IPPE</a>.</li>
<li>R. Haralick, C. Lee, K. Ottenberg, M. Nölle, <a href="https://www.haralick.org/journals/three_point_perspective.pdf">Review and analysis of solutions of the three point perspective pose estimation problem</a>, IJCV 13, 1994: tổng quan các lời giải P3P từ Grunert 1841.</li>
<li>R. Tsai, R. Lenz, <em>A new technique for fully autonomous and efficient 3D robotics hand/eye calibration</em>, IEEE T-RA 5, 1989. F. Park, B. Martin, <em>Robot sensor calibration: solving AX = XB on the Euclidean group</em>, IEEE T-RA 10, 1994. Cả hai tra qua các bài viết sau: <a href="https://www.robotic.dlr.de/fileadmin/robotic/stroblk/publications/strobl_2006iros.pdf">Strobl, Hirzinger 2006</a>, <a href="https://arxiv.org/pdf/2311.12655">arXiv 2311.12655</a>.</li>
<li>H. Chen, <a href="https://mlanthology.org/cvpr/1991/chen1991cvpr-screw">A screw motion approach to uniqueness analysis of head-eye geometry</a>, CVPR 1991: hai bất biến của đường vít.</li>
<li>E. Malis, F. Chaumette, S. Boudet, <a href="https://www.irisa.fr/lagadic/publi/publi/Malis99a-eng.html">2½D visual servoing</a>, IEEE T-RA 15(2), 1999. E. Malis, <a href="https://researchr.org/publication/Malis04">Improving vision-based control using efficient second-order minimization techniques</a>, ICRA 2004: ma trận tương tác trung bình.</li>
<li>F. Chaumette, S. Hutchinson, <a href="https://hal.archives-ouvertes.fr/inria-00350283">Visual servo control, Part I: Basic approaches</a>, IEEE RAM 13(4), 2006. F. Chaumette, <a href="https://www.irisa.fr/lagadic/publi/publi/Chaumette97a-eng.html">Potential problems of stability and convergence in image-based and position-based visual servoing</a>, 1998. H. Michel, P. Rives, <a href="https://hal.archives-ouvertes.fr/inria-00074822">Singularities in the determination of the situation of a robot effector from the perspective view of 3 points</a>, 1993.</li>
<li><a href="https://micro-xrce-dds.readthedocs.io/en/v2.2.1/transport.html">Micro XRCE-DDS: transport</a>, <a href="https://micro.ros.org/docs/tutorials/advanced/microxrcedds_rmw_configuration">micro-ROS: cấu hình RMW</a>, <a href="https://micro.ros.org/docs/tutorials/programming_rcl_rclc/executor">micro-ROS: executor</a>.</li>
<li>D. Mills, <a href="https://www.eecis.udel.edu/~mills/ntp/html/filter.html">Clock Filter Algorithm</a>, tài liệu NTP: chọn mẫu có trễ nhỏ nhất.</li>
<li>Espressif, <a href="https://docs.espressif.com/projects/esp-idf/en/v5.1.1/esp32/api-reference/peripherals/pcnt.html">PCNT</a>, <a href="https://docs.espressif.com/projects/esp-idf/en/v5.2.4/esp32/api-reference/peripherals/ledc.html">LEDC</a>, tài liệu ESP-IDF.</li>
</ul>

## SLAM {#sl}

**Dùng cho:** <!--USED:SL-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: mọi con số lấy từ <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/slam_occupancy_posegraph.py"><code>slam_occupancy_posegraph.py</code></a>, với 27 test trong <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_slam_occupancy_posegraph.py"><code>test_slam_occupancy_posegraph.py</code></a>. Bộ tối ưu pose graph trên <span class="arithmatex">\(SE(3)\)</span> cho cùng nghiệm với thư viện GTSAM.</li>
<li><strong>Đã chạy, không kèm code trong sách</strong>: node <code>async_slam_toolbox_node</code> 2.6.10 thật với đúng file tham số của repo A trên robot giả lập, gồm cả đo CPU và RAM ở bài 14.8; phép đếm hit/pass bằng thư viện Karto đã biên dịch.</li>
<li><strong>Chỉ đọc</strong>: header Karto đi kèm SLAM Toolbox; file cấu hình và header của Cartographer 2.0.0.</li>
<li><strong>Chỉ tra qua trích đoạn</strong>: bài báo của Cartographer, FAST-LIO, Scan Context.</li>
<li><strong>Chưa chạy</strong>: Cartographer, FAST-LIO, RViz, robot thật. Mọi dữ liệu LiDAR ở đây là mô phỏng.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>numpy<span class="w"> </span>pytest
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/slam_occupancy_posegraph.py<span class="w">                 </span><span class="c1"># khoảng 60 giây</span>
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>docs/scripts/slam_occupancy_posegraph.py<span class="w"> </span>slam<span class="w"> </span>--pgm<span class="w"> </span>/tmp/maps<span class="w">   </span><span class="c1"># ghi 3 ảnh bản đồ để xem</span>
</span><span id="__span-0-4"><a href="#__codelineno-0-4" id="__codelineno-0-4" name="__codelineno-0-4"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_slam_occupancy_posegraph.py
</span></code></pre></div>

**Nguồn**

<p><strong>Code và cấu hình đã đọc hoặc chạy</strong></p><ul>
<li>Repo A: <code>_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:4-64</code>, <code>_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/slam.launch.py:51-92</code>, <code>_references/esp32-4wd-amr-ros2-humble/buoi/buoi10_slam_ve_ban_do.md:61,85</code>.</li>
<li>SLAM Toolbox 2.6.10 (gói Humble của RoboStack): chạy node, đọc <code>Karto.h</code> (<code>TraceLine</code>, <code>RayTrace</code>, <code>UpdateCell</code>) và <code>Mapper.h</code>. <a href="https://github.com/SteveMacenski/slam_toolbox">Mã nguồn</a>, <a href="https://joss.theoj.org/papers/10.21105/joss.02783">bài báo JOSS 2021</a>.</li>
<li>Cartographer 2.0.0: đọc <code>pose_graph.lua</code>, <code>trajectory_builder_2d.lua</code>, <code>probability_values.h</code>. <a href="https://github.com/cartographer-project/cartographer">Mã nguồn</a>.</li>
<li><a href="https://github.com/borglab/gtsam">GTSAM</a> 4.3.0: đối chiếu nghiệm của pose graph.</li>
</ul><p><strong>Bài báo, chỉ tra qua trích đoạn, chưa đọc toàn văn.</strong> Công thức trong chương được dẫn xuất lại và kiểm tra bằng test:</p><ul>
<li>W. Hess, D. Kohler, H. Rapp, D. Andor, <a href="https://research.google/pubs/real-time-loop-closure-in-2d-lidar-slam/">Real-Time Loop Closure in 2D LIDAR SLAM</a>, ICRA 2016.</li>
<li>E. Olson, <a href="https://april.eecs.umich.edu/media/pdfs/olson2015scanmatch.pdf">M3RSM: Many-to-Many Multi-Resolution Scan Matching</a>, ICRA 2015.</li>
<li>G. Kim, A. Kim, <a href="https://ieeexplore.ieee.org/abstract/document/8593953">Scan Context</a>, IROS 2018.</li>
<li>W. Xu, F. Zhang, <a href="https://arxiv.org/abs/2010.08196">FAST-LIO</a>, 2021; W. Xu và cộng sự, <a href="https://arxiv.org/abs/2107.06829">FAST-LIO2</a>, 2022.</li>
</ul><p><strong>Khóa học chạy nền</strong>: <a href="https://www.udemy.com/course/ros2-nav2-stack/">ROS2 Nav2 with SLAM and Navigation</a>, Edouard Renard. Mới xem trang giới thiệu.</p>

## Thuật toán nâng cao {#b9}

**Dùng cho:** <!--USED:B9-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: mọi con số lấy từ <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/advanced_algorithms.py"><code>advanced_algorithms.py</code></a>, với 24 test. Test đối chiếu với Dijkstra trên không gian ghép (CBS), SciPy (CBF, iLQR), OpenCV (KLT), đạo hàm số (iLQR, Jacobian của bias) và Monte Carlo (covariance của IMU). Hình vẽ bằng <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/plot_algorithms.py"><code>plot_algorithms.py</code></a>.</li>
<li><strong>Chỉ tra qua trích đoạn</strong>: các bài báo và trang package ở mục Nguồn.</li>
<li><strong>Chưa chạy</strong>: robot thật, camera thật, IMU thật; <code>isaac_ros_nvblox</code>, RVO2, GTSAM.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>numpy<span class="w"> </span>pytest
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/advanced_algorithms.py<span class="w">             </span><span class="c1"># khoảng 1 phút; từng mục: tsdf rl cbs orca cbf ilqr slam vision imu</span>
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_advanced_algorithms.py
</span></code></pre></div>

**Nguồn**

<ul>
<li>G. Sharon, R. Stern, A. Felner, N. Sturtevant, <a href="https://people.engr.tamu.edu/guni/pistar/Papers/CBS-AIJ15.pdf">Conflict-based search for optimal multi-agent pathfinding</a>, Artificial Intelligence 219, 2015.</li>
<li>J. van den Berg, S. Guy, M. Lin, D. Manocha, <a href="https://gamma.cs.unc.edu/ORCA/">Reciprocal n-body collision avoidance</a>, và thư viện <a href="https://gamma.cs.unc.edu/RVO2/">RVO2</a>. Phần quy hoạch tuyến tính trong sách theo cùng cách làm tăng dần của thư viện này.</li>
<li>A. Ames và cộng sự, <a href="https://arxiv.org/abs/1903.11199">Control Barrier Functions: Theory and Applications</a>, ECC 2019.</li>
<li>Y. Tassa, T. Erez, E. Todorov, <a href="https://dblp.org/rec/conf/iros/TassaET12.html">Synthesis and stabilization of complex behaviors through online trajectory optimization</a>, IROS 2012.</li>
<li>C. Forster, L. Carlone, F. Dellaert, D. Scaramuzza, <a href="https://arxiv.org/abs/1512.02363">On-Manifold Preintegration for Real-Time Visual-Inertial Odometry</a>, IEEE T-RO, 2016.</li>
<li>Package: <a href="https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_nvblox/index.html">Isaac ROS Nvblox</a>.</li>
<li>Ghi theo hiểu biết chung, chưa mở lại bài gốc: Curless và Levoy (TSDF, 1996), Watkins (Q-learning, 1989), Dissanayake và cộng sự (tính chất hội tụ của SLAM, 2001), Lucas và Kanade (1981), Shi và Tomasi (1994), Hartley (tám điểm chuẩn hóa, 1997), Nistér (năm điểm, 2004).</li>
</ul>

## AMCL {#d4}

**Dùng cho:** <!--USED:D4-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: toàn bộ code và số liệu (<a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/amcl_localization.py"><code>amcl_localization.py</code></a>, 23 test trong <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_amcl_localization.py"><code>test_amcl_localization.py</code></a>). Ví dụ hành lang và số trong phần tự kiểm tra: <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_first_robot_examples.py"><code>test_first_robot_examples.py</code></a>.</li>
<li><strong>Đã chạy với <code>nav2_amcl</code> 1.1.20 thật</strong> (gói Humble của RoboStack, không phải Ubuntu 22.04): 11 test so từng công thức với thư viện đã biên dịch qua <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/amcl_nav2.cpp"><code>amcl_nav2.cpp</code></a>; một test chạy node <code>amcl</code> với đúng <code>nav2_params.yaml</code> của repo A trên robot giả lập <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/amcl_fake_robot.py"><code>amcl_fake_robot.py</code></a>.</li>
<li><strong>Mô phỏng, không phải robot thật</strong>: phòng 6 m x 4 m của chương 9, bản đồ hoàn hảo trừ khi ghi khác, nhiễu tầm đo 15 mm (giả định).</li>
<li><strong>Chưa chạy</strong>: launch file của repo A, <code>map_server</code>, phần còn lại của Nav2, xe thật.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>numpy<span class="w"> </span>pytest
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/amcl_localization.py<span class="w">                 </span><span class="c1"># khoảng 1 phút</span>
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_amcl_localization.py<span class="w">   </span><span class="c1"># phần cần Nav2 tự bỏ qua nếu thiếu</span>
</span></code></pre></div>

**Nguồn**

<ul>
<li><code>nav2_amcl</code> 1.1.20, gói <code>ros-humble-nav2-amcl</code> của RoboStack: đọc các header, đo hành vi của thư viện và node. Không đọc file <code>.cpp</code>.</li>
<li><a href="https://docs.nav2.org/configuration/packages/configuring-amcl.html">Cấu hình AMCL của Nav2</a>: ý nghĩa và giá trị mặc định của tham số. Chỉ đọc qua kết quả tìm kiếm.</li>
<li>D. Fox, <a href="https://papers.nips.cc/paper_files/paper/2001/hash/c5b2cebf15b205503560c4e8e6d1ea78-Abstract.html">KLD-Sampling: Adaptive Particle Filters</a>, NIPS 2001. Chỉ đọc phần tóm tắt qua kết quả tìm kiếm; công thức ở mục 12.2.4 tự dẫn xuất và đối chiếu với thư viện.</li>
<li>S. Thrun, W. Burgard, D. Fox, <em>Probabilistic Robotics</em>, MIT Press, 2005: bộ lọc Bayes, mô hình odometry, likelihood field, Augmented MCL. Viết theo kiến thức chung, không mở sách để trích.</li>
<li><a href="https://docs.ros.org/en/ros2_packages/humble/api/nav_msgs/msg/MapMetaData.html">nav_msgs/MapMetaData (Humble)</a>: quy ước <code>origin</code>, đọc trực tiếp file <code>.msg</code> trong gói RoboStack.</li>
</ul>

## Ước lượng trạng thái {#es}

**Dùng cho:** <!--USED:ES-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: mọi con số lấy từ <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/estimation_ekf2d.py"><code>estimation_ekf2d.py</code></a>, với 27 test trong <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_estimation_ekf2d.py"><code>test_estimation_ekf2d.py</code></a>; bài 12.5 lấy từ <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/particle_filter_mcl.py"><code>particle_filter_mcl.py</code></a>, với 26 test trong <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/test_particle_filter_mcl.py"><code>test_particle_filter_mcl.py</code></a>.</li>
<li><strong>Đã chạy với phần mềm thật</strong>: node <code>ekf_node</code> của <code>robot_localization</code> 3.5.5 (gói Humble của RoboStack, không phải Ubuntu 22.04) với đúng file <code>ekf.yaml</code> in ở bài 13.5; Madgwick và Mahony so với thư viện <code>ahrs</code>; ICP và GICP so với <code>small_gicp</code>; accelerometer đọc từ mô hình MuJoCo của repo B.</li>
<li><strong>Mô phỏng, không phải robot thật</strong>: quỹ đạo, nhiễu encoder, nhiễu và bias IMU là giá trị giả định, ghi rõ ở từng mục.</li>
<li><strong>Ước lượng, chưa đo</strong>: thời gian chạy trên vi điều khiển ở bài 13.9. Chưa có IMU thật nào được dùng.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>numpy<span class="w"> </span>pytest
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/estimation_ekf2d.py<span class="w">          </span><span class="c1"># khoảng 40 giây trên máy 4 nhân</span>
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>docs/scripts/particle_filter_mcl.py<span class="w">       </span><span class="c1"># bài 12.5, khoảng 80 giây</span>
</span><span id="__span-0-4"><a href="#__codelineno-0-4" id="__codelineno-0-4" name="__codelineno-0-4"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_estimation_ekf2d.py<span class="w"> </span>docs/scripts/test_particle_filter_mcl.py<span class="w">   </span><span class="c1"># phần cần ROS 2 tự bỏ qua nếu thiếu</span>
</span></code></pre></div>

**Nguồn**

<p><strong>Code và cấu hình đã đọc hoặc chạy</strong></p><ul>
<li>Repo A: <code>_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:23-61</code>, <code>_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:95-104</code>, <code>_references/esp32-4wd-amr-ros2-humble/buoi/buoi12_van_hanh_va_trinh_bay.md:63</code>.</li>
<li>Repo B: <code>_references/sorting-robot-sim/models/robot/robot.xml:27,110-111</code>, <code>_references/sorting-robot-sim/docs/bao_cao/main.tex:307,441</code>.</li>
<li><code>nav2_amcl</code> nhánh Humble: đọc <code>src/pf/pf.c</code> (resample) và <code>src/sensors/laser/beam_model.cpp</code>; phần đã chạy của gói này nằm ở <a href="../chuong/12/">chương 12</a>.</li>
<li><code>robot_localization</code> 3.5.5 (Humble): chạy <code>ekf_node</code>, đọc header và <code>ukf.yaml</code>. <a href="https://docs.ros.org/en/rolling/p/robot_localization/configuring_robot_localization.html">Tài liệu cấu hình</a>.</li>
<li>Repo D: <em>ROS 2 Zero to Robot</em>, bài 09, Pouya Mansournia, <a href="https://github.com/pouya-mansournia/ros2-zero-to-robot">github.com/pouya-mansournia/ros2-zero-to-robot</a>, giấy phép CC BY 4.0. Viết cho ROS 2 Jazzy. Chương này chỉ trích ý ở mục 13.7.6 và 13.5.6 để phản biện, không chép nội dung.</li>
</ul><p><strong>Tài liệu gốc của thuật toán.</strong> Các công thức trong chương được dẫn xuất lại và kiểm tra bằng test. Những bài dưới đây chỉ được tra qua trích đoạn, chưa đọc toàn văn:</p><ul>
<li>S. Madgwick, <a href="https://courses.cs.washington.edu/courses/cse466/14au/labs/l4/madgwick_internal_report.pdf">An efficient orientation filter for inertial and inertial/magnetic sensor arrays</a>, 2010.</li>
<li>R. Mahony, T. Hamel, J.-M. Pflimlin, <a href="https://hal.archives-ouvertes.fr/hal-00488376">Nonlinear Complementary Filters on the Special Orthogonal Group</a>, 2008.</li>
<li>S. Thrun, W. Burgard, D. Fox, <em>Probabilistic Robotics</em>, MIT Press, 2005: nguồn gốc của beam model bốn thành phần, resample ít phương sai và Augmented MCL. Không đọc lại khi viết; bài 12.5 tự dẫn xuất và kiểm tra bằng test. Các Mệnh đề 5 và 7 (dòng họ hạt, ngưỡng phục hồi) và dãy golden ghép với KLD là phần tự làm trong sách.</li>
<li>Tài liệu thư viện <a href="https://ahrs.readthedocs.io/en/latest/filters/madgwick.html"><code>ahrs</code></a>, dùng để đối chiếu Madgwick và Mahony.</li>
</ul><p><strong>Khóa học chạy nền</strong>: <a href="https://www.udemy.com/course/ros2-nav2-stack/">ROS2 Nav2 with SLAM and Navigation</a> của Edouard Renard. Mới xem trang giới thiệu, không xem video. Phần giới thiệu không nêu các bộ lọc của chương này; khóa học hợp với chương 14 hơn.</p>

## Tìm đường và điều khiển {#pl}

**Dùng cho:** <!--USED:PL-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: mọi con số lấy từ <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/planning_control.py"><code>planning_control.py</code></a> và <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/trajectory_optimal_control.py"><code>trajectory_optimal_control.py</code></a>, với 51 test. Các test đối chiếu với OMPL (Dubins), SciPy (Riccati), OSQP (QP), Ruckig (jerk) và TOPP-RA (thời gian).</li>
<li><strong>Đã chạy, không kèm code trong sách</strong>: <code>planner_server</code> (NavFn, Theta*, Smac Hybrid-A*, Smac Lattice) và <code>controller_server</code> (RPP) 1.1.20 thật của Nav2 Humble với đúng file tham số của repo A trên bản đồ và robot giả lập; class <code>Traffic</code> thật của repo B; các planner của OMPL. RPP, DWB, MPPI bản apt chính thức 1.1.12 trên cảnh có cọc, và bốn planner trên bản đồ 50 m x 50 m, để lấy CPU và RAM (mục 16.5.5, 16.6.3).</li>
<li><strong>Chỉ đọc</strong>: mã nguồn Humble của Nav2 (costmap, NavFn, Smac, RPP, DWB, MPPI) và MoveIt 2 (<code>moveit_planners_ompl</code>, TOTG, Ruckig); <code>spatio_temporal_voxel_layer</code> nhánh <code>humble</code>; <code>teb_local_planner</code> nhánh <code>humble-devel</code>.</li>
<li><strong>Chỉ tra qua trích đoạn</strong>: các bài báo ở mục Nguồn.</li>
<li><strong>Chưa chạy</strong>: MoveIt 2, RViz, robot thật. BIT* chỉ chạy bằng OMPL, sách không cài lại.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>numpy<span class="w"> </span>pytest
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/planning_control.py<span class="w">                  </span><span class="c1"># khoảng 60 giây; hoặc từng mục: cost graph replan hybrid sampling theory pursuit track local</span>
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>docs/scripts/trajectory_optimal_control.py<span class="w">        </span><span class="c1"># khoảng 10 giây; từng mục: poly snap time jerk windup lqr margins mpc horizon ctc regulate</span>
</span><span id="__span-0-4"><a href="#__codelineno-0-4" id="__codelineno-0-4" name="__codelineno-0-4"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_planning_control.py<span class="w"> </span>docs/scripts/test_trajectory_optimal_control.py
</span></code></pre></div>

**Nguồn**

<p><strong>Code và cấu hình đã đọc hoặc chạy</strong></p><ul>
<li>Repo A: <code>_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:115-164,166-200,202-237,252-261,309-322</code>.</li>
<li>Repo B: <code>_references/sorting-robot-sim/sim/traffic.py:112-213</code>, <code>_references/sorting-robot-sim/controller/agv.py:102-128</code>.</li>
<li>Repo C: <code>_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/ompl_planning.yaml:1-17</code>, <code>_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/joint_limits.yaml:1-9</code>, <code>_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/planner.py:132-151</code>.</li>
<li><a href="https://github.com/ros-navigation/navigation2">Navigation2</a> nhánh <code>humble</code> và gói 1.1.20: đọc và chạy planner, controller. <a href="https://github.com/moveit/moveit2">MoveIt 2</a> nhánh <code>humble</code>: đọc <code>model_based_planning_context.cpp</code>, <code>state_validity_checker.cpp</code>, <code>time_optimal_trajectory_generation.cpp</code>, <code>ruckig_traj_smoothing.cpp</code>.</li>
<li><a href="https://github.com/SteveMacenski/spatio_temporal_voxel_layer">spatio_temporal_voxel_layer</a> nhánh <code>humble</code>, commit <code>357ce43</code>: đọc <code>spatio_temporal_voxel_grid.cpp</code>. <a href="https://github.com/rst-tu-dortmund/teb_local_planner">teb_local_planner</a> nhánh <code>humble-devel</code>, commit <code>630a22e</code>: đọc các file <code>g2o_types/edge_*.h</code>, <code>penalties.h</code>. Danh sách gói Humble: <a href="https://github.com/ros/rosdistro">rosdistro</a>.</li>
<li>Bản apt Nav2 1.1.12 lấy từ image Docker <code>husarion/navigation2:humble</code>, chạy không nối mạng.</li>
<li>Thư viện đối chiếu: <a href="https://ompl.kavrakilab.org/">OMPL</a>, <a href="https://github.com/pantor/ruckig">Ruckig</a>, <a href="https://github.com/hungpham2511/toppra">TOPP-RA</a>, <a href="https://osqp.org/">OSQP</a>, SciPy.</li>
</ul><p><strong>Bài báo và tài liệu, chỉ tra qua trích đoạn, chưa đọc toàn văn.</strong> Công thức trong chương được dẫn xuất lại và kiểm tra bằng test:</p><ul>
<li>S. Koenig, M. Likhachev, <a href="https://aaai.org/papers/00476-aaai02-072-d-lite/">D* Lite</a>, AAAI 2002. A. Nash, K. Daniel, S. Koenig, A. Felner, <em>Theta*</em>, AAAI 2007.</li>
<li>D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, <a href="https://ai.stanford.edu/~ddolgov/dolgov08gppSTAIR.html">Practical Search Techniques in Path Planning for Autonomous Driving</a>, 2008.</li>
<li>M. Pivtoraiko, R. Knepper, A. Kelly, <a href="https://www.cs.cmu.edu/~alonzo/pubs/papers/JFR_09Final.pdf">Differentially constrained mobile robot motion planning in state lattices</a>, JFR 2009.</li>
<li>S. Karaman, E. Frazzoli, <a href="https://arxiv.org/pdf/1105.1186.pdf">Sampling-based Algorithms for Optimal Motion Planning</a>, 2011. K. Solovey và cộng sự, <a href="https://arxiv.org/abs/1909.09688">Revisiting the Asymptotic Optimality of RRT*</a>, 2019.</li>
<li>J. Gammell, S. Srinivasa, T. Barfoot, <a href="https://arxiv.org/pdf/1404.2334">Informed RRT*</a>, 2014 và <a href="https://arxiv.org/pdf/1405.5848">BIT*</a>, 2015.</li>
<li>C. Richter, A. Bry, N. Roy, <a href="https://groups.csail.mit.edu/rrg/papers/Richter_ISRR13.pdf">Polynomial Trajectory Planning for Aggressive Quadrotor Flight</a>, ISRR 2013.</li>
<li>T. Kunz, M. Stilman, <a href="https://roboticsproceedings.org/rss08/p27.html">Time-Optimal Trajectory Generation for Path Following</a>, RSS 2012. L. Berscheid, T. Kröger, <a href="https://arxiv.org/abs/2105.04830">Jerk-limited Real-time Trajectory Generation</a>, RSS 2021.</li>
<li>S. Macenski và cộng sự, <a href="https://arxiv.org/pdf/2305.20026">Regulated Pure Pursuit</a>, 2023. C. Rösmann và cộng sự, <a href="https://rst.etit.tu-dortmund.de/storages/rst-etit/r/Global/Paper/Roesmann/2013_Roesmann_ECMR.PDF">Efficient Trajectory Optimization using a Sparse Model</a>, ECMR 2013. G. Williams và cộng sự, <a href="https://arxiv.org/pdf/1707.02342">Information Theoretic MPC</a>, 2017.</li>
<li><a href="https://index.ros.org/p/spatio_temporal_voxel_layer/">Spatio-Temporal Voxel Layer</a>, <a href="https://index.ros.org/p/teb_local_planner">teb_local_planner</a>, <a href="https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html">MoveIt 2: time parameterization</a>.</li>
</ul><p><strong>Khóa học chạy nền</strong>: <a href="https://www.udemy.com/course/ros2-nav2-stack/">ROS2 Nav2 with SLAM and Navigation</a>, Edouard Renard. Mới xem trang giới thiệu.</p>

## SLAM Toolbox và Nav2 trên xe mẫu {#nv}

**Dùng cho:** <!--USED:NV-->

**Mức kiểm chứng**

- **Đã chạy** trong Gazebo Fortress với `slam_toolbox` và Nav2 1.1.18: vẽ bản đồ căn hộ, so từng ô với sự thật, chuyến tuần tra, file cây hành vi, các ca lỗi 1 và 3 của bài gỡ lỗi.
- **Đã chạy thêm** cho các mục "Làm thêm": tự khám phá, phủ kín sàn, bắt cóc robot, so ba planner và hai controller (9 chuyến mỗi bộ), EKF gộp encoder với gyro.
- **Chạy sai, ghi rõ tại chỗ**: MPPI 1.1.18 của RoboStack. File `controller_mppi.yaml` vì vậy chưa kiểm chứng được với bản apt.
- **Dự đoán, ghi rõ tại chỗ**: ca lỗi 2 và 4 của bài gỡ lỗi.
- **Chỉ đọc**: thông báo lỗi trong bảng tra được dò trong thư viện đã cài, không phải ca nào cũng gây ra được.
- **Chưa chạy**: nhà thật, sàn thật, người đi lại.

**Nguồn**

- S. Macenski, F. Martín, R. White, J. Clavero, *The Marathon 2: A Navigation System*, IROS 2020: kiến trúc Nav2. S. Macenski, I. Jambrecic, *SLAM Toolbox: SLAM for the dynamic world*, JOSS, 2021.
- Tài liệu [Nav2](https://docs.nav2.org/).
- Pouya Mansournia, [*ROS 2: Zero to Robot*](https://pouya-mansournia.github.io/ros2-zero-to-robot/), giấy phép [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/): ý chỉnh tham số theo từng nhóm và đo trước, sau. Con số và file cấu hình là của sách.

## Mô hình MuJoCo {#m1}

**Dùng cho:** <!--USED:M1-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: mọi con số trong ví dụ lấy từ <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/mujoco_urdf2mjcf.py"><code>mujoco_urdf2mjcf.py</code></a>, 18 test, trên MuJoCo 3.17.0 và 4.2.0. Test chuyển đổi URDF <strong>thật</strong> của repo A và C (qua <code>xacro</code>) và nạp MJCF thật của repo B.</li>
<li><strong>Chỉ đọc</strong>: tài liệu MuJoCo 4.2.0, công cụ <code>make_mjcf_from_robot_description.py</code> của <code>mujoco_ros2_control</code>.</li>
<li><strong>Giả định</strong>: các giá trị <code>armature</code>, <code>damping</code>, <code>frictionloss</code>, <code>kp</code> của servo trong ví dụ. Cách đo chúng ở <a href="../chuong/27/">chương 27</a>.</li>
<li><strong>Chưa làm</strong>: so với robot thật.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>pip<span class="w"> </span>install<span class="w"> </span>mujoco<span class="w"> </span>numpy<span class="w">          </span><span class="c1"># thêm coacd nếu muốn chạy ví dụ tách mesh</span>
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/mujoco_urdf2mjcf.py<span class="w">          </span><span class="c1"># khoảng 3 giây; từng mục: raw audit convert spaces coast mimic loop hull actuators sensors</span>
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_mujoco_urdf2mjcf.py
</span></code></pre></div>

**Nguồn**

<ul>
<li>MuJoCo 4.2.0, tài liệu <a href="https://mujoco.readthedocs.io/en/stable/XMLreference.html">XML Reference</a> và <a href="https://mujoco.readthedocs.io/en/stable/modeling.html">Modeling</a>, đọc từ mã nguồn tại tag <code>4.2.0</code>.</li>
<li>X. Wei, M. Liu, Z. Ling, H. Su. <em>Approximate Convex Decomposition for 3D Meshes with Collision-Aware Concavity and Tree Search</em>. ACM TOG 41(4), 2022. <a href="https://github.com/SarahWeiii/CoACD">CoACD</a>.</li>
<li><a href="https://github.com/ros-controls/mujoco_ros2_control"><code>ros-controls/mujoco_ros2_control</code></a>, <code>docs/tools.rst</code>, commit <code>1a86b19</code>.</li>
<li><a href="https://www.ros.org/reps/rep-0103.html">REP 103</a>: quy ước trục của frame quang học.</li>
<li>URDF, xacro và MJCF của ba repo, đường dẫn ghi tại chỗ.</li>
</ul>

## Tiếp xúc trong MuJoCo {#m2}

**Dùng cho:** <!--USED:M2-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: mọi con số lấy từ <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/mujoco_contact_lab.py"><code>mujoco_contact_lab.py</code></a>, 18 test, trên MuJoCo 3.17.0 và 4.2.0 cho cùng kết quả. Bộ giải Newton và PGS tự viết khớp <code>qacc</code> của MuJoCo tới <span class="arithmatex">\(10^{-14}\)</span>. Thí nghiệm nghiêng khay chạy trên file MJCF <strong>gốc</strong> của repo B.</li>
<li><strong>Chỉ đọc</strong>: tài liệu MuJoCo 4.2.0, tài liệu Gazebo, PhysX, DART.</li>
<li><strong>Chưa làm</strong>: so độ trượt, độ nảy với vật thật.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>python3<span class="w"> </span>docs/scripts/mujoco_contact_lab.py<span class="w">      </span><span class="c1"># khoảng 5 giây; từng mục: maximal integrators contact solver cone grip skid mecanum belt</span>
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_mujoco_contact_lab.py
</span></code></pre></div>

**Nguồn**

<ul>
<li>MuJoCo 4.2.0, tài liệu <a href="https://mujoco.readthedocs.io/en/stable/computation/index.html">Computation</a> và <a href="https://mujoco.readthedocs.io/en/stable/modeling.html">Modeling</a> (mục <em>Solver parameters</em>, <em>Preventing slip</em>, <em>Model tuning</em>), đọc từ mã nguồn tại tag <code>4.2.0</code>.</li>
<li>E. Todorov. <em>Convex and analytically-invertible dynamics with contacts and constraints: Theory and implementation in MuJoCo</em>. ICRA 2014.</li>
<li><a href="https://gazebosim.org/api/sim/7/physics.html">Gazebo Sim: Physics engines</a>: DART là engine mặc định. <a href="https://classic.gazebosim.org/blog/four_physics">Gazebo Classic</a>: ODE là mặc định.</li>
<li><a href="https://github.com/dartsim/dart">DART README</a>: tọa độ suy rộng, thuật toán Featherstone.</li>
<li><a href="https://nvidia-omniverse.github.io/PhysX/physx/5.4.1/docs/Articulations.html">PhysX 5: Articulations</a>: tọa độ rút gọn, không có sai số khớp.</li>
<li>J. Baumgarte. <em>Stabilization of constraints and integrals of motion in dynamical systems</em>. 1972.</li>
<li>File MJCF, code và báo cáo của repo B, đường dẫn ghi tại chỗ.</li>
</ul>

## Nối MuJoCo với ROS 2 {#m3}

**Dùng cho:** <!--USED:M3-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy trên ROS 2 Humble, Ubuntu 22.04, Python 3.10, MuJoCo 3.17.0</strong> (container, card đồ họa giả lập bằng phần mềm): <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/mujoco_ros2_bridge_template.py"><code>mujoco_ros2_bridge_template.py</code></a> với xe mẫu, URDF repo A, URDF repo C; <code>mujoco_ros2_control</code> build từ nguồn (commit <code>1a86b19</code>, MuJoCo 4.2.0) với <code>controllers.yaml</code> <strong>nguyên bản</strong> của repo C và với <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/mujoco_diff_drive.yaml"><code>mujoco_diff_drive.yaml</code></a> cho repo A; <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/mujoco_min.cpp"><code>mujoco_min.cpp</code></a>.</li>
<li><strong>16 test</strong> trong <code>test_mujoco_ros2_bridge.py</code>, chạy được trên máy không có ROS.</li>
<li>Cửa sổ <code>viewer</code> mở được dưới màn hình ảo Xvfb, nhưng tiến trình báo lỗi bộ nhớ khi thoát. <strong>Chưa thử trên màn hình thật.</strong></li>
<li><strong>Chưa làm</strong>: <code>apt install ros-humble-mujoco-ros2-control</code> (máy thử không tới được kho apt của ROS), chạy Nav2 trên bridge này, đo trên GPU.</li>
</ul>

**Nguồn**

<ul>
<li>MuJoCo 4.2.0, tài liệu <a href="https://mujoco.readthedocs.io/en/stable/python.html">Python bindings</a>, <a href="https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html">API reference</a>, <a href="https://mujoco.readthedocs.io/en/stable/programming/index.html">Programming</a>.</li>
<li><a href="https://github.com/ros-controls/mujoco_ros2_control">ros-controls/mujoco_ros2_control</a>, commit <code>1a86b19</code>, giấy phép Apache-2.0: <code>docs/hardware_interface.rst</code>, <code>doc/plugins.rst</code>, <code>src/mujoco_ros2_control_node.cpp</code>.</li>
<li><a href="https://github.com/moveit/mujoco_ros2_control/tree/humble">moveit/mujoco_ros2_control</a>, nhánh <code>humble</code>, giấy phép MIT.</li>
<li><a href="https://www.ros.org/reps/rep-0103.html">REP 103</a> (trục, đơn vị), <a href="https://www.ros.org/reps/rep-0117.html">REP 117</a> (khoảng cách không hợp lệ), <a href="https://www.ros.org/reps/rep-0118.html">REP 118</a> (ảnh độ sâu), <a href="https://www.ros.org/reps/rep-0145.html">REP 145</a> (IMU).</li>
<li>Code các repo trong <code>_references/</code>, đường dẫn ghi tại chỗ.</li>
</ul>

## Từ mô phỏng ra robot thật {#m4}

**Dùng cho:** <!--USED:M4-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/mujoco_sysid.py"><code>mujoco_sysid.py</code></a>, 13 test, trên MuJoCo 3.17.0 và 4.2.0.</li>
<li><strong>Không có robot thật</strong>: "robot" trong mọi thí nghiệm là một mô hình MuJoCo có tham số <strong>giấu</strong> khỏi thuật toán khớp, log bằng xung encoder nguyên ở 50 Hz như ESP32 của repo A. Kết quả chứng minh <strong>phương pháp</strong> đúng, không phải số liệu của robot nào.</li>
<li><strong>Chỉ đọc</strong>: <code>mujoco.sysid</code>, tài liệu Gazebo, Isaac Sim, MuJoCo Warp. Không chạy Gazebo hay Isaac Sim khi viết trang này.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a><span class="c1"># chạy tất cả, khoảng 10 giây</span>
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/mujoco_sysid.py
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a><span class="c1"># hoặc từng mục: hand scale fit delay allan stale random heading</span>
</span><span id="__span-0-4"><a href="#__codelineno-0-4" id="__codelineno-0-4" name="__codelineno-0-4"></a>python3<span class="w"> </span>docs/scripts/mujoco_sysid.py<span class="w"> </span>fit<span class="w"> </span>delay
</span></code></pre></div>

**Nguồn**

<ul>
<li>MuJoCo 4.2.0: mục <a href="https://mujoco.readthedocs.io/en/stable/modeling.html">Delays</a> và README của <a href="https://github.com/google-deepmind/mujoco/tree/main/python/mujoco/sysid"><code>mujoco.sysid</code></a>.</li>
<li>IEEE Std 952. <em>Specification Format Guide and Test Procedure for Single-Axis Interferometric Fiber Optic Gyros</em>, phụ lục về Allan variance.</li>
<li>J. Tobin và cộng sự. <a href="https://arxiv.org/abs/1703.06907"><em>Domain Randomization for Transferring Deep Neural Networks from Simulation to the Real World</em></a>. IROS 2017.</li>
<li><a href="https://gazebosim.org/docs/all/releases">Gazebo Releases</a>, <a href="https://gazebosim.org/docs/all/ros_installation">Installing Gazebo with ROS</a>, <a href="https://github.com/gazebosim/ros_gz">ros_gz README</a>.</li>
<li><a href="https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html">Isaac Sim Requirements</a> (đọc qua kết quả tìm kiếm, 12/2026), <a href="https://github.com/isaac-sim/IsaacSim-ros_workspaces/blob/main/CHANGELOG.md">IsaacSim-ros_workspaces CHANGELOG</a>.</li>
<li><a href="https://github.com/google-deepmind/mujoco_warp">MuJoCo Warp README</a>.</li>
<li>Firmware và URDF của các repo trong <code>_references/</code>, đường dẫn ghi tại chỗ.</li>
</ul>

## Vận hành, tay máy với MoveIt 2 và đội xe {#op}

**Dùng cho:** <!--USED:OP-->

**Mức kiểm chứng**

- **Đã chạy** trong mô phỏng: `preflight`, `health_monitor`, `twist_mux`, `collision_monitor`, thí nghiệm giết từng node, hai xe trong một thế giới, MoveIt 2.5.9 với tay Panda mẫu.
- **Đã chạy** với tay 5 khớp `my_arm` của sách, phần cứng giả `mock_components`: mô hình (đối chiếu động học thuận với `manipulator_dls_ik.py` ở 50 tư thế, lệch dưới \(10^{-16}\) m), `joint_trajectory_controller`, đo bộ giải KDL trên 100 tư thế, gắp và đặt 10/10 vòng. 10 test.
- **Đã chạy bằng Python thuần**: khung CAN và phép tính tải bus, [`can_lab.py`](https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/can_lab.py).
- **Chạy một phần**: Docker. Build và test trong ảnh gốc đã chạy; Dockerfile đầy đủ thì chưa, vì máy thử không ra được `packages.ros.org`. File CI chưa chạy trên GitHub.
- **Chưa chạy**: tay servo thật (mọi số ghi "tay SO-101" lấy từ ghi chép khi dựng tay đó, trong bộ công cụ `robotics-toolkit`), bus CAN thật, EtherCAT, xe thật, SolidWorks, ROS 2 Jazzy. Cột Jazzy trong bảng chuyển bản lấy từ tài liệu.

**Nguồn**

- Pouya Mansournia, [*ROS 2: Zero to Robot*](https://pouya-mansournia.github.io/ros2-zero-to-robot/), giấy phép [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/): các chương về ra xe thật, an toàn, chẩn đoán, Docker và CI, MoveIt 2, nhiều robot, và phụ lục SolidWorks sang URDF. Sách dùng thứ tự và danh sách lỗi, viết lại code, bỏ các chỗ không hợp với Humble.
- Nav2: [chuyển từ Humble](https://docs.nav2.org/migration/Humble.html), [chuyển từ Iron](https://docs.nav2.org/migration/Iron.html). ros2_controllers: [chuyển sang Jazzy](https://control.ros.org/jazzy/doc/ros2_controllers/doc/migration.html).
- Ngày hết hỗ trợ: [endoflife.date](https://endoflife.date/ros-2), xem ngày 27/12/2026.
- MoveIt 2: [tài liệu Humble](https://moveit.picknik.ai/humble/doc/examples/examples.html), mục Setup Assistant và Move Group C++ Interface. ros2_controllers: [joint_trajectory_controller, Humble](https://docs.ros.org/en/humble/p/joint_trajectory_controller), [cách nội suy giữa các điểm](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html). Hành vi trong bài lấy từ kết quả chạy, không chỉ từ tài liệu.
- D. Coleman, I. Sucan, S. Chitta, N. Correll, *Reducing the Barrier to Entry of Complex Robotic Software: a MoveIt! Case Study*, JOSER, 2014.

## Repo A {#r1}

**Dùng cho:** <!--USED:R1-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: số liệu truyền động, đảo chiều, độ trễ, trượt bánh lấy từ <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/repo_a_drive_lab.py"><code>repo_a_drive_lab.py</code></a>, 8 test, trong đó có test đối chiếu với C++ gốc và test trên twin MuJoCo dựng từ URDF gốc.</li>
<li><strong>Chỉ đọc code</strong>: firmware FreeRTOS và micro-ROS, launch, YAML, <code>launch</code> của <code>nav2_bringup</code> nhánh <code>humble</code>.</li>
<li><strong>Lời tác giả repo</strong>: xe chạy thật, bản đồ thật. Tôi không có xe để kiểm lại.</li>
<li><strong>Giả định</strong>: hằng số thời gian động cơ 80 ms, ma sát lốp 0.9, mô-men hãm 0.6 N·m. Chưa đo trên xe thật, nên các con số phụ thuộc chúng cho biết <strong>xu hướng và bậc độ lớn</strong>.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>python3<span class="w"> </span>docs/scripts/repo_a_drive_lab.py<span class="w">        </span><span class="c1"># khoảng 25 giây; từng mục: limits reverse latency stamps slip lowspeed mujoco</span>
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_repo_a_drive_lab.py<span class="w"> </span>docs/scripts/test_bench_metrics.py
</span></code></pre></div>

**Nguồn**

<ul>
<li>Mã nguồn repo ở commit ghi trong <a href="../00_audit_inventory/">bản kiểm kê</a>, đọc trực tiếp.</li>
<li><code>nav2_bringup/launch/navigation_launch.py</code>, nhánh <code>humble</code>: <a href="https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/launch/navigation_launch.py">https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/launch/navigation_launch.py</a></li>
<li>REP-103: <a href="https://www.ros.org/reps/rep-0103.html">https://www.ros.org/reps/rep-0103.html</a>, REP-105: <a href="https://www.ros.org/reps/rep-0105.html">https://www.ros.org/reps/rep-0105.html</a>, REP-117: <a href="https://www.ros.org/reps/rep-0117.html">https://www.ros.org/reps/rep-0117.html</a></li>
<li>R. C. Coulter, <em>Implementation of the Pure Pursuit Path Tracking Algorithm</em>, CMU-RI-TR-92-01, 1992.</li>
</ul>

## Repo B {#r2}

**Dùng cho:** <!--USED:R2-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: mã gốc của repo, không sửa file nào, qua <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/repo_b_fleet_lab.py"><code>repo_b_fleet_lab.py</code></a>. Mọi biến thể là bản vá trong bộ nhớ. Mỗi cấu hình đội xe chạy 10 phút mô phỏng với 5 seed.</li>
<li><strong>Chỉ đọc code</strong>: cầu nối ROS 2 (chưa chạy với ROS 2 thật).</li>
<li><strong>Lời tác giả repo</strong>: 760 đến 800 kiện/giờ và khoảng cách nhỏ nhất 0.74 m (<code>_references/sorting-robot-sim/README.md:68</code>). Đo lại 10 phút, 5 seed: năng suất 736 ± 81, khớp một phần; khoảng cách nhỏ nhất 0.63, 0.64, 0.68, 0.76, 0.76 m, tức 3/5 lần thấp hơn con số của tác giả, xem <a href="../bai/repo-b-nang-cap/#roadmap">mục 30.3.1</a>.</li>
<li><strong>Chưa có</strong>: robot thật. Mọi thứ, kể cả "cảm biến", đọc từ trạng thái MuJoCo.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>python3<span class="w"> </span>docs/scripts/repo_b_fleet_lab.py<span class="w"> </span>--quick<span class="w">                     </span><span class="c1"># hình học, thời gian, khay, A*: khoảng 6 giây</span>
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/repo_b_fleet_lab.py<span class="w"> </span>--head-on<span class="w">                   </span><span class="c1"># hai robot qua logic cầu nối ROS: 5 giây</span>
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>docs/scripts/repo_b_fleet_lab.py<span class="w"> </span>--minutes<span class="w"> </span><span class="m">10</span><span class="w"> </span>--variant<span class="w"> </span>base<span class="w"> </span><span class="c1"># 6 đến 8 phút máy; biến thể: reverse, waits, turns</span>
</span></code></pre></div>

**Nguồn**

<ul>
<li>D. Silver, <em>Cooperative Pathfinding</em>, AIIDE 2005.</li>
<li>M. Phillips, M. Likhachev, <em>SIPP: Safe Interval Path Planning for Dynamic Environments</em>, ICRA 2011.</li>
<li>W. Hönig và cộng sự, <em>Multi-Agent Path Finding with Kinematic Constraints</em>, ICAPS 2016 (MAPF-POST).</li>
<li>K. Okumura và cộng sự, <em>Priority Inheritance with Backtracking for Iterative Multi-agent Path Finding</em>, IJCAI 2019.</li>
<li>J. Li và cộng sự, <em>Lifelong Multi-Agent Path Finding in Large-Scale Warehouses</em>, AAAI 2021 (RHCR).</li>
<li>J. D. C. Little, <em>A Proof for the Queuing Formula L = λW</em>, Operations Research, 1961.</li>
</ul>

## Repo C {#r3}

**Dùng cho:** <!--USED:R3-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: <code>kinematics.py</code>, <code>ibvs.py</code>, <code>planner.py</code> gốc của repo, nối vào mô hình của MoveIt Servo, <code>joint_trajectory_controller</code>, firmware và servo, qua <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/repo_c_ibvs_lab.py"><code>repo_c_ibvs_lab.py</code></a>. <code>motion.h</code> của firmware được biên dịch bằng g++ để đối chiếu.</li>
<li><strong>Chỉ đọc code</strong>: firmware, <code>ros2_control</code>, mã nguồn MoveIt Servo nhánh <code>humble</code>, thư viện <code>ESP32Servo</code> 3.0.5.</li>
<li><strong>Lời tác giả repo</strong>: mọi số đo trên robot thật (<code>_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md</code>). Repo không có thống kê tỉ lệ gắp.</li>
<li><strong>Giả định của tôi</strong>: trễ camera 90 ms, hằng số thời gian servo 40 ms, nhiễu tâm vật 0.7 px, servo hoàn hảo ngoài nấc PWM. Chưa đo.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>python3<span class="w"> </span>docs/scripts/repo_c_ibvs_lab.py<span class="w">          </span><span class="c1"># khoảng 40 giây; hoặc từng mục: servo budget pwm frames focal singular range gain grasp handeye</span>
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>-m<span class="w"> </span>pytest<span class="w"> </span>-q<span class="w"> </span>docs/scripts/test_repo_c_ibvs_lab.py
</span></code></pre></div>

**Nguồn**

<ul>
<li>F. Chaumette, S. Hutchinson, <em>Visual Servo Control, Part I</em>, IEEE RAM, 2006.</li>
<li>F. Park, B. Martin, <em>Robot Sensor Calibration: Solving AX = XB on the Euclidean Group</em>, IEEE TRA, 1994.</li>
<li>MoveIt Servo, nhánh <code>humble</code>, <code>servo_calcs.cpp</code>: <a href="https://github.com/moveit/moveit2/blob/humble/moveit_ros/moveit_servo/src/servo_calcs.cpp">https://github.com/moveit/moveit2/blob/humble/moveit_ros/moveit_servo/src/servo_calcs.cpp</a></li>
<li>ESP32Servo 3.0.5, <code>ESP32Servo.h</code>: <a href="https://github.com/madhephaestus/ESP32Servo/blob/3.0.5/src/ESP32Servo.h">https://github.com/madhephaestus/ESP32Servo/blob/3.0.5/src/ESP32Servo.h</a></li>
<li><code>easy_handeye2</code>: <a href="https://github.com/marcoesposito1988/easy_handeye2">https://github.com/marcoesposito1988/easy_handeye2</a></li>
</ul>

## Nâng cấp xe 4WD {#n1}

**Dùng cho:** <!--USED:N1-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: mọi con số trong các bảng, từ <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/amr_upgrades_lab.py"><code>amr_upgrades_lab.py</code></a> và <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/amr_lowlevel_lab.py"><code>amr_lowlevel_lab.py</code></a>, có 17 test.</li>
<li><strong>Là mô phỏng</strong>: vật rắn phẳng, ma sát Coulomb dưới 4 bánh. Chưa đo trên xe thật, chưa nạp firmware.</li>
<li><strong>Chỉ đọc</strong>: tham số Nav2 nhánh <code>humble</code>. Các đoạn YAML đề xuất chưa chạy với ROS 2 thật.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>python3<span class="w"> </span>docs/scripts/amr_upgrades_lab.py<span class="w"> </span>icr<span class="w"> </span>delay<span class="w"> </span>late<span class="w"> </span>tune<span class="w">   </span><span class="c1"># nhận diện: khoảng 25 giây</span>
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/amr_upgrades_lab.py<span class="w"> </span>adaptive<span class="w"> </span>vo<span class="w">           </span><span class="c1"># bộ lọc và vật cản động: khoảng 30 giây</span>
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>docs/scripts/amr_upgrades_lab.py<span class="w"> </span>ablation<span class="w">              </span><span class="c1"># bảng tổng: khoảng 1 phút</span>
</span><span id="__span-0-4"><a href="#__codelineno-0-4" id="__codelineno-0-4" name="__codelineno-0-4"></a>python3<span class="w"> </span>docs/scripts/amr_lowlevel_lab.py<span class="w">                       </span><span class="c1"># động cơ, pin, FreeRTOS: 3 giây</span>
</span></code></pre></div>

**Nguồn**

<ul>
<li>Edouard Renard, <a href="https://www.udemy.com/course/ros2-nav2-stack/">ROS 2 Nav2 (Navigation 2 Stack), with SLAM and Navigation</a>, Udemy. Chỉ dùng tên và chủ đề công khai của khóa.</li>
<li>J. L. Martínez, A. Mandow, J. Morales, S. Pedraza, A. García-Cerezo, <em>Approximating Kinematics for Tracked Mobile Robots</em>, IJRR 24(10), 2005: mô hình ICR cho xe trượt.</li>
<li>A. Mandow và cộng sự, <em>Experimental Kinematics for Wheeled Skid-Steer Mobile Robots</em>, IROS 2007.</li>
<li>P. Fiorini, Z. Shiller, <em>Motion Planning in Dynamic Environments Using Velocity Obstacles</em>, IJRR 17(7), 1998.</li>
<li>J. Borenstein, L. Feng, <em>Measurement and Correction of Systematic Odometry Errors in Mobile Robots</em>, 1996; Y. Koren, <em>Cross-Coupled Biaxial Computer Control</em>, 1980.</li>
<li>M. Joseph, P. Pandya, <em>Finding Response Times in a Real-Time System</em>, The Computer Journal 29(5), 1986.</li>
<li><a href="https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/params/nav2_params.yaml"><code>nav2_params.yaml</code></a> và <a href="https://github.com/ros-navigation/navigation2/blob/humble/nav2_mppi_controller/README.md">README của MPPI</a>, nhánh <code>humble</code>.</li>
</ul>

## Bánh Mecanum {#n2}

**Dùng cho:** <!--USED:N2-->

**Mức kiểm chứng**

<ul>
<li><strong>Đã chạy</strong>: mọi số liệu, từ <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/mecanum_lab.py"><code>mecanum_lab.py</code></a>. Header firmware <a href="https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/scripts/mecanum_kinematics.h"><code>mecanum_kinematics.h</code></a> đã biên dịch bằng g++ và khớp với bản Python. 23 test.</li>
<li><strong>Là mô phỏng</strong>: vật rắn phẳng với ma sát Coulomb dọc trục con lăn. Các kết luận quan trọng được kiểm lại bằng MuJoCo với đủ 40 con lăn.</li>
<li><strong>Giả định</strong>: <span class="arithmatex">\(\mu=0.6\)</span>, hệ số cản con lăn <span class="arithmatex">\(\mu_r=0.06\)</span>, độ mềm tiếp xúc <span class="arithmatex">\(v_s=0.06\)</span> m/s, tải dồn chéo do sàn 1.5 N.</li>
<li><strong>Chỉ đọc code</strong>: Nav2, <code>mecanum_drive_controller</code>, Gazebo nhánh Humble. YAML chưa chạy với ROS 2 thật.</li>
</ul>

**Chạy lại**

<div class="language-bash highlight"><pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>python3<span class="w"> </span>docs/scripts/mecanum_lab.py<span class="w"> </span>kin<span class="w"> </span>layout<span class="w"> </span>fault<span class="w"> </span>scale<span class="w"> </span>load<span class="w"> </span>floor<span class="w"> </span>energy<span class="w">   </span><span class="c1"># 5 giây</span>
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a>python3<span class="w"> </span>docs/scripts/mecanum_lab.py<span class="w"> </span>odom<span class="w"> </span>ekf<span class="w"> </span>track<span class="w">                             </span><span class="c1"># khoảng 25 giây</span>
</span><span id="__span-0-3"><a href="#__codelineno-0-3" id="__codelineno-0-3" name="__codelineno-0-3"></a>python3<span class="w"> </span>docs/scripts/mecanum_lab.py<span class="w"> </span>mujoco<span class="w"> </span>truth<span class="w">                               </span><span class="c1"># 10 giây, cần pip install mujoco</span>
</span></code></pre></div>

**Nguồn**

<ul>
<li>Mã nguồn đã đọc, nhánh Humble: <a href="https://github.com/ros-navigation/navigation2/blob/humble/nav2_amcl/src/motion_model/omni_motion_model.cpp"><code>omni_motion_model.cpp</code></a>, <a href="https://github.com/ros-navigation/navigation2/tree/humble/nav2_mppi_controller"><code>nav2_mppi_controller</code></a>, <a href="https://github.com/ros-navigation/navigation2/blob/humble/nav2_velocity_smoother/src/velocity_smoother.cpp"><code>velocity_smoother.cpp</code></a>, <a href="https://github.com/ros-controls/ros2_controllers/tree/humble/mecanum_drive_controller"><code>mecanum_drive_controller</code></a>.</li>
<li>Gazebo Fortress: <a href="https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/examples/worlds/mecanum_drive.sdf"><code>mecanum_drive.sdf</code></a>.</li>
<li>P. F. Muir, C. P. Neuman, <em>Kinematic Modeling for Feedback Control of an Omnidirectional Wheeled Mobile Robot</em>, ICRA 1987.</li>
<li>H. Taheri, B. Qiao, N. Ghaeminezhad, <em>Kinematic Model of a Four Mecanum Wheeled Mobile Robot</em>, IJCA 113(3), 2015.</li>
<li>K. M. Lynch, F. C. Park, <em>Modern Robotics</em>, chương 13: động học xe bánh lăn tổng quát.</li>
<li>Edouard Renard, <a href="https://www.udemy.com/course/ros2-nav2-stack/">ROS 2 Nav2</a> và <a href="https://www.udemy.com/course/ros2-tf-urdf-rviz-gazebo/">TF, URDF, RViz, Gazebo</a>, Udemy: chỉ dùng tên và chủ đề công khai.</li>
</ul>
