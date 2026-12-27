# Chương 3. Tự viết node ROS 2

Bạn đã biết soi robot của người khác. Giờ tự viết: từ một node tối giản tới một **cổng an toàn** dừng xe trước vật cản, có test. Cần Python cơ bản: hàm, class, `self`. Lượt 1 để lại bài C++ cho lần sau.

## Nhớ lại trước khi vào {#recall}

Trả lời trong đầu rồi mới mở đáp án.

??? question "Lệnh vận tốc nên gửi bằng topic hay service?"
    Topic. Dữ liệu chảy đều, bên gửi không chờ ai trả lời. Service dành cho một câu hỏi, một câu trả lời. Quên thì xem lại [bài 2.4](../../bai/service-action-cli.md).

??? question "Đổi tốc độ tối đa của node đang chạy mà không sửa code thì dùng gì?"
    Parameter, bằng `ros2 param set`. Quên thì xem lại [bài 2.4](../../bai/service-action-cli.md).

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Chuẩn bị {#chuan-bi}

<p>Toàn bộ code của chương nằm trong thư mục <code>docs/scripts/my_robot_ws/src</code>. Chép vào workspace của bạn rồi build, đứng ở thư mục gốc của sách:</p>

<div class="language-bash highlight">

<pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>mkdir<span class="w"> </span>-p<span class="w"> </span>~/ros2_ws/src<span class="w"> </span><span class="o">&amp;&amp;</span><span class="w"> </span>cp<span class="w"> </span>-r<span class="w"> </span>docs/scripts/my_robot_ws/src/*<span class="w"> </span>~/ros2_ws/src/
</span></code></pre></div>

<div class="language-bash highlight">

<pre><span></span><code><span id="__span-1-1"><a href="#__codelineno-1-1" id="__codelineno-1-1" name="__codelineno-1-1"></a><span class="nb">cd</span><span class="w"> </span>~/ros2_ws<span class="w"> </span><span class="o">&amp;&amp;</span><span class="w"> </span>colcon<span class="w"> </span>build<span class="w"> </span>--symlink-install<span class="w"> </span><span class="o">&amp;&amp;</span><span class="w"> </span><span class="nb">source</span><span class="w"> </span>install/setup.bash
</span></code></pre></div>

<p>Robot giả chạy ở một terminal riêng. <code>direct_scan:=true</code> để nó tự phát <code>/scan</code>, không cần package của repo A:</p>

<div class="language-bash highlight">

<pre><span></span><code><span id="__span-2-1"><a href="#__codelineno-2-1" id="__codelineno-2-1" name="__codelineno-2-1"></a>python3<span class="w"> </span>docs/scripts/fake_esp32_base.py<span class="w"> </span>--ros-args<span class="w"> </span>-p<span class="w"> </span>direct_scan:<span class="o">=</span><span class="nb">true</span>
</span></code></pre></div>

<p>Đây là thứ ta sẽ xây:</p>

<pre class="mermaid"><code>flowchart LR
    P["pulse&lt;br/&gt;(3.2)"] --&gt;|"/cmd_vel_in"| G["safety_gate&lt;br/&gt;(3.3, 3.4, 3.5)"]
    D["drive_distance&lt;br/&gt;(3.6)"] --&gt;|"/cmd_vel_in"| G
    G --&gt;|"/cmd_vel"| R["robot"]
    R --&gt;|"/scan"| G
    R --&gt;|"/odom"| D</code></pre>

<p>Mọi node trong chương là <code>[Đề xuất mới - chưa có trong repo gốc]</code>.</p>

## Qua chương khi {#gate}

<!--GATE-->
