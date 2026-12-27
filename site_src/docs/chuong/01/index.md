# Chương 1. Linux cho robot

Robot không chạy được thường **không** phải do thuật toán. Cổng USB đổi tên, thiếu quyền, tường lửa chặn, node cũ chưa chết: tất cả nằm ở Linux. Chương này đi từ cây thư mục đến script bật cả robot, trên **Ubuntu 22.04 LTS**. Chưa cần biết gì trước.

## Các bài trong chương {#lessons}

<!--LESSONS-->

## Phòng tập {#phong-tap}

<p>Mọi ví dụ dùng hai máy này. Địa chỉ là của phòng thử, không phải của repo nào.</p>

<table>
<thead>
<tr>
<th>Máy</th>
<th>Vai trò</th>
<th>IP</th>
<th>User</th>
</tr>
</thead>
<tbody>
<tr>
<td><code>laptop</code></td>
<td>Chạy workspace repo A, RViz</td>
<td>192.168.50.10</td>
<td><code>robot</code></td>
</tr>
<tr>
<td><code>pi</code></td>
<td>Máy thứ hai trên robot</td>
<td>192.168.50.20</td>
<td><code>robot</code></td>
</tr>
</tbody>
</table>

## Cách đọc một lệnh {#cach-doc-mot-lenh}

<p>Mọi lệnh có cùng khung:</p>

<div class="language-text highlight">

<pre><span></span><code><span id="__span-0-1"><a href="#__codelineno-0-1" id="__codelineno-0-1" name="__codelineno-0-1"></a>sudo   journalctl   -u amr-bringup   -n 20   --no-pager
</span><span id="__span-0-2"><a href="#__codelineno-0-2" id="__codelineno-0-2" name="__codelineno-0-2"></a> (1)      (2)            (3)          (3)       (4)
</span></code></pre></div>

<ol>
<li><code>sudo</code>: chạy lệnh phía sau với quyền <code>root</code>.</li>
<li>Tên chương trình, shell tìm nó theo <code>PATH</code>.</li>
<li>Cờ ngắn, một dấu gạch, có thể kèm giá trị. Nhiều cờ không có giá trị viết dồn được: <code>ls -l -a</code> là <code>ls -la</code>.</li>
<li>Cờ dài, hai dấu gạch.</li>
</ol>

<p>Quên cờ thì gõ <code>lệnh --help</code>, <code>man lệnh</code> (thoát bằng <code>q</code>), hoặc <code>help cd</code> cho lệnh có sẵn trong shell. Phím <code>Tab</code> điền nốt tên, <code>Ctrl+R</code> tìm lệnh đã gõ.</p>

## Qua chương khi {#gate}

<!--GATE-->
