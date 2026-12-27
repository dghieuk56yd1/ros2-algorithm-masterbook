# Làm thêm: tám ca bệnh tự gây ra

Bảng ở trên chỉ dính vào đầu khi bạn đã gặp từng dòng ít nhất một lần. Cách nhanh nhất là **tự gây ra lỗi** ở chỗ an toàn. Mỗi ca khoảng hai phút: gõ, đọc thông báo, **đoán** trước khi mở lời giải.

```bash
mkdir -p ~/phong-benh && cd ~/phong-benh
```

### Ca 1. File có đó mà không chạy được

```text
$ printf '#!/bin/bash\necho hello\n' > chao.sh
$ ./chao.sh
bash: ./chao.sh: Permission denied
$ echo $?
126
```

??? question "Chẩn đoán và chữa"
    `ls -l chao.sh` in `-rw-r--r--`: không có chữ `x`. Chữa: `chmod +x chao.sh`. Mã 126 nghĩa là "tìm thấy nhưng không chạy được", 127 là "không tìm thấy". Nhớ hai số này, `systemctl status` hay in chúng.

    Trong ROS 2: node Python mới viết báo `No executable found` cũng có thể chỉ vì thiếu chữ `x`.

### Ca 2. Đứng ngay trong thư mục mà vẫn `command not found`

```text
$ chao.sh
chao.sh: command not found
```

??? question "Chẩn đoán và chữa"
    Shell chỉ tìm lệnh trong các thư mục của `$PATH`, và thư mục hiện tại không nằm trong đó. Gõ `./chao.sh` để nói rõ "ở đây". Vì sao Linux làm vậy? Để không ai lừa bạn bằng cách đặt một file tên `ls` trong thư mục tải về.

### Ca 3. File rõ ràng có đó, có quyền, mà máy bảo không có

```text
$ printf '#!/bin/bash\r\necho hello\r\n' > win.sh; chmod +x win.sh
$ ./win.sh
bash: ./win.sh: cannot execute: required file not found
```

Trên Ubuntu 22.04 câu báo là `/bin/bash^M: bad interpreter: No such file or directory`.

??? question "Chẩn đoán và chữa"
    ```text
    $ file win.sh
    win.sh: Bourne-Again shell script, ASCII text executable, with CRLF line terminators
    ```
    File soạn trên Windows, cuối mỗi dòng có thêm ký tự vô hình `\r`. Linux đi tìm chương trình tên `/bin/bash\r`, và đúng là không có. Chữa: `sed -i 's/\r$//' win.sh`. Tránh hẳn: đặt trình soạn thảo ở chế độ **LF**.

### Ca 4. Cổng đang bận

```text
$ python3 -m http.server 8123 &
$ python3 -m http.server 8123
OSError: [Errno 98] Address already in use
```

??? question "Chẩn đoán và chữa"
    ```text
    $ fuser 8123/tcp
    8123/tcp:            22286
    $ kill 22286
    ```
    Gọi `fuser` lần nữa: không in gì, cổng đã rảnh. Với robot, thủ phạm thường là chính micro-ROS agent hay driver LiDAR bạn **bật từ sáng rồi quên**. Hỏi ai giữ cổng trước khi đổi số cổng.

### Ca 5. Biến đặt rồi mà chương trình không thấy

```text
$ A=1;        bash -c 'echo "[$A]"'
[]
$ export B=1; bash -c 'echo "[$B]"'
[1]
```

??? question "Chẩn đoán và chữa"
    Không có `export` thì biến chỉ sống trong shell này, chương trình con không thấy. `ROS_DOMAIN_ID=7` rồi xuống dòng gõ `ros2 run ...` là đúng lỗi này: node vẫn chạy ở domain 0, và bạn mất nửa tiếng nghi mạng. Mở terminal mới thì mất cả hai, muốn giữ thì ghi vào `~/.bashrc`.

### Ca 6. Tên file có dấu cách

```text
$ f="ban do.txt"; echo xin chao > "$f"
$ cat $f
cat: ban: No such file or directory
cat: do.txt: No such file or directory
```

??? question "Chẩn đoán và chữa"
    Shell cắt chuỗi ở dấu cách rồi mới giao cho `cat`. Viết `cat "$f"`. Quy tắc: **mọi** biến trong script đều để trong ngoặc kép. Hãy nghĩ tới `rm -r $thu_muc` với tên thư mục có dấu cách.

### Ca 7. Xóa một thư mục

```text
$ mkdir a; touch a/x
$ rm a
rm: cannot remove 'a': Is a directory
$ rmdir a
rmdir: failed to remove 'a': Directory not empty
```

??? question "Chẩn đoán và chữa"
    `rmdir` chỉ xóa thư mục **rỗng**, và đó là tính năng: nó không bao giờ làm mất gì. `rm -r a` xóa cả cây, không hỏi, không có thùng rác. Tập thói quen `ls a` trước, và `rm -ri a` khi chưa chắc.

### Ca 8. Chương trình "treo", hay chỉ bị dừng?

```text
$ sleep 100
^Z
[1]+  Stopped                 sleep 100
$ ps -o pid,stat,etime,cmd -p $(pgrep sleep)
    PID STAT     ELAPSED CMD
  22310 T          00:03 sleep 100
```

??? question "Chẩn đoán và chữa"
    Ctrl+Z **không** tắt chương trình mà cho nó ngủ (cột STAT là `T`). Nó vẫn giữ cổng, vẫn giữ `/dev/ttyUSB0`. Bật lại cái mới là ra Ca 4. `fg` để đánh thức, rồi Ctrl+C để tắt thật. Nhìn chữ ở cột STAT: `S` đang chờ việc (bình thường), `R` đang tính, `T` bị dừng, `D` kẹt chờ phần cứng, `Z` đã chết mà cha chưa dọn.

**Dọn phòng:** `cd ~ && rm -r ~/phong-benh`.

Làm hết tám ca trong một buổi. Một tuần sau làm lại, lần này **không** mở lời giải. Đúng bảy ca trở lên thì sang chương 2.
