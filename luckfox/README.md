# Máy kiểm tra nút điện thoại trên Luckfox Lume (T153) và 5-DSI-TOUCH-B

Cùng mã nguồn với firmware ESP32-P4 (`firmware/components`, `firmware/main`), build thành một chương trình Linux tên `ehmi`. Thư mục này chứa phần thay cho ESP-IDF; khởi đầu là bản sao `luckfox/` của dự án EthercatHMI.

**Trạng thái (2026-12-23):** đã build, đã chạy bản ARM với phần cứng giả lập, đã có image; màn hình đã lên trên board thật. Từ 2026-12-28 đã chạy trên máy thật với servo, loadcell, card IO và màn 10.1"; phần chưa thử ở mục 6.

## 1. Phần cứng

| Thành phần | Chi tiết |
|---|---|
| Module | Luckfox Lume, Allwinner T153, Linux 5.10, 2 cổng Ethernet |
| Màn hình | Waveshare 5-DSI-TOUCH-B **V1** (SKU 33898, hoặc 33904 có vỏ), 720×1280, HX8394, 2 lane. HMI chạy ngang 1280×720. |
| Bản V2 của màn hình | SKU 36610, 36694: driver khác, image V1 **không** dùng được. Build lại với tham số `v2`. |
| Nguồn màn hình | 5 V, ít nhất 0,5 A |

### Đấu dây, header 40 chân

Rút nguồn trước khi đấu. Mọi tín hiệu là 3,3 V.

| Chân | T153 | Nối với |
|---|---|---|
| 1 hoặc 17 | 3,3 V | nguồn ADS1220 |
| 19 | PD12 | ADS1220 DIN (MOSI) |
| 21 | PD13 | ADS1220 DOUT (MISO) |
| 23 | PD11 | ADS1220 SCLK |
| 24 | PD10 | ADS1220 CS |
| 11 | PD16 | ADS1220 DRDY |
| 15 | PD14, UART3 TX | board IO PA10 (RX) |
| 13 | PD15, UART3 RX | board IO PA9 (TX) |
| 16 | PC7, UART6 RX | MAX3232 R1OUT (máy quét QR) |
| 6, 9, 14, 20, 25, 30, 34, 39 | GND | GND của từng mạch |

- **Không dùng** chân 32 và 40 (reset của hai PHY Ethernet), chân 8 và 10 (console Linux, 115200).
- `eth0`: mạng LAN (SSH, DHCP). `eth1`: cổng IN của servo đầu tiên. Image tắt DHCP trên `eth1`.
- Bản này không xuất đồ thị qua cổng serial ra PC (bỏ từ 2026-12-23; bản ESP32 vẫn có).

## 2. Nạp image

| File | Nạp vào | Công cụ (Windows) |
|---|---|---|
| `t153_linux_luckfox_lume_uart0_sdboot.img` | thẻ microSD | PhoenixCard, chế độ khởi động (Startup) |
| `t153_linux_luckfox_lume_uart0.img` | NAND trên board | PhoenixSuit, giữ nút FEL khi cắm USB-C |

Nên thử bằng thẻ microSD trước: NAND giữ nguyên, rút thẻ ra là về hệ cũ. Nạp NAND sẽ **xoá toàn bộ** dữ liệu trên NAND, gồm cả `/opt/ehmi/data`.

SSH: `root`, mật khẩu mặc định của Luckfox. Đổi mật khẩu trước khi đưa máy vào mạng của khách hàng.

### Màn 10.1-DSI-TOUCH-B trên image gốc của Luckfox (2026-12-28)

Màn 10.1" này cũng là 720×1280, 2 lane, cảm ứng GT9271, nên HMI vẫn 1280×720 và cùng một chương trình. Mạch đã được nạp image gốc cho màn này, không phải image do `build_image.sh` làm. Image gốc tắt SPI1, UART3 và UART6; hai file sau bật lại lúc khởi động, không ghi vào vùng boot:

- `rootfs/ehmi-ports.dts`: overlay; dịch ngay trên mạch: `dtc -@ -I dts -O dtb -o /opt/ehmi/ehmi-ports.dtbo ehmi-ports.dts`.
- `rootfs/S85ehmi-ports` -> `/etc/init.d/`: nạp overlay trước `S90ehmi`.

Cần thêm: `denyinterfaces eth1` trong `/etc/dhcpcd.conf`, bỏ `/etc/init.d/S71lvgl_launcher`. Hai file gốc giữ ở `/opt/ehmi/goc`. **`lume.ps1 deploy` chưa chép hai file của overlay**; nạp lại image thì phải cài lại chúng và khôi phục `/opt/ehmi/data`. `build_image.sh` chưa có cấu hình cho màn 10.1".

## 3. Kiểm tra lần đầu

Làm khi **chưa cấp nguồn động lực cho servo**. Lệnh chạy trên board qua SSH.

1. Màn hình sáng, chữ đúng chiều, chạm đúng chỗ (`ehmi-cmd touchlog`). Ngược chiều thì xem mục 4.
2. `ehmi-cmd mio`: board IO trả lời, 0 lỗi. Nhấn từng nút, nhả EMG và xem trạng thái đổi.
3. `ehmi-cmd lc`: khoảng 1000 SPS, 0 lỗi SPI. Sau đó hiệu chuẩn lại loadcell.
4. Rút dây board IO: phải báo M201 và dừng khẩn.
5. `ehmi-cmd topo`: thấy đủ servo. Xem dòng chu kỳ trong `/var/log/ehmi.log`: bad WKC và overruns phải bằng 0.
6. Chỉ sau các bước trên mới bật servo và chạy trục với tốc độ thấp.

Recipe, hiệu chuẩn và topology của board ESP32 **không** tự chuyển sang; phải dạy và nhập lại.

## 4. Cấu hình

Đặt trong `/opt/ehmi/ehmi.env`, mỗi dòng `TÊN=giá trị`, rồi `/etc/init.d/S90ehmi restart`.

| Biến | Mặc định | Ý nghĩa |
|---|---|---|
| `EHMI_ROTATION` | 270 | chiều màn hình; 90 là lật ngược. Cảm ứng xoay theo. |
| `EHMI_TOUCH_FLIP` | trống | `x`, `y` hoặc `xy`: đảo trục cảm ứng |
| `EHMI_ECAT_IF` | eth1 | cổng EtherCAT; đừng đặt là cổng đang SSH. Đổi thì sửa cả `denyinterfaces` trong `/etc/dhcpcd.conf`. |
| `EHMI_RT_CPU` | 3 | CPU dành cho chu kỳ EtherCAT |
| `EHMI_IOB_TTY`, `EHMI_QR_TTY` | `/dev/ttyAS3`, `/dev/ttyAS6` | cổng UART |
| `EHMI_ADC_SPI`, `EHMI_ADC_DRDY` | `/dev/spidev1.0`, 112 | ADS1220 |
| `EHMI_TOUCH_DEV`, `EHMI_BACKLIGHT`, `EHMI_FBDEV`, `EHMI_RTC`, `EHMI_GPIOCHIP` | tự tìm | thiết bị khác |
| `EHMI_DATA` | `/opt/ehmi/data` | recipe, hiệu chuẩn, lịch sử, cách mở VNC (`vnc.pw`) |
| `EHMI_CARD` | tự tìm | thẻ nhớ: tên thiết bị khác trong `/dev` |
| `EHMI_VNC_IF` | eth0 | cổng mạng cho VNC; không đặt là cổng servo |

Log: `/var/log/ehmi.log` (lần chạy trước: `.log.1`). Lệnh console giống ESP32: `ehmi-cmd "<lệnh>"`.

### Màn hình máy trên PC (VNC)

Xem và bấm màn hình máy từ PC trong cùng mạng LAN bằng TightVNC Viewer.

1. Nối cổng LAN (`eth0`) của mạch vào router hoặc switch có DHCP, chung mạng với PC. Cổng servo (`eth1`) giữ nguyên.
2. Xem IP ở Settings > About, dòng LAN. Trên PC mở TightVNC Viewer, gõ `<IP>::5900`. Không hỏi mật khẩu (2026-12-28).

Cắm thẳng mạch vào PC, không có router: dòng LAN hiện `169.254.x.x`. PC đặt IP tĩnh thì phải thêm một đường tới địa chỉ đó, trong PowerShell quyền admin: `New-NetRoute -DestinationPrefix <IP>/32 -InterfaceAlias "<cổng mạng cắm vào mạch>" -NextHop 0.0.0.0` (đã thử 2026-12-28).

**Ai trong mạng LAN cũng vào được màn hình máy.** Trước khi đưa máy vào mạng của khách hàng nên đặt mật khẩu, 6 đến 8 ký tự: `ssh root@<IP> 'ehmi-cmd vnc password <mật khẩu>'`. `ehmi-cmd vnc open` bỏ mật khẩu, `ehmi-cmd vnc off` tắt hẳn, `ehmi-cmd vnc` xem trạng thái. Nạp chương trình mới vẫn giữ cách đã đặt. Mỗi lúc chỉ một PC xem được. Khi có người xem, thanh trên cùng hiện "Remote: <IP của PC>".

- **Bị khóa từ xa:** START, ORG, Test, Find contact, Jog, bật/tắt servo, Reset, giữ/nhả điện thoại, Force outputs, phanh, chuyển sang AUTO, cài đặt nút STOP và cảm biến điện thoại. Người ngồi ở PC không thấy có ai đang để tay trong máy hay không.
- **Làm được từ xa:** xem, STOP, chuyển sang MANUAL (cần mật khẩu của máy), recipe và các cài đặt khác. STOP này không thay cho nút EMG.
- **Mở khóa (2026-12-29):** chạm vào nhãn "Remote: <IP>" trên màn hình **của máy**, bấm This time (cho lần kết nối này) hoặc Always (mọi lần kết nối sau, lưu trong máy, không có hạn 10 phút; dừng khẩn cấp thì khóa tới khi RESET tại máy). PC bấm được START, INIT, ORG, RESET, AUTO, servo, kẹp, Test, Find contact và Jog từng bước; nhãn đổi thành "PC control ON". Tự khóa lại khi PC ngắt kết nối, sau 10 phút PC không bấm gì, khi nhấn EMG, hoặc khi chạm vào nhãn. PC không tự mở khóa được.
- **Vẫn khóa dù đã mở:** Jog giữ nút (mất mạng thì nút còn bị coi là đang giữ tới 11 giây), Force outputs, phanh, cài đặt nút STOP và cảm biến điện thoại.
- Thử lại phần khóa trên PC, không cần máy: `test/remote_test.sh` (chạy sau `tools/build_wsl.sh`).
- Thử lỗi đơ màn hình do nhãn "..." (`port/label_copy_lume.c`): `test/label_test.sh`, cũng chạy sau `tools/build_wsl.sh`.
- **Người đứng tại máy được ưu tiên:** chạm vào màn hình máy thì chuột từ PC mất tác dụng, đến 3 giây sau khi nhấc tay.
- VNC không mã hóa hình ảnh: chỉ dùng trong mạng nội bộ, không mở ra Internet.

Mã nguồn: máy chủ ở `port/vnc_lume.c`, phần khóa ở `hmi/hmi_remote_lume.c`. **Thêm hàm mới làm máy chuyển động thì phải thêm vào danh sách khóa** trong file đó và trong `CMakeLists.txt` (`--wrap`).

VNC chạy ở mức ưu tiên thấp nhất, không dùng CPU của EtherCAT, gửi tối đa 10 hình mỗi giây và chỉ gửi phần thay đổi. Không có người xem thì không tốn CPU.

### Kết quả ra thẻ nhớ và USB

Settings > Results and USB, hàng "Save to memory card" (mặc định bật).

- Dùng thẻ microSD **FAT32** (thẻ exFAT cũng gắn được, chưa thử). Mỗi điện thoại đo xong thành một dòng trong `RESULTS/<ngày>_<mã hàng>.csv` (ví dụ `2026-12-29_Phone_Frame.csv`) trên thẻ.
- Bản gốc vẫn là lịch sử trong bộ nhớ của máy (khoảng 23.000 điện thoại). Thẻ được ghi từ đó: không có thẻ, thẻ lỗi hoặc đầy thì kết quả chờ trong máy, cắm thẻ vào là tự ghi bù, kể cả sau khi tắt nguồn. Chỗ đã ghi tới đâu nằm ở `/opt/ehmi/data/nvs/result/card_pos`.
- **Copy to USB:** chép các file trên thẻ sang USB, thư mục `RESULTS`. Lần sau chỉ chép phần mới. Không ghi đè file nào trên USB: file trùng tên nhưng khác nội dung (thẻ khác) thành `..._2.csv`.
- **Eject** trước khi rút thẻ. Rút thẳng thì các dòng đã ghi vẫn còn.
- Không có thẻ, thẻ hỏng hay đầy: cảnh báo W306, máy vẫn chạy.
- File trên thẻ bị hỏng đuôi vì mất điện: máy ghi tiếp sang file `..._2.csv`.
- Lệnh: `ehmi-cmd res` (trạng thái), `res card on|off|copy|eject|test`.
- **Không dùng thẻ từng nạp image khởi động** (`..._sdboot.img`), kể cả đã format nhanh: phần khởi động nằm ngoài phân vùng nên mạch có thể vẫn tìm cách chạy từ thẻ đó.

Mã nguồn: `port/card_lume.c` (nhận và gắn thẻ), `components/result/result_files.c` (ghi, chép), phần "Memory card" trong `result.c`. Bài thử: `test/files_test.c`.

## 5. Build

Chỉ đổi phần mềm thì không cần nạp lại image:

```powershell
luckfox\tools\lume.ps1 build                        # build ngay trên PC này (Ubuntu trong WSL), không cần NAS
luckfox\tools\lume.ps1 build -Nas root@<NAS>        # hoặc build trong container lume-build-watch trên NAS
luckfox\tools\lume.ps1 deploy -Board root@<IP>      # chép vào board và chạy lại
```

- Build trên PC (`tools/build_wsl.sh`): lần đầu tự tải bộ biên dịch khoảng 65 MB vào `/root/lume` trong WSL, không cài gì vào hệ thống. File build ra là bản liên kết tĩnh nên không phụ thuộc glibc trên board. Đã chạy thử bằng bộ giả lập ARM trên PC (2026-12-27), **chưa chạy trên board thật**.
- Build cần LVGL trong `firmware/managed_components` (có sau một lần build ESP32), hoặc của dự án máy đồng hồ ở thư mục `8` bên cạnh, hoặc `-Lvgl <thư mục>`.
- **Nạp qua cổng LAN (`eth0`), không qua cổng servo (`eth1`).** `S90ehmi` xóa địa chỉ của `eth1` lúc khởi động, nên nạp qua `eth1` thì chương trình vẫn được chép và chạy nhưng SSH bị ngắt; muốn vào lại phải cắm dây sang `eth0` hoặc khởi động lại mạch (gặp ngày 2026-12-27). Cắm thẳng mạch vào PC, không có DHCP, thì tìm mạch bằng địa chỉ IPv6 `fe80::`.
- `deploy` giữ chương trình đang chạy trước đó thành `/opt/ehmi/ehmi.old`. Muốn quay lại: `mv /opt/ehmi/ehmi.old /opt/ehmi/ehmi`, rồi `/etc/init.d/S90ehmi restart`.

Đổi màn hình, chân hoặc kernel thì build image, chạy trong container bằng user `build`:

```bash
bash /work/phone-src/luckfox/image/build_image.sh /work/Lume-sdk /work/phone-build/ehmi.stripped v1
```

SDK này là bản sao riêng của máy (`lume-build-watch`), tách khỏi SDK của EthercatHMI đang cấu hình cho màn 9". Lần build lại mất khoảng 2 phút.

Xem giao diện trên PC: `SIM_BOARD=lume python tools/hmi_sim/sim_build.py run`, chạy từ `firmware`.

### Khác với bản ESP32

- FreeRTOS chạy trên thread Linux: "core 1" là CPU 3; tác vụ từ mức ưu tiên 5 trở lên chạy SCHED_FIFO.
- LVGL vẽ bằng ba thread trên các CPU còn lại, có NEON. Xoay hình theo khối 8×8 bằng NEON, chia cho hai thread; chờ khung hình ở thread riêng (`board/board_display_lume.c`).
- NVS, `mstore` và lịch sử là file trong `/opt/ehmi/data`.
- `ecx_mbxreceive()` của SOEM có một bản sửa lúc build (`CMakeLists.txt`): bản gốc đọc vào con trỏ NULL sau một lỗi mailbox, trên Linux sẽ làm chương trình dừng.
- `ehmi` thoát thì `S90ehmi` chạy lại sau 2 giây.

## 6. Đã kiểm và chưa kiểm

Đã kiểm:

- Test trên PC và simulator 14 trang ở 1280×720.
- Trên board thật (2026-12-23): kéo trang Thông tin đạt 60–65 khung/giây (trước khi tối ưu: 15–16), vẽ lại cả trang lâu nhất 32 ms (trước: 68 ms).
- Bản ARM chạy với phần cứng giả lập: khung hình đúng chiều, tọa độ chạm khớp, board IO 100 yêu cầu/s, loadcell 1000 SPS, QR, mất board IO thì dừng khẩn. Phép thử này không đo được độ trễ thời gian thực.
- Image: device tree của kernel và U-Boot có chuỗi khởi tạo giống driver Raspberry Pi; UART3, UART6 và SPI1 bật; `ehmi` trong image trùng bản đã thử.

- VNC (2026-12-27), chỉ trên PC với bộ giả lập ARM: hình khớp màn hình, mật khẩu, từng lệnh bị khóa, ưu tiên người đứng tại máy, mất kết nối khi đang nhấn; TightVNC Viewer trên Windows xem và bấm được.
- VNC trên máy thật (2026-12-28), hai servo tắt: TightVNC Viewer kết nối và xem được. Chu kỳ 1 ms khi không có người xem / có người xem ở mức nặng nhất (10 hình đầy đủ mỗi giây): wake late lớn nhất 34 / 71 µs, RTT trung bình 72 / 74 µs, lớn nhất 210 / 245 µs; không có overrun, bad WKC hay mất gói.

- Thẻ nhớ (2026-12-28), chỉ trên PC với bộ giả lập ARM và ổ FAT giả: tự ghi, ghi bù, đổi thẻ, đầy thẻ, thẻ chỉ đọc, file hỏng, cắt điện 6 lần giữa lúc ghi 2400 kết quả (không thiếu, không trùng), chép sang USB nhiều lần. Trên board mới thấy khe thẻ và chân báo có thẻ, lúc khe trống.

**Chưa kiểm trên board thật:**

- thẻ nhớ thật: ghi, chép, rút ra cắm lại, và ảnh hưởng tới chu kỳ EtherCAT trong lúc ghi. USB thật đã ghi và chép được (2026-12-29, SanDisk 64 GB), chưa thử rút ra lúc đang ghi;
- VNC: ảnh hưởng tới chu kỳ EtherCAT trong lúc máy đang chạy đo (mới đo lúc đứng yên), và bấm chuột từ PC;
- độ sáng chỉnh được, chiều cảm ứng;
- ADS1220 ở 1000 SPS và nhiễu của nó, các UART, USB flash;
- pin RTC: ngày 2026-12-24 ngắt điện thì mất giờ; cắm pin lại ngày 2026-12-28, tắt nguồn dưới 2 phút vẫn giữ đúng giờ, nhưng tắt qua đêm thì mất (2026-12-29). Cần đo và thay pin. Từ bản có `clock_log_lume.c`, xem `/opt/ehmi/data/clock.log`: mỗi lần mở nguồn một dòng, giờ còn hay mất và máy đã tắt bao lâu;
- bản đã bỏ đồ thị serial: đã chạy với phần cứng giả lập và có image (2026-12-26), chưa cài lên board;
- EtherCAT với ba trục: chu kỳ 1 ms, bad WKC, overruns, kể cả trong lúc kéo màn hình liên tục;
- **độ trễ dừng theo lực** của trục Impact. Phải đo trước khi nhấn vào đồng hồ thật.
