# Máy kiểm tra nút đồng hồ trên Luckfox Lume (T153) và 5-DSI-TOUCH-B

Cùng mã nguồn với firmware ESP32-P4 (`firmware/components`, `firmware/main`), build thành một chương trình Linux tên `ehmi`. Thư mục này chứa phần thay cho ESP-IDF; khởi đầu là bản sao `luckfox/` của dự án EthercatHMI.

**Trạng thái (2026-12-23):** đã build, đã chạy bản ARM với phần cứng giả lập, đã có image; màn hình đã lên trên board thật. **Chưa có kết quả với loadcell, board IO hay servo thật** (danh sách ở mục 6).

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
| `EHMI_DATA` | `/opt/ehmi/data` | recipe, hiệu chuẩn, lịch sử |

Log: `/var/log/ehmi.log` (lần chạy trước: `.log.1`). Lệnh console giống ESP32: `ehmi-cmd "<lệnh>"`.

## 5. Build

Chỉ đổi phần mềm thì không cần nạp lại image:

```powershell
luckfox\tools\lume.ps1 build -Nas root@<NAS>        # build trong container lume-build-watch trên NAS
luckfox\tools\lume.ps1 deploy -Board root@<IP>      # chép vào board và chạy lại
```

Build cần LVGL trong `firmware/managed_components` (có sau một lần build ESP32), hoặc `-Lvgl <thư mục>`.

Đổi màn hình, chân hoặc kernel thì build image, chạy trong container bằng user `build`:

```bash
bash /work/watch-src/luckfox/image/build_image.sh /work/Lume-sdk /work/watch-build/ehmi.stripped v1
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

**Chưa kiểm trên board thật:**

- độ sáng chỉnh được, chiều cảm ứng;
- ADS1220 ở 1000 SPS và nhiễu của nó, các UART, USB flash;
- pin RTC: RTC chạy đúng và giữ giờ qua khởi động lại, nhưng ngắt điện thì mất giờ (2026-12-24, đang chờ xem lại pin và đầu cắm);
- bản đã bỏ đồ thị serial: đã chạy với phần cứng giả lập và có image (2026-12-26), chưa cài lên board;
- EtherCAT với ba trục: chu kỳ 1 ms, bad WKC, overruns, kể cả trong lúc kéo màn hình liên tục;
- **độ trễ dừng theo lực** của trục Impact. Phải đo trước khi nhấn vào đồng hồ thật.
