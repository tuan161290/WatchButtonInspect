# Kế hoạch: chuyển HMI sang board màn hình JC1060P470C (7")

Lập ngày: 2026-12-10. Trạng thái: **Bước 2, 3, 4 đã làm trên nhánh `jc1060` (2026-12-10), chưa thử trên board.** Xem mục 8.

## 1. Mục tiêu

Sếp muốn màn hình to hơn để người vận hành dễ nhìn, dễ bấm. Máy đang dùng màn Waveshare 4" (800×480); chuyển sang **Guition JC1060P470C** (7", 1024×600).

- **Không đổi logic.** Chu trình đo, EtherCAT/servo, board IO STM32 (Modbus), loadcell, phanh trục Z, alarm, file kết quả, lệnh console giữ nguyên.
- **Không đổi cách vận hành.** Vẫn các trang, các nút, vị trí như hiện tại; chỉ phóng to.
- **Giữ bản cũ.** Bản màn 4" được lưu lại để đối chiếu và có thể nạp lại khi cần.
- Chỉ áp dụng cho **một máy**. Không cần một bản build chạy được trên cả hai loại board.

## 2. Thay đổi phần cứng

JC1060P470C **không chỉ là màn hình mà là cả một bo mạch** có sẵn chip ESP32-P4. Vì vậy board Waveshare ESP32-P4-Module-DEV-KIT cũng được thay.

| | Hiện tại | Mới |
|---|---|---|
| Board | Waveshare ESP32-P4-Module-DEV-KIT | Guition JC1060P470C (board và màn liền nhau) |
| Chip ESP32-P4 | v3.2, 400 MHz | **v1.3** (esptool, 2026-12-10): chạy 360 MHz. Flash 16 MB |
| Màn | 4", 800×480, ST7701S, panel dọc nên phải xoay hình | 7", 1024×600, panel ngang (driver JD9165, cần xác nhận theo tài liệu board) |
| Cảm ứng | GT911 | GT911 |
| Ethernet (EtherCAT) | IP101, RMII | Cùng chân với DEV-KIT (theo ghi chú trong `board_pins.h`) |
| Loadcell ADS1220, UART board IO, máy quét QR, cổng chart, đồng hồ DS3231 | Header P6 của DEV-KIT | **Phải chọn chân mới và đi lại dây** |

**Chú ý:** image build cho chip v3.x không boot trên chip v1.x, và ngược lại. Phải biết revision chip trước khi build.

## 3. Giao diện: phóng to đều, giữ bố cục

Mọi kích thước (cỡ chữ, nút, khoảng cách, độ rộng thẻ) nhân **1,25 lần** (600 / 480), viết là `HMI_PX(n)` trong `hmi_internal.h`. Không dùng 1,28 (1024 / 800) vì chiều cao sẽ thành 480 × 1,28 = 614 px, quá 600 px của màn; với 1,25 chiều cao vừa khít, còn 24 px chiều ngang dư thì các phần co giãn (bảng, biểu đồ) tự lấy. Các trang trông y như bây giờ, chỉ to hơn khoảng **1,75 lần** khi nhìn bằng mắt:

| | Màn 4" hiện tại | Màn 7" |
|---|---|---|
| Mật độ điểm ảnh | khoảng 9,2 px/mm | khoảng 6,6 px/mm |
| Chữ thường (`HMI_FS_TEXT`) | 18 px, khoảng 2,0 mm | 23 px, khoảng 3,5 mm |
| Nút (`HMI_BTN_H`) | 54 px, khoảng 5,9 mm | 68 px, khoảng 10 mm |

Người vận hành không phải học lại thao tác nào.

## 4. Thư mục và backup

| Thư mục | Vai trò |
|---|---|
| `D:\10.Project\9.Ep doc` | Bản màn 4" của máy 2 (có phần phanh trục Z chưa commit). Giữ nguyên làm bản đối chiếu. |
| `D:\10.Project\9.Ep doc JC1060P470C` | Bản chép của thư mục trên (2026-12-09), nơi làm bản 7". |
| `D:\10.Project\8` | Bản clone khác của cùng repo, **mới hơn 5 commit** (Charts, Settings › Impact press, 2026-12-09 và 10). |

**Phải xử lý trước khi chuyển màn.** Hiện có hai nhánh phát triển song song:

- `8`: commit đến `6996d22`, sạch, **không có** phần phanh trục Z.
- `9.Ep doc`: commit đến `f727aaa` (cũ hơn) **cộng 18 file chưa commit** (phanh trục Z, van FIX/CLAMP chọn được, sửa trang IO/Main/Manual/Teaching).

Bản 7" phải bắt đầu từ code đã gộp cả hai, nếu không sẽ mất một trong hai phần.

## 5. Các bước

### Bước 0: Gộp code và backup bản 4"

1. Commit phần phanh trục Z trong `9.Ep doc`, rồi gộp với 5 commit mới của `8` thành một nhánh `hmi-v3` đầy đủ.
2. Build, nạp và chạy thử bản đã gộp trên máy (màn 4") để chắc gộp không làm hỏng gì.
3. Gắn tag `devkit-4inch-final` và tạo nhánh `devkit-4inch` từ bản này. Push lên GitHub.
4. Cất bộ file nạp sẵn (bootloader, partition table, app, `flash_args`) và hướng dẫn nạp vào `release/devkit-4inch/`.
5. Chụp ảnh từng trang HMI của bản 4" (simulator hoặc lệnh chụp màn hình) để so sánh sau này.
6. Làm mới thư mục `9.Ep doc JC1060P470C` từ bản đã gộp, tạo nhánh `jc1060`.

**Xong khi:** nạp lại được bản 4" chỉ từ thư mục `release/`, và nhánh `jc1060` có đủ code của cả hai bản.

### Bước 1: Kiểm tra board mới

- Đọc revision chip, dung lượng flash và PSRAM bằng esptool.
- Lấy sơ đồ nguyên lý và sơ đồ chân các đầu cắm của JC1060P470C.
- Thử riêng màn và cảm ứng bằng `firmware/tools/display_test`.
- Lập bảng chân mới cho ADS1220, UART board IO, QR, chart, DS3231. Ưu tiên chân không phải strapping/JTAG/USB, không trùng với màn, Ethernet hay ESP32-C6.

**Xong khi:** màn sáng, cảm ứng đúng 4 góc, và bảng chân mới được anh duyệt.

### Bước 2: Lớp board (`firmware/components/board`)

- `board_pins.h` theo bảng chân mới.
- `board_display.c`: driver màn 7" (lấy từ code board JC1060 của dự án EthercatHMI), 1024×600, không xoay.
- `Kconfig` và `sdkconfig.defaults` theo chip của board mới (revision, tần số CPU, flash, PSRAM).
- **Giữ nguyên API** `board_display.h`, `board_eth.h`, `board_rtc.h`. Nhờ đó `inspect`, `panel`, `loadcell`, `ecat`, `machine`, `app_core` không phải sửa.

### Bước 3: HMI (`firmware/components/hmi`)

- Bỏ bước xoay hình bằng PPA khi panel đã nằm ngang (`hmi.c`, `hmi_flip.c`).
- Nhân 1,25 các hằng kích thước trong `hmi_internal.h` (cỡ chữ, nút, thanh tiêu đề, thanh bên, khoảng cách).
- Sửa các kích thước đang ghi cứng cho màn 800 px (ví dụ `TI_CARD_W 776` trong `hmi_widgets.c`), và kích thước bộ đệm vẽ.
- Logo, icon: kiểm tra độ nét khi phóng to, xuất lại nếu cần (`firmware/tools/hmi_logo`, `hmi_icons`).

### Bước 4: Xem trước trên PC

- Chạy simulator (`firmware/tools/hmi_sim`) ở 1024×600.
- Đặt ảnh từng trang cạnh ảnh bản 4" (Bước 0) để anh hoặc sếp duyệt trước khi nạp xuống máy.

### Bước 5: Thử trên máy

1. Chạy lại toàn bộ test trên PC (trình tự, file kết quả, Modbus): số test đạt phải **bằng** bản 4". Đây là bằng chứng logic không đổi.
2. Đi dây theo bảng chân mới.
3. Thử lần lượt: màn và cảm ứng, đồng hồ, loadcell (so số đọc với bản cũ), board IO (`mio`), EtherCAT (3 driver vào OP), phanh trục Z, máy quét QR, cổng chart.
4. Chạy một chu trình đo đầy đủ, so kết quả với bản 4".

### Bước 6: Ghi lại

- Cập nhật `HANDOVER.md`: phần cứng mới, bảng đấu dây mới, cách nạp lại bản 4".
- Merge nhánh `jc1060` vào nhánh chính khi máy đã chạy ổn.

## 6. Rủi ro

| Rủi ro | Cách xử lý |
|---|---|
| Chip v1.x: build khác, CPU chậm hơn (360 so với 400 MHz) | Đọc revision ở Bước 1. Đo lại thời gian vẽ trang bằng lệnh `bench`, so với bản 4". |
| Không đủ chân trống trên đầu cắm của board mới | Lập bảng chân ở Bước 1 trước khi viết code. Nếu thiếu, dồn bớt sang I2C hoặc board IO. |
| Màn 1024×600 tốn bộ nhớ hơn (khoảng 1,2 MB mỗi frame buffer, gấp 1,6 lần) | Kiểm PSRAM của board mới ở Bước 1. |
| Cắm nhầm đầu nối (đã xảy ra với P2/J9 trên DEV-KIT) | Chụp ảnh hai mặt board và đối chiếu với sơ đồ trước khi cắm dây. |
| Gộp hai bản code bị sót thay đổi | Bước 0 chạy thử bản gộp trên máy trước khi làm tiếp. |

## 7. Cần chuẩn bị

- [ ] Board JC1060P470C và cáp USB (báo cổng COM khi cắm vào PC).
- [ ] Tài liệu board: sơ đồ nguyên lý, sơ đồ chân đầu cắm (file zip nhà bán gửi kèm hoặc trang của Guition).
- [ ] Code dự án EthercatHMI (repo GitHub private `tuan161290/EthercatHMI`) để lấy driver màn của board JC1060.
- [ ] Ảnh chụp hai mặt board.
- [ ] Đồng ý gộp hai bản code (`8` và `9.Ep doc`) ở Bước 0.

## 8. Đã làm (2026-12-10, nhánh `jc1060`)

Bắt đầu từ `hmi-v3` (`b8dee08`). **Chưa có phần phanh trục Z**: phần đó còn chưa commit trong `9.Ep doc` (Bước 0), cần commit và gộp vào sau.

**Lớp board** (`firmware/components/board`), lấy từ code board JC1060 của EthercatHMI:

- `board_display.c`: JD9165 qua MIPI-DSI 2 lane, 1024×600 nằm ngang, không xoay. Đèn nền LEDC trên GPIO23. Cảm ứng GT911 (RST GPIO22, INT GPIO21, I2C 0x5D).
- Có hai loại panel: chọn trong `menuconfig` › Board › `BOARD_LCD_PANEL` (New mặc định, Old nếu màn hiện sọc hoặc lệch).
- `board_rtc.c`: đồng hồ RX8025T có sẵn trên board (I2C 0x32). Nếu không thấy thì thử DS3231 (0x68), cuối cùng dùng đồng hồ của chip. Không cần gắn thêm DS3231.
- `sdkconfig.defaults`: chip **v1.x, 360 MHz**. Board đọc bằng esptool (2026-12-10) là **v1.3**, flash 16 MB: khớp.

**Bảng chân mới.** Đầu cắm JP1 (2×13) chỉ còn 8 chân 3,3 V trống (GPIO1, 2, 3, 4, 5, 20, 32, 33), nên chart ra J5 và máy quét QR chỉ dùng RX.

| Tín hiệu | Chân ESP32-P4 | Đầu cắm | Nối tới |
|---|---|---|---|
| ADS1220 CS | GPIO2 | JP1-9 | CS |
| ADS1220 SCLK | GPIO3 | JP1-11 | SCLK |
| ADS1220 DIN | GPIO4 | JP1-13 | DIN |
| ADS1220 DOUT | GPIO5 | JP1-15 | DOUT/DRDY |
| ADS1220 DRDY | GPIO20 | JP1-17 | DRDY |
| ADS1220 nguồn | 3V3, GND | JP1-3, JP1-5 | AVDD/DVDD, GND |
| Board IO TX (UART1) | GPIO32 | JP1-19 | STM32 PA10 (RX) |
| Board IO RX (UART1) | GPIO33 | JP1-21 | STM32 PA9 (TX) |
| Board IO GND | GND | JP1-6 | GND STM32 |
| QR RX (UART2) | GPIO1 | JP1-7 | TX của máy quét (mức 3,3 V) |
| Chart TX (UART3) | GPIO26 | **J5 chân 2** | RX của bộ chuyển USB-UART trên PC |
| Chart GND | GND | J5 chân 4 | GND bộ chuyển |

Lưu ý J5: chân 1 là 5 V, **không nối**. GPIO26 cũng nối vào chân DI của chip MAX485 trên board; chart chỉ phát nên không ảnh hưởng. **Không dùng J5 chân 3 (GPIO27)**: chân này bị MAX485 kéo lên 5 V.

**HMI** (`firmware/components/hmi`):

- Bỏ xoay hình: `hmi.c`, `hmi_flip.c` chép thẳng từng dải vào frame buffer. PPA của esp_lvgl_port tắt (bớt 64 KB RAM trong).
- Mọi kích thước trong các trang, widget, theme viết lại bằng `HMI_PX(n)`. Nét 1–2 px giữ nguyên. Hộp thoại chi tiết điểm đo (Home, Results) bằng màn hình trừ lề.
- Logo xuất lại ở 1,25 lần (`firmware/tools/hmi_logo/make_logo.py`).
- Cột Time của trang Results rộng hơn một chút cho đủ "12-08 11:23".

**Công cụ:**

- `firmware/tools/display_test`: chuyển sang JC1060 (Bước 1). Build: `idf.py -B D:\esp\build\watchbtn_disptest_7in build`.
- Simulator: 1024×600, mặc định lấy cấu hình từ `D:\esp\build\ehmi_watchbtn_7in`.
- Firmware 7" build vào `D:\esp\build\ehmi_watchbtn_7in`. Thư mục `D:\esp\build\ehmi_watchbtn` vẫn là bản 4".

**Kết quả:** firmware và display_test build được; 204 test trên PC đạt, như bản 4"; simulator vẽ đủ các trang ở 1024×600.

**Bước 1 trên board (2026-12-10):** esptool đọc chip v1.3, flash 16 MB; log khởi động: PSRAM 32 MB. Nạp `display_test`: màn hiện đúng (panel "New"), cảm ứng GT911 đúng chỗ. Log có `swap_xy is not supported` (esp_lvgl_port gọi khi tạo màn, panel không cần xoay) và `conflict found for GPIO[21]` (chân INT của GT911 dùng lúc chọn địa chỉ rồi làm ngắt): cả hai vô hại.

**Firmware máy trên board, chưa đấu dây (2026-12-10):** khởi động bình thường, CPU 360 MHz, HMI lên (2 frame buffer), RAM trong còn 380 KB. Đồng hồ RX8025T trên board được nhận và đặt giờ. Đúng như dự kiến khi chưa nối gì: ADS1220 không trả lời, board IO không trả lời (nên báo dừng khẩn), chưa có link EtherCAT. Dòng `gpio_install_isr_service ... already installed` là vô hại: driver GT911 đã cài trước, `loadcell.c` chấp nhận trường hợp này.

**Còn lại:**

- Đi dây theo bảng trên, rồi làm Bước 5.
- Gộp phần phanh trục Z vào `jc1060`.
- Một số khung chữ nhiều (bảng giờ chu kỳ ở trang EtherCAT, chi tiết alarm) phải cuộn xuống mới thấy hết, vì chữ to lên hơn 1,25 lần một chút (do làm tròn cỡ chữ).
