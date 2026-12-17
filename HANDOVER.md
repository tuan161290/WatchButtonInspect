# Bàn giao: Máy kiểm tra lực nút Samsung Watch (WatchButtonInspect)

Cập nhật: 2026-12-05. Dự án độc lập: firmware ESP32 chỉ cần ESP-IDF 6.1 (mục 3), firmware board IO STM32 cần STM32CubeIDE 1.18 (mục 5). Cả hai build được; test trên PC qua 129/129 (trình tự), 14/14 (file kết quả) và 86/86 (Modbus). Màn hình, cảm ứng và loadcell đã chạy trên board. **Servo EtherCAT thật đã vào OP nhưng chưa chạy trục lần nào**, nên chu trình đo mới chỉ được kiểm trên PC và trong simulator. **Board IO (STM32, Modbus RTU) đã giao tiếp với ESP32 ngày 2026-12-05**; một phần nút, còi và hai van chưa thử (mục 7). Chu trình chạy hiện tại (kẹp bằng hai van, đánh giá lực tại 3 vị trí) ở mục 6 › Chu trình đo.

Người tiếp nhận nên đọc theo thứ tự:
1. File này.
2. Mục 10 (quy tắc kiến trúc), trước khi sửa code chạy trên core 1 hoặc code ghi flash.
3. Phần chú thích đầu các header trong `firmware/components/inspect/include/`.

---

## 1. Máy làm gì

- Kiểm tra lực nhấn nút cạnh của đồng hồ Samsung Watch.
- Ba trục servo EtherCAT:
  - **X** (tịnh tiến) và **A** (xoay) đưa nút cần đo ra trước đầu đo.
  - **Impact** mang loadcell và nhấn chậm vào nút. Ở máy đầu tiên Impact nằm ngang (Y); máy sau có thể là trục đứng (Z).
- Mỗi đồng hồ có 2 hoặc 4 nút. Điểm đo được thêm, chèn, xoá, đổi thứ tự tự do (tối đa 16 điểm). Mỗi model đồng hồ là một recipe; có 8 recipe.
- Nút bấm **không có tín hiệu điện**. Việc nút có kích hoạt hay không phải đánh giá từ đồ thị lực theo hành trình.
- Bàn phím vận hành, nối vào **board IO STM32** (ESP32 đọc/ghi qua Modbus RTU, mục 6):
  - Đầu vào: 2 nút START (nhấn hai tay), STOP, RESET, EMG STOP, cảm biến có đồng hồ.
  - Đầu ra: đèn OK, đèn NG, đèn các nút START/STOP/RESET, còi, van kẹp (CLAMP) và van giữ (FIX) đồng hồ.

### Quyết định đã chốt (đừng đổi khi chưa hỏi chủ dự án)

| Quyết định | Ghi chú |
|---|---|
| Chuyển động **Profile Position (PP)**, không dùng CSP | Chốt 2026-11-18. Vị trí Impact (0x6064) vẫn được đọc mỗi chu kỳ 1 ms. |
| Encoder **tương đối** | Phải về gốc (ORG) cả 3 trục trước mọi chuyển động. |
| Bỏ Wi-Fi | Chốt 2026-11-26 để tiết kiệm bộ nhớ. Đồng hồ cũng từng bị bỏ, có lại từ 2026-12-04 để ghi ngày giờ vào file kết quả. |
| Tốc độ nhấn dưới 1 mm/s, khoảng 0,5 s mỗi lần nhấn | Đề xuất 0,8 mm/s, `approach` 0,1 mm, với hành trình khoảng 0,3 mm. Hành trình thật chưa teach, khi có thì tính lại. |
| Spec khách hàng "1,3 kgf ± 20 gf" | **Tạm gác lại** theo ý chủ dự án. Chưa rõ đây là lực kích hoạt hay lực tải thử. Các giới hạn khác do mình tự đặt. |

## 2. Phần cứng

| Thành phần | Chi tiết |
|---|---|
| Board | Waveshare **ESP32-P4-Module-DEV-KIT**. Chip P4 **v3.2**, flash 16 MB, PSRAM 32 MB. |
| Màn hình | Waveshare **4-DSI-TOUCH-A** (4", không phải 4,3"): ST7701S 480×800 xoay ngang thành 800×480, cảm ứng GT911. Bản 4,3" vẫn chọn được trong Kconfig (`BOARD_LCD_GLASS`); màn, cảm ứng và 4 góc đã thử trên board ngày 2026-12-01. |
| Loadcell | Từ 2026-12-03: **K101-5-20**, 20 N (2039,4 gf), 2,0 mV/V ±10 %, quá tải an toàn 150 % (3059 gf), giới hạn 200 %, nguồn cầu khuyến nghị 5–12 V (máy đang cấp 3,3 V). Dây theo sơ đồ của hãng (SiRON): **đỏ EXC+, đen EXC−, xanh lá SIG+, trắng SIG−, vàng shield** (khác loại cũ: ở đây trắng là tín hiệu). Loại cũ: 3 kgf, 0,973 mV/V, 348,25 counts/gf; đỏ EXC+, trắng EXC−, xanh lá SIG+, xanh dương SIG−, dây trần là shield. |
| ADC | **ADS1220** trên SPI2, chạy 1000 SPS, gain 128, đo tỉ lệ với AVDD. Hệ số lý thuyết với K101-5-20: 1053 counts/gf (±10 %). |
| Servo | EtherCAT, hãng Leadshine theo dự án gốc. Tên trục AX1/AX2/AX3, gán vai trò bằng lệnh `insp machine axis`. |
| Board IO | Mạch **STM32F100C8T6** của chủ dự án (cùng mạch với các máy press, template `PRESS_STM32F100`): 14 đầu vào, 16 đầu ra. Firmware trong `stm32/io_board/`, là Modbus RTU slave trên USART1. Mọi IO của máy đi qua board này (chốt 2026-12-01). |

**Lưu ý chip:** firmware này nhắm P4 **v3.x**, chạy 400 MHz. Image build cho v1.x (mặc định của EthercatHMI, board JC1060) **không boot** được trên board này, và ngược lại.

### Đấu dây

Mọi số GPIO nằm trong [`firmware/components/board/include/board_pins.h`](firmware/components/board/include/board_pins.h), có ghi cả số chân header P6. Tóm tắt:

**ADS1220 ↔ header P6**

| ADS1220 | P6 | GPIO |
|---|---|---|
| DIN (MOSI) | 8 | 23 |
| DGND / AVSS | 10 | GND |
| DRDY | 11 | 22 |
| CS | 12 | 21 |
| SCLK | 14 | 20 |
| DOUT (MISO) | 16 | 6 |
| DVDD / AVDD | 18 | 3,3 V |

**Loadcell ↔ module ADS1220**

| Dây loadcell | Chân module |
|---|---|
| Đỏ (EXC+) | AVDD |
| Trắng (EXC−) | AGND |
| Xanh lá (SIG+) | AIN0 |
| Xanh dương (SIG−) | AIN1 |
| Dây trần (shield) | AGND |

**ESP32-P4 ↔ board IO STM32**: UART TTL 3,3 V nối thẳng, dây ngắn trong tủ điện (chốt 2026-12-01). Nếu sau này dây dài hoặc nhiễu thì chuyển sang RS485, mỗi đầu thêm một transceiver; code STM32 đã ghi chỗ cần bật chân DE.

| ESP32 (P6) | GPIO | Board IO |
|---|---|---|
| 25 | 32 (UART1 TX) | USART1 RX (PA10) |
| 30 | 33 (UART1 RX) | USART1 TX (PA9) |
| GND | GND | GND |

Có thể lấy cùng hai tín hiệu này ở đầu cắm nhỏ **J9** (SH1.0, 4 chân): 1 GND, 2 3,3 V (để trống), 3 GPIO33 (RX), 4 GPIO32 (TX).

**Các đầu TX/RX khác trên board không dùng được:**
- Đầu **P2** (4 chân, ghi C6): là UART của chip Wi-Fi ESP32-C6, không nối với ESP32-P4. Đã cắm nhầm ngày 2026-12-05: STM32 chỉ nhận vài gói rác lúc khởi động. P2 và J9 cùng loại đầu cắm nhưng **khác thứ tự chân**: rút phích từ P2 cắm sang J9 sẽ đưa 3,3 V vào PA9.
- **P6-7 và P6-9** (GPIO37/38): là UART0. GPIO38 nối thẳng vào đầu ra của chip USB-UART CH343P nên sẽ chập mức với TX của STM32.

115200 baud, 8N1, địa chỉ slave 1. GPIO32/33 có sẵn điện trở kéo lên R50/R49 trên board ESP32. Trước 2026-12-01 bàn phím nối thẳng vào GPIO, nên GPIO1, 26, 27, 46, 47, 48 giờ đang trống.

**Kênh trên board IO** (chủ dự án chốt 2026-12-05; khai báo trong `board_pins.h`)

| Đầu vào | Kênh | | Đầu ra | Kênh |
|---|---|---|---|---|
| EMG STOP (NC, tiếp điểm phụ) | IN0 | | Đèn OK | OUT0 |
| START trái (NO) | IN2 | | Đèn NG | OUT2 |
| START phải (NO) | IN4 | | Đèn nút START | OUT4 |
| STOP (NC mặc định, đổi được) | IN10 | | Đèn nút STOP | OUT6 |
| RESET (NO) | IN12 | | Đèn nút RESET | OUT8 |
| Cảm biến có đồng hồ | IN14 | | Còi | OUT10 |
| | | | Van giữ đồng hồ (FIX) | OUT12 |
| | | | Van kẹp đồng hồ (CLAMP, chưa dùng) | OUT14 |

- **Van FIX ở OUT12** (2026-12-17, anh thử bằng IO monitor, giống máy dọc). Trước đó firmware để FIX ở OUT14, nên Hold watch và chu trình không đóng được van.
- **STOP là NC hay NO** chưa được xác nhận, mặc định NC. Đổi ở IO monitor (chạm dòng STOP) hoặc `mio stop no`. Mất kết nối board IO thì luôn coi là STOP.
- **Cảm biến đồng hồ:** không có đồng hồ thì không cho chạy chu trình. Tắt được ở IO monitor (chạm dòng WATCH) hoặc `mio watch off`.
- **Thứ tự van do mình chọn:** CLAMP bật → chờ `clamp` ms → FIX bật → chờ `fix` ms → đo. Xong thì FIX tắt trước, CLAMP tắt sau. Chỉnh thời gian bằng `insp machine clamp|fix <ms>` (mặc định 300). Dừng giữa chừng hoặc lỗi thì đồng hồ vẫn bị giữ; nhấn STOP khi máy đang đứng yên để nhả.
- **Mất kết nối** board IO hơn 200 ms thì watchdog của STM32 tắt mọi đầu ra, **kể cả hai van**.
- **OUT13 và OUT15** là đèn báo đường truyền, do STM32 tự điều khiển (từ bản 1.01): OUT13 nháy khi STM32 gửi (TX), OUT15 nháy khi nhận (RX, kể cả dữ liệu sai). ESP32 ghi vào hai bit này không có tác dụng.
- **Còi:** OK kêu 1 tiếng, NG 3 tiếng, lỗi kêu ngắt quãng 5 s hoặc đến khi nhấn RESET/STOP; nhấn START bị từ chối thì 2 tiếng ngắn. Tắt bằng `mio buzzer off`.
- **Mức logic của board IO:** đầu vào đọc 1 khi có 24 V (tiếp điểm đóng), đầu ra 1 là bật. Điều này suy ra từ code PressBodyV5.2 (`EMG_BUTTON == ON` là trạng thái bình thường của nút NC). Thử ngày 2026-12-05: IN0, IN2, IN4 đúng như vậy; đầu ra chưa đo. Nếu ngược thì sửa `raw_closed()` trong `panel.c`.
- Board không có IN6 và IN8, vì hai chân đó (PA9/PA10) là USART1.
- Khi thử trên bàn mà chưa nối nút: phải cấp 24 V vào IN0 (EMG) và IN10 (STOP, khi đặt là NC), nếu không máy luôn ở trạng thái dừng khẩn.

**An toàn:** nút EMG STOP phải tự cắt nguồn hoặc STO của driver bằng phần cứng. Tín hiệu IN0 qua Modbus chỉ báo cho phần mềm biết, chậm hơn khoảng 40–80 ms.

## 3. Nguồn gốc: tách khỏi EthercatHMI

Từ 2026-11-29 dự án này **độc lập**: mọi component nằm trong `firmware/components/`. Chỉ cần ESP-IDF 6.1 là build được, không cần checkout EthercatHMI.

Trước đó, dự án là một app máy dựa trên các component dùng chung của EthercatHMI (`D:\Projects\EthercatHMI`, GitHub private `tuan161290/EthercatHMI`). Khi tách ra, mình chép những phần còn thiếu vào dự án:

| Component | Nguồn gốc |
|---|---|
| `ecat`, `machine`, `soem` | Chép nguyên từ EthercatHMI commit `cf27007` (2026-11-28), không sửa gì. |
| `app_core` | Chép từ EthercatHMI ngày 2026-11-26, bỏ Wi-Fi và clock. |
| `hmi` | Chép từ EthercatHMI commit `85de0ae`: giao diện 800×480 cho màn 4", các trang Main, Teaching, IO, Load cell viết lại. |
| `board` | Viết riêng cho DEV-KIT và màn 4", cùng API với board JC1060 của EthercatHMI. |
| `inspect`, `loadcell`, `panel` | Riêng của máy này. |

- `sdkconfig.defaults` là bản gộp của file chung bên EthercatHMI với cấu hình riêng của máy. Các dòng Wi-Fi và esp_hosted đã bỏ. Mình đã build lại từ đầu và so `sdkconfig` sinh ra với bản cũ: chỉ khác vài mục do Wi-Fi kéo vào trước đây (PM sleep trong IRAM, cấp phát Wi-Fi/lwIP trong PSRAM).
- **Hai bên không còn tự đồng bộ.** Nếu EthercatHMI sửa lỗi trong `ecat`, `machine`, `soem`, `app_core` hoặc `hmi` mà máy này cũng cần, phải chép tay sang. Dùng `git -C D:\Projects\EthercatHMI log cf27007..main -- firmware/components/ecat` (tương tự cho các component khác) để xem những gì đã đổi từ lúc tách.

## 4. Cấu trúc thư mục

```
vendor/ESI/Leadshine/    file ESI của driver CL3B-EC (CL3B-EC507...), xem vendor/ESI/README.md
stm32/io_board/          firmware board IO STM32F100C8T6 (project STM32CubeIDE "WatchButtonIO"):
  Src/mb_slave.c         giao thức Modbus slave, C thuần (test trên PC cùng master của ESP32)
  Src/modbus.c           phần HAL: nhận frame bằng ngắt IDLE của USART1, watchdog truyền thông, chân IN/OUT
  Src/main.c             CubeMX sinh ra; code riêng nằm trong các khối USER CODE (Modbus, IWDG)
firmware/
  CMakeLists.txt         project ESP-IDF độc lập
  sdkconfig.defaults     toàn bộ cấu hình (P4 v3.x, 400 MHz, PSRAM, EMAC, SOEM, LVGL, PPA...)
  partitions.csv         cùng offset với EthercatHMI (nvs 0x9000, app 6 MB, mstore 0x610000)
  dependencies.lock      phiên bản component đã khoá: commit file này
  main/main.c            app_main: app_core_start, inspect, panel, loadcell
  components/
    inspect/             recipe, trình tự ORG và đo, task trên core 0, console `insp`
    loadcell/            driver ADS1220, hiệu chuẩn, lọc, console `lc`, Kconfig
    panel/               bàn phím, đèn, van qua board IO (Modbus RTU master trên UART1); console `mio`
    ecat/                EtherCAT: danh mục thiết bị, topology, trục CiA402 (PP/PV/HM), IO, SDO
    machine/             machine store (mstore), thông số trục và teach point, alarm
    soem/                SOEM v2 (GPLv3 hoặc giấy phép thương mại) + port ESP-IDF
    board/ app_core/ hmi/    board DEV-KIT, khởi động EtherCAT/HMI/console, giao diện (mục 3)
  test/                  test trên PC (MSVC): run_test.py chạy seq_test.c (trình tự) và mb_test.c (Modbus)
  tools/
    hmi_sim/             simulator HMI trên PC (MSVC), xuất PNG
    display_test/        chương trình thử màn hình và cảm ứng độc lập (ESP-IDF project riêng)
    serial_cmd.py        gửi lệnh console qua cổng COM, không reset board
    lc_noise.py          lấy mẫu thô bằng `lc dump` và phân tích nhiễu
    screenshot.py        chụp màn hình board qua console `screenshot`, lưu PNG
    esi2catalog.py       sinh components/ecat/ecat_catalog_gen.c từ file ESI
```

## 5. Build, nạp, test

Môi trường trên máy hiện tại: ESP-IDF **6.1** ở `D:\esp\v6.1\esp-idf`, tools ở `D:\esp\tools61`, Python ở `D:\esp\python312`. Máy khác: cài ESP-IDF **v6.1** theo hướng dẫn của Espressif (EIM hoặc `install.ps1 esp32p4`), rồi chạy `export.ps1` của bản đó. Lần build đầu, component manager tự tải LVGL, driver màn hình và driver cảm ứng theo `dependencies.lock`.

```powershell
$env:PATH = "D:\esp\python312;" + $env:PATH; $env:IDF_TOOLS_PATH = 'D:\esp\tools61'; . D:\esp\v6.1\esp-idf\export.ps1
cd D:\Projects\Mobase\WatchButtonInspect\firmware
idf.py -B D:\esp\build\ehmi_watchbtn build
# Nạp qua cổng USB-C dùng để nạp/console (máy hiện tại là COM6):
cd D:\esp\build\ehmi_watchbtn
python -m esptool --chip esp32p4 -p COM6 -b 460800 --before default-reset --after hard-reset write-flash "@flash_args"
```

- **Build luôn đặt ngoài cây nguồn.** File `sdkconfig` nằm trong thư mục build (`D:\esp\build\ehmi_watchbtn\sdkconfig`). Khi đổi `sdkconfig.defaults` hoặc giá trị mặc định trong Kconfig, xoá file đó để IDF tạo lại.
- Nạp lại firmware vẫn giữ NVS và `mstore`, gồm recipe, hiệu chuẩn loadcell và topology EtherCAT.
- **Console** qua cùng cổng USB, 115200 baud. Gõ `help` để xem lệnh. Mở bằng `idf.py -p COM6 monitor`, hoặc dùng `python firmware\tools\serial_cmd.py COM6 2 "lc" "insp"` (cần pyserial, có sẵn trong Python env của IDF).
- **Test trên PC** (cần Visual Studio có MSVC), chạy từ thư mục `firmware`:
  `python -I test/run_test.py`. Kết quả hiện tại:
  - Trình tự: 129 check, 0 lỗi. Test mô phỏng trục, nút có click và nhiễu loadcell.
  - Modbus: 86 check, 0 lỗi. Master (`components/panel/mb_master.c`) nói chuyện trực tiếp với slave (`stm32/io_board/Src/mb_slave.c`) theo từng frame: chu kỳ FC23, mọi function code, exception, CRC sai, broadcast, watchdog. Test cũng kiểm bảng thanh ghi hai bên có khớp nhau không.
- **Simulator HMI** (MSVC): chạy `python tools/hmi_sim/sim_build.py run [page ...]`. Ảnh ra `D:\esp\build\watchbtn_sim\shots`. Simulator dùng `sdkconfig.h` của bản build firmware, nên phải build firmware trước. Mọi thay đổi giao diện nên xem trên simulator trước khi nạp.

### Firmware board IO (STM32)

STM32CubeIDE **1.18.0** cài ở `C:\ST\STM32CubeIDE_1.18.0` (cài 2026-12-01 từ `D:\Set up\`). Project gốc là một Modbus slave cũ của chủ dự án trên cùng mạch (OneDrive, thư mục 2026, project `Modbus`), được chép vào `stm32/io_board/` và sửa.

- **Trong IDE:** File › Import › Existing Projects into Workspace, chọn `stm32\io_board`, **không** tick "Copy projects into workspace". Build Debug, nạp qua ST-LINK.
- **Dòng lệnh** (không cần mở IDE):
  ```powershell
  & 'C:\ST\STM32CubeIDE_1.18.0\STM32CubeIDE\stm32cubeidec.exe' --launcher.suppressErrors -nosplash -application org.eclipse.cdt.managedbuilder.core.headlessbuild -data D:\esp\build\cubews -import D:\Projects\Mobase\WatchButtonInspect\stm32\io_board -build WatchButtonIO/Debug
  ```
  Ra `stm32\io_board\Debug\WatchButtonIO.elf` / `.bin`: khoảng 15 KB, flash có 64 KB. `-import` chỉ cần ở lần đầu với mỗi workspace. Linker báo "LOAD segment with RWX permissions": đó là cảnh báo của linker script mặc định CubeMX, bản gốc cũng có.
- Nếu mở `PRESS_STM32F100.ioc` bằng CubeMX để sinh lại code thì chỉ được sửa trong các khối `USER CODE`, nếu không sẽ mất phần Modbus/IWDG trong `main.c`.

## 6. Phần mềm chạy thế nào

### Luồng chính

`app_main` lần lượt gọi:
1. `app_core_start()`: EtherCAT master, HMI, alarm, console. Phần này chép từ EthercatHMI.
2. `inspect_start()`: tải recipe, chạy task trình tự trên core 0, mỗi 2 ms một bước.
3. `panel_start()`: mở UART1 tới board IO (ngắt UART ở core 0), rồi chạy task bàn phím, đèn, van trên core 1 (mục 10).
4. `loadcell_start()`: nếu không thấy ADC thì máy vẫn ORG, chạy jog và chạy khô được, chỉ có chu trình đo bị từ chối.

Trình tự (`inspect_seq.c`) là C thuần, không gọi ESP-IDF. Trên board, `inspect.c` nối nó với `ecat_axis`; trên PC, `test/seq_test.c` nối nó với trục giả lập.

### Trình tự

Chi tiết ở đầu file `inspect_seq.h`.

- **ORG:** servo on → ORG Impact → Impact về vị trí an toàn → ORG X và A cùng lúc → X, A về vị trí nạp phôi.
- **Chu trình đo:** mô tả ở mục ngay dưới.
- **Quy tắc an toàn trong trình tự:**
  - X/A chỉ được ra lệnh khi Impact đứng ở vị trí an toàn.
  - Lực được giám sát liên tục: `collision_gf` khi đang di chuyển, `limit_gf` của từng điểm khi nhấn.
  - Bước nào cũng có time-out.
  - Gặp E-stop thì dừng trục, tắt servo và báo lỗi; phải nhả EMG, Reset rồi ORG lại.

### Chu trình đo (bản hiện tại, chốt 2026-12-04 và 2026-12-05)

**Điều kiện để START:**
- EtherCAT ở OP, đã ORG cả 3 trục, không có lỗi chờ Reset, EMG đã nhả, loadcell đọc được, recipe hợp lệ.
- Có đồng hồ trên cảm biến IN14 (tắt được bằng `mio watch off`).
- Nếu bật **QR code required**: đã quét mã cho sản phẩm này.
- START bằng nút ngoài: nhấn cả hai nút, cách nhau không quá 0,5 s, sau khi đã nhả cả hai; STOP không tác động và không ở Force mode. Bị từ chối do các điều kiện phía trên thì còi kêu 2 tiếng ngắn.

**Các bước** (tên trạng thái trong `inspect_seq.h`):

| # | Trạng thái | Việc | Thông số |
|---|---|---|---|
| 1 | PREPARE | Xoá lỗi cũ của trục, kiểm servo đã bật | |
| 2 | CLAMP | Bật van CLAMP (OUT14), chờ | `clamp` 300 ms |
| 3 | FIX | Bật van FIX (OUT12), chờ | `fix` 300 ms |
| 4 | FIRST_TARE | Tare loadcell trước khi có trục nào chạy | `tare` 100 ms |
| 5 | RETRACT | Impact về vị trí an toàn | `safe` |
| 6 | MOVE_XA, XA_SETTLE | X và A cùng chạy tới điểm đo, chờ ổn định | `settle` 100 ms |
| 7 | APPROACH, TARE | Impact tới standby (trước Start một đoạn `approach`), chờ ổn định, tare | `approach` 0,5 mm |
| 8 | PRESS, CHECK | Nhấn từ standby đến End = Start + `stroke`, lấy lực tại 3 vị trí | `vpress` 0,5 mm/s, `stroke` 0,5 mm |
| 9 | DWELL | Giữ tại End, sau đó tính và đánh giá điểm | `dwell` 0 ms |
| 10 | RELEASE | Nhả về standby ở tốc độ đo. Còn lần nhấn (`repeat`) thì quay lại bước tare của 7 | `repeat` 1 |
| | | Còn điểm đang bật thì quay lại bước 5, **kể cả khi điểm vừa đo là NG** | |
| 11 | END_RETRACT, UNLOAD | Impact về an toàn, X và A về vị trí nạp phôi | `load` |
| 12 | UNFIX, UNCLAMP | Tắt FIX, chờ, rồi tắt CLAMP, chờ | `fix`, `clamp` |
| 13 | IDLE | Có kết quả: đèn OK hoặc NG, còi, tăng bộ đếm, ghi dòng vào USB nếu bật, xoá mã QR | |

Số trong cột Thông số là giá trị mặc định.

**Bước 8, hai cách lấy lực** (chọn riêng cho từng điểm):

```
 standby ──approach──> Start ───── vị trí 1 ─── vị trí 2 ─── vị trí 3 ───> End
                        (0)          at_mm        at_mm        at_mm     (stroke)

 Moving     (stop 0): chạy một mạch tới End, lực đọc từ trace khi đi qua từng vị trí
 With stops (stop 1): dừng ở từng vị trí, chờ delay (mặc định 100 ms), trung bình lực trong 20 ms, đi tiếp
```

Vị trí tính từ Start đã teach, không phải từ chỗ đầu đo chạm nút. Cách đánh giá OK/NG ở mục "Đánh giá OK/NG" bên dưới.

**Kết quả sản phẩm:** một điểm NG thì cả sản phẩm NG. Không có điểm NG nhưng có vị trí chưa đặt giới hạn thì hiện "No limits", không tính là OK. Mọi điểm đều đạt mới là OK.

**Khi không chạy hết chu trình:**

| Sự việc | Trục | Đồng hồ | Để chạy tiếp |
|---|---|---|---|
| Nhấn STOP | Dừng, rồi Impact về an toàn; X và A đứng tại chỗ | Vẫn bị kẹp | Nhấn START chạy lại từ đầu, hoặc nhấn STOP lần nữa để nhả đồng hồ |
| Lỗi (quá lực, va chạm, lỗi trục, time-out, mất loadcell) | Dừng, Impact về an toàn nếu còn chạy được | Vẫn bị kẹp | RESET |
| EMG, hoặc mất kết nối board IO | Dừng nhanh, tắt servo, Impact **không** tự lùi | EMG: vẫn bị kẹp. Mất kết nối: STM32 tắt cả hai van sau 200 ms | Nhả EMG, RESET, ORG |

Chu trình bị dừng không tăng bộ đếm, không ghi file và không xoá mã QR.

**Khác với bản trước 2026-12-04:**
- Một van hút chân không (`vacuum_ms`) được thay bằng hai van CLAMP và FIX. Thứ tự kẹp và nhả do mình chọn, **chủ dự án chưa xác nhận**.
- End không còn teach riêng mà bằng Start + khoảng nhấn. Teach End giờ chỉ là cách đặt khoảng nhấn.
- Trước đây chỉ đo lực đỉnh, điểm chạm và hành trình, không có OK/NG. Giờ đánh giá lực tại 3 vị trí, mỗi nút có giới hạn riêng.
- Không chạm được nút: trước đây là lỗi dừng máy, giờ là NG và đo tiếp các nút còn lại.
- Thêm điều kiện START (cảm biến đồng hồ, mã QR) và bước ghi kết quả.
- Recipe và thiết lập máy bản cũ được tự chuyển sang bản mới khi khởi động (recipe v3, máy v4). Giới hạn lực bắt đầu ở trạng thái chưa đặt.

### Board IO (Modbus RTU)

Mô tả đầy đủ nằm ở đầu `stm32/io_board/Inc/mb_slave.h` (bảng thanh ghi) và `firmware/components/panel/include/panel.h` (hành vi).

- **Chu kỳ 10 ms**, mỗi chu kỳ một yêu cầu **FC23** (Read/Write Multiple Registers): ghi `OUTPUTS` và `WDT_MS`, rồi đọc `INPUTS`, `WDT_TRIPS`, `VERSION`, `FRAMES`, `ERRORS`. Ở 115200 baud, một lượt đi và về mất khoảng 3 ms.
- **Bảng thanh ghi** (FC3 và FC4 đọc cùng một bảng):

  | Địa chỉ | Tên | Quyền | Nghĩa |
  |---|---|---|---|
  | 0 | OUTPUTS | R/W | bit n = OUTn |
  | 1 | WDT_MS | R/W | watchdog truyền thông (ms), 0 = tắt |
  | 2 | INPUTS | R | bit n = INn |
  | 3 | WDT_TRIPS | R | số lần watchdog đã tắt đầu ra |
  | 4 | VERSION | R | 0x0101 |
  | 5 | FRAMES | R | số frame hợp lệ đã nhận |
  | 6 | ERRORS | R | số frame bị bỏ vì CRC sai |

  Coil 0–15 là OUT0–15 (FC1/5/15), discrete input 0–15 là IN0–15 (FC2). Nhờ vậy có thể dùng Modbus Poll trên PC để thử board mà không cần ESP32. Nhớ đặt WDT_MS = 0 nếu chu kỳ quét của Modbus Poll dài hơn 200 ms.
- **Mất kết nối:** 3 yêu cầu liên tiếp không có trả lời hợp lệ (`CONFIG_PANEL_IOB_FAIL_LIMIT`, khoảng 30–70 ms) thì mọi đầu vào đọc thành "hở". Nghĩa là EMG STOP và STOP đang tác động: máy vào dừng khẩn và báo alarm **M201 "IO board not answering"**. Khi board trả lời lại, phải Reset rồi ORG như sau một lần EMG.
- **Phía STM32:**
  - Không nhận được yêu cầu hợp lệ nào trong `WDT_MS` (ESP32 ghi 200 ms vào đó trong mọi yêu cầu) thì tắt hết đầu ra (đèn, van).
  - IWDG phần cứng khoảng 200 ms: vòng lặp chính treo thì MCU tự reset, và reset làm đầu ra tắt.
  - Frame kết thúc khi đường truyền rảnh (ngắt IDLE), không chờ timer 5 ms như bản gốc.
  - Broadcast (địa chỉ 0) chỉ thực hiện lệnh ghi và không trả lời.
- **So với bản gốc:** bỏ cờ "auto mode" (coil 16, thanh ghi 1); bảng thanh ghi mới như trên; thêm FC23; kiểm độ dài frame; thêm IWDG.
- Thông số chỉnh trong menuconfig › Machine IO board (panel): baud, địa chỉ, time-out, số lần lỗi, watchdog. Baud phải khớp với `MX_USART1_UART_Init` bên STM32.

### Đo lực

- ADS1220 chạy 1000 mẫu/s. Driver giữ 256 mẫu gần nhất (`loadcell_samples()`).
- **Lực hiển thị** là trung bình trượt `filter_n` mẫu, mặc định 10 (Kconfig). Đổi được trong Settings › Load cell hoặc bằng `lc filter`, giá trị được lưu lại. Lực này chỉ dùng cho hiển thị, phát hiện tiếp xúc khi đang chạy và chống quá tải.
- **Kết quả đo** lấy từ trace đủ tốc độ:
  - Trong lúc nhấn và giữ, mỗi mẫu ADC được lưu kèm vị trí Impact tại thời điểm đó (nội suy giữa các bước 2 ms).
  - Kết thúc giữ thì làm mượt bằng Savitzky–Golay bậc 2, 15 mẫu (`INSPECT_TRACE_HALF` = 7).
  - Từ trace đã làm mượt tính ra: điểm tiếp xúc (chỗ cắt `contact_gf`), lực đỉnh, hành trình, và đường cong lực theo vị trí.
  - Không có trace hoặc bộ đệm đầy (16384 điểm) thì dùng giá trị từng bước làm dự phòng.
- **Nhiễu đo được** (2026-11-27, servo chưa chạy): khoảng 0,9 gf rms mỗi mẫu, chủ yếu do giới hạn của ADC; còn khoảng 0,35 gf sau lọc 10 mẫu. Khi tay chạm vào đầu đo, nhiễu lên 2–3 gf, chủ yếu ở 50 Hz.
- **Kiểm tra dây loadcell:** `lc diag` đo điện áp ngay tại chân ADS1220. Đấu đúng thì AIN0 và AIN1 đều khoảng 50 % AVDD. Một chân 67 %, chân kia 33 % là hai dây của hai cặp E và S bị lẫn nhau (gặp ngày 2026-12-03). Trong khoảng 0,2 s đo, máy không có số đọc lực, nên không chạy lệnh này giữa chu trình.
- **ADC bão hoà** (dây hở hoặc đấu sai): lực bị coi là không hợp lệ, màn hình báo "No signal", không cho tare hay hiệu chuẩn, chu trình đo bị từ chối.
- **Hiệu chuẩn:** lưu ở key `lc_cal` trong machine store. Ngày 2026-12-03, K101-5-20 đã hiệu chuẩn bằng quả cân 100 g: 1235,4 counts/gf, cao hơn datasheet 17 % (ngoài dung sai ±10 %, chưa rõ lý do). Cần kiểm tra lại bằng quả cân 1–1,5 kg. Không có quả cân thì dùng `lc sheet 2039.4 2.0`. Độ nhạy của nó có dung sai ±10 % (tới ±130 gf ở 1300 gf), nên **bắt buộc dùng quả cân** hoặc số mV/V trên phiếu kiểm của chính con đó trước khi đánh giá OK/NG. Khi có quả cân thì làm `lc zero` rồi `lc cal <gf>`, hoặc dùng Settings › Load cell › Weight.

### Đánh giá OK/NG (chủ dự án chốt 2026-12-04)

- Mỗi điểm đo có bộ cài đặt riêng: khoảng nhấn, 3 vị trí tính từ **Start đã teach** (không phải từ chỗ chạm thật), và Min–Max của lực tại từng vị trí.
- Hai cách lấy lực, chọn theo từng điểm:
  - **Moving** (`stop 0`): nhấn một mạch, đọc lực từ trace lúc đi qua từng vị trí.
  - **With stops** (`stop 1`): dừng ở từng vị trí, chờ `delay` ms, rồi lấy trung bình lực trong 20 ms.
- Một vị trí ra ngoài khoảng thì điểm đó NG. Không chạm được nút cũng là NG (trước đây là lỗi dừng máy). Máy **vẫn đo hết các điểm còn lại**; có một điểm NG thì cả sản phẩm NG.
- Min = 0: không có giới hạn dưới. Max = 0: chỉ đo, không đánh giá. Điểm có vị trí chưa đặt giới hạn thì hiện "No limits", không bao giờ được tính là OK.
- Lực vượt `limit` vẫn dừng máy và báo lỗi (bảo vệ loadcell và sản phẩm). `limit` phải lớn hơn mọi Max.
- `repeat` > 1: có một lần nhấn NG thì điểm NG, và giữ số liệu của lần NG đầu tiên.

### Kết quả, QR và file trên USB (`components/result`, từ 2026-12-04)

- **Máy quét QR** gửi mã qua RS232, kết thúc bằng LF, 8N1, mặc định 9600 baud. Nối qua module **MAX3232** (cấp 3,3 V) vào UART2: RX = GPIO27 (P6-37), TX = GPIO26 (P6-32, hiện chưa dùng).
  - Mã thuộc về chu trình tiếp theo và bị xoá khi chu trình đó xong. Chu trình bị dừng giữa chừng thì mã vẫn còn. Mã quét trong lúc máy đang chạy là của sản phẩm sau.
  - Bật **QR code required** thì chưa có mã là không chạy được, kể cả nhấn nút START ngoài.
- **File:** bật **Save to USB** thì mỗi sản phẩm ghi một dòng vào `<ngày>_<model>.csv` ở thư mục gốc của USB (FAT32):
  `Date,Time,QR,Model,Result,P1,P2,...,Counter`, trong đó mỗi P là `F1-F2-F3-OK/NG`, ví dụ `0.4-144.0-129.5-NG`. Lực âm ghi là 0.0, vị trí không đo được ghi `x`. Chỉ ghi chu trình chạy đủ mọi điểm và chạy xong.
  - Mỗi dòng đều mở file, ghi rồi đóng. Không có USB thì máy vẫn chạy, báo W301 và giữ tối đa 500 dòng trong RAM (mất khi tắt nguồn), cắm USB vào là ghi bù.
  - Số điểm đo thay đổi trong ngày thì ghi thêm một dòng tiêu đề mới.
- **Cổng USB:** jumper **H3** trên board chọn cổng USB-A nối thẳng (tháo jumper) hay ba cổng qua hub CH334F (jumper kéo SEL xuống GND). Firmware bật hỗ trợ hub nên cả hai đều dùng được.
- **Đồng hồ:** module **DS3231** trên I2C (P6-4 SDA, P6-6 SCL, 3,3 V, GND), tự nhận khi khởi động. Không có module thì giờ mất khi tắt nguồn (báo W303). Chỉnh giờ ở Settings › Results.
- **Bộ đếm** (Counter, OK, NG) lưu trong machine store key `res_cnt`, cài đặt ở `res_cfg`. Khi kho lưu đầy quá 3/4, bộ đếm chỉ lưu 5 phút một lần cho đến lần khởi động sau.
- **Format USB** (2026-12-17, giống máy dọc): nút **Format** ở Settings › Results and USB, hỏi lại trước khi làm. Xoá hết USB và tạo FAT32 (cluster 32 KB; USB dưới 2 GB thành FAT16), kể cả USB exFAT/NTFS mà máy không đọc được (nhãn "Not FAT32"). USB 64 GB mất vài giây. Các dòng đang chờ được ghi ngay sau đó. Thư mục HISTORY cũng bị xoá: muốn có lại toàn bộ lịch sử trên USB thì bấm Copy all.
- **Console `res`:** `res save|needqr on|off`, `res qr <mã>` (giả lập quét), `res test` (ghi thử một dòng), `res eject`, `res reset`, `res copy new|all`, `res format yes` (xoá USB), `res clock YYYY-MM-DD HH:MM`.

### HMI (800×480)

- **Thanh điều hướng:** Main, Teaching, Jog, Alarms, Settings.
- **Main:** trạng thái, kết quả, các nút ORG / RESET / START / STOP ở hàng dưới.
- **Teaching:** danh sách điểm của recipe, teach X/A/Start (teach End = đặt khoảng nhấn theo vị trí Impact hiện tại), nút **Press** (thông số nhấn, Moving hay With stops) và **Limits** (3 vị trí, Min, Max, lực đo lần cuối).
- **Settings:**
  - Load cell: đồ thị lực theo thời gian, bảng số, hiệu chuẩn theo datasheet hoặc bằng quả cân, số mẫu lọc.
  - IO monitor: các IO của bàn phím trên board IO, kèm đèn báo board có đang trả lời không. Force mode bật/tắt từng đầu ra.
  - Servo, EtherCAT, System.

### Lưu dữ liệu

Dữ liệu nằm trong machine store (phân vùng `mstore`), ghi được cả khi EtherCAT đang OP:

| Key | Nội dung |
|---|---|
| `insp_m` | Thiết lập máy |
| `insp_r1` … `insp_r8` | Các recipe |
| `lc_cal` | Hiệu chuẩn loadcell và số mẫu lọc |
| `panel_cfg` | STOP là NC hay NO, có dùng cảm biến đồng hồ, có dùng còi |
| `res_cfg`, `res_cnt` | Cài đặt kết quả (lưu USB, bắt buộc QR, baud), bộ đếm |

Topology EtherCAT (NVS, namespace `ecat`) và thông số trục của Settings › Servo do component `ecat` và `machine` lưu.

### Lệnh console chính

- `insp`: trạng thái máy.
- `insp home | start [n] | dry [n] | goto <n|load> | stop | reset | hold on|off`
- `insp list | add | ins | del | mv | teach <n> [x|a|start|end] | pos | set <n|all> <key> <v> | check <n|all> <1..3> <mm> <min> <max>`
- `insp machine [axis|safe|load|dir|approach|...]`
- `insp recipe [n]`
- `lc`: trạng thái loadcell.
- `lc watch | tare | filter [n] | dump [n] | zero | cal <gf> | scale | sheet <gf> <mV/V>`
- `mio`: trạng thái board IO (trả lời hay không, version, bộ đếm lỗi hai phía), core của task và khoảng cách dài nhất giữa hai bản tin, IO của bàn phím, và cả 16 bit vào/ra. Cách đọc số đo: mục 10.
- `cpu`: tải hai core, số khung hình mỗi giây, và số lần task LVGL bị kéo ưu tiên lên (mục 10).
- Các lệnh chung của `app_core`: `topo`, `scan`, `accept`, `axis`, `sdo`, `mem`, `screenshot`...

Gõ lệnh không kèm tham số để xem hướng dẫn đầy đủ.

## 7. Đã kiểm đến đâu

| Hạng mục | Trạng thái |
|---|---|
| Màn hình 4", cảm ứng, giao diện 800×480 | Chạy trên board (2026-11-26). |
| Loadcell: đọc, hiệu chuẩn theo datasheet, đo nhiễu, lưu số mẫu lọc qua reset | Chạy trên board (2026-11-27). |
| Đồ thị lực trên trang Load cell | Mới xem trên simulator, **chưa xem trên màn thật**. |
| Trình tự ORG, đo, an toàn, trace có click và nhiễu | Chỉ có test trên PC (129/129) và simulator. |
| EtherCAT với servo thật | Ngày 2026-12-05: 3 driver CL3B-EC507 (AX1–AX3) vào OP, WKC 9/9, không lỗi, RTT tối đa khoảng 100 µs. **Chưa bật servo, chưa ORG, chưa chạy trục.** Reset ESP32 khi bus đang OP làm cả 3 driver báo lỗi 0x821B (mất truyền thông), nhấn Reset là hết. |
| Nút, đèn, còi, van qua board IO | Từ 2026-12-01 đi qua board IO STM32. Có code hai phía, test Modbus trên PC (86/86) và trang IO monitor trên simulator. Đã nạp vào STM32 ngày 2026-12-05: chương trình chạy, 16 đầu ra đều tắt. Đã nối với ESP32 cùng ngày (P6-25/P6-30): hơn 23.000 gói, không rớt gói nào sau khi STM32 trả lời lần đầu; OUT13/OUT15 nháy theo TX/RX. Thấy tín hiệu EMG, START trái, START phải. **Chưa thấy tín hiệu STOP (IN10), RESET (IN12), cảm biến đồng hồ (IN14); chưa thử còi và hai van.** |
| USB flash, máy quét QR, DS3231 | **Chưa.** Chỉ có test trên PC cho nội dung file và cách tách mã; driver USB, MAX3232 và DS3231 chưa chạy trên board. |
| Nhiễu loadcell khi servo đang chạy | **Chưa đo.** |

## 8. Việc tiếp theo (theo thứ tự đề xuất)

0. **Đưa board IO vào chạy:**
   - Nạp `stm32/io_board` vào mạch STM32 bằng ST-LINK (đã làm 2026-12-05, bằng ST-LINK của NUCLEO-F411RE: tháo 2 jumper CN2, nối CN4, nối cả NRST).
   - Thử board riêng bằng Modbus Poll qua USB-TTL (115200 8N1, địa chỉ 1): ghi coil 0, 2, 4, ... 14 phải thấy đèn, còi và van bật/tắt, đọc discrete input 0, 2, 4, 10, 12, 14 phải thấy trạng thái nút và cảm biến. Đây cũng là lúc **kiểm mức logic của đầu vào** (24 V có đọc ra 1 không).
   - Nối TX/RX/GND sang ESP32, gõ `mio`: phải thấy "answering", version 1.01 và số request tăng đều (đã đạt 2026-12-05).
   - Còn lại: STOP (IN10 luôn hở: chưa rõ nút là NO hay dây chưa thông), RESET (IN12), cảm biến đồng hồ (IN14), còi, van CLAMP và FIX.
   - Hỏi chủ dự án: STOP là NC hay NO; thứ tự CLAMP → FIX có đúng không; mất điện hoặc mất kết nối thì nhả cả hai van có an toàn không.
   - Rút dây RX: trong khoảng 0,1 s phải có alarm M201 và dừng khẩn, và sau khoảng 200 ms đèn của board IO phải tắt.
1. **Đưa servo vào chạy:**
   - Nối slave, vào Settings › EtherCAT và Scan → Accept.
   - Trong Settings › Servo, đặt trục Impact Unit = mm và Distance/Rev đúng. Bắt buộc, vì lực nhấn tính theo mm.
   - Gán trục bằng `insp machine axis x|a|i AXn`.
   - Kiểm tra chiều nhấn bằng `insp machine dir`.
   - Teach `insp machine safe` và `load`, rồi thử `insp home`.
2. **Đo nhiễu khi servo đang chạy:** `python firmware\tools\lc_noise.py COM6 4096`. Nếu nhiễu cao hơn nhiều so với 0,9 gf rms thì xử lý nối đất, đi dây và lọc RC trước khi nghĩ đến đổi ADC.
3. **Teach recipe thật:** teach Start cho từng nút, đặt khoảng nhấn và giới hạn lực (`insp check` hoặc Teaching › Limits). Đặt `insp set all vpress 0.8` và `insp machine approach 0.1`, sau đó tính lại tốc độ theo hành trình thật. Chạy `insp dry` trước rồi mới `insp start`.
4. **Đặt giới hạn lực thật:** phần đánh giá đã có (mục 6), nhưng chưa có số liệu từ nút thật. Để trống giới hạn, chạy nhiều sản phẩm tốt, xem cột Last trong Teaching › Limits rồi mới đặt Min–Max. Cách hiểu spec 1,3 kgf ± 20 gf vẫn cần thống nhất với chủ dự án.
5. **Thử file kết quả trên board:** cắm USB FAT32, `res save on`, `res clock ...`, `res test`, rồi mở file trên PC. Sau đó thử máy quét và DS3231.
6. Hiệu chuẩn lại bằng quả cân khi có.

Các hướng đã bàn nhưng chưa làm:
- **Đổi sang ADC tốt hơn** (ADS1262/1263, ADS1235): chưa cần, vì nhiễu sau lọc khoảng 0,3 gf trong khi dung sai là ±20 gf.
- **Cho phép đặt số mẫu làm mượt của trace.**
- **Cho lệnh nhả về standby chạy nhanh hơn.**
- **Cổng RS232 qua USB:** EthercatHMI đã có `components/usb_serial` (cáp PL2303 GC phía sau hub, đã chạy trên board JC1060) để tái sử dụng. Hoặc dùng UART của P4 với module MAX3232.

## 9. Cạm bẫy đã gặp

- **Bật nguồn chung, EtherCAT có thể không lên:** ngày 2026-12-05 lần quét lúc khởi động chỉ thấy 1 trong 3 driver (có thể do driver lên nguồn chậm hơn ESP32), bus bị giữ ở PRE-OP vì sai topology. `recheck` là chạy lại. Firmware chưa tự quét lại; đã đề nghị chủ dự án cho thêm.
- **Bootloader của P4 v3.x quá cỡ** ở log level INFO, vì phân vùng phía trước chỉ có 0x6000 byte. Vì vậy `sdkconfig.defaults` đặt `CONFIG_BOOTLOADER_LOG_LEVEL_WARN=y`. Đừng bỏ dòng này.
- Màn 4" là màn dọc. LVGL vẽ ngang, rồi PPA xoay từng dải ảnh (`CONFIG_LVGL_PORT_ENABLE_PPA=y`).
- **Xé hình khi kéo card** (báo ngày 2026-12-01): trước đây chỉ có một frame buffer, bị ghi trong lúc DSI đang quét. Từ 2026-12-01 dùng hai frame buffer (`CONFIG_BOARD_LCD_DOUBLE_FB`, mặc định bật, tốn thêm 750 KB PSRAM). `components/hmi/hmi_flip.c` cho PPA xoay từng dải thẳng vào buffer đang ẩn, rồi đổi buffer ở ranh giới khung hình. Lệnh `bench` cho thấy bản này còn nhanh hơn bản cũ khoảng 15–20% (ví dụ trang Alarms: refresh lâu nhất 86 ms so với 104 ms), vì bỏ được bước CPU chép dải ảnh vào PSRAM. Nếu có lỗi hiển thị lạ, tắt option này để quay về cách cũ.
- Console không có lệnh `restart`. Muốn reset mà không dùng esptool: mở cổng COM với dtr=False, kéo rts=True khoảng 0,2 s rồi thả.
- **GPIO35 vừa là TXD1 của Ethernet vừa là nút BOOT.** Nhấn BOOT khi đang chạy sẽ làm hỏng khung EtherCAT.
- Khi có lỗi lạ sau lúc đổi Kconfig, xoá `D:\esp\build\ehmi_watchbtn\sdkconfig` rồi build lại.

## 10. Quy tắc kiến trúc và quy ước

Các quy tắc này lấy từ EthercatHMI, và vẫn áp dụng ở đây.

- **Core 1** dành cho EtherCAT: ISR của EMAC, task `emac_rx`, task chu kỳ `ecat` (1 ms). Trên core 1, khi đang OP, đường chu kỳ không được có `printf`, `malloc` hay ghi flash.
  - Ngoại lệ duy nhất (2026-12-15) là task `panel` (board IO, `CONFIG_PANEL_TASK_CORE`). Lý do: trên máy dọc, khi task này ở core 0, mỗi lần vẽ lại trang Home (nút ☰, về Home) làm nó trễ 220–320 ms. Quá watchdog 200 ms của board IO thì board tắt hết ngõ ra.
  - Điều kiện để giữ ngoại lệ này:
    - Ưu tiên của `panel` là 5, thấp hơn `ecat` (19) và `emac_rx` (20). Build báo lỗi nếu nó không thấp hơn `ecat`.
    - Task `panel` không ghi flash, không `malloc` trong vòng lặp, và chỉ log khi có sự kiện: nút đổi trạng thái, mất kết nối, trễ quá 60 ms.
    - Ngắt UART của nó vẫn ở core 0, vì `panel_start()` cài driver ở core 0.
    - Dữ liệu dùng chung với core 0 (cài đặt, thử đèn, trạng thái vào/ra, bộ đếm) chỉ đọc và ghi dưới khoá `s_mux`. Trong khoá chỉ chép dữ liệu.
  - Lúc `ecat` khởi động bus (bật máy, Scan), SOEM chờ bận các khoảng dưới 1 ms, nên `panel` có thể trễ tới khoảng 160 ms (đo trên máy dọc). Khi đó bus chưa ở OP và servo đang tắt.
- **Core 0** chạy LVGL, console, trình tự `inspect`, loadcell và mọi logic còn lại của app.
- **Đọc số đo khi nghi board IO mất kết nối:**
  - Dòng `timing` của `mio`:
    - core của task;
    - khoảng cách dài nhất giữa hai bản tin kể từ lần gõ `mio` trước (mỗi lần gõ, số này bắt đầu đếm lại);
    - số lần khoảng cách quá 60 ms kể từ khi bật máy. Mỗi lần như vậy còn có một dòng cảnh báo trong log, ghi rõ trễ lúc thức dậy, lúc tính ngõ ra, hay lúc gửi bản tin.
  - Bình thường khoảng cách dài nhất là 10–25 ms. Nếu gần 200 ms, board sẽ tắt ngõ ra.
  - Dòng `board` của `mio`: "watchdog tripped N times" là số lần board IO tắt ngõ ra vì không nhận được bản tin. Mỗi lần ESP khởi động lại (nạp, reset) số này tăng 1, như vậy là bình thường. Ngoài các lần đó mà số này tăng là có lỗi.
  - Dòng cuối của `cpu`: số lần một lượt vẽ kết thúc với task LVGL ở trên ưu tiên 4 của nó, và mức cao nhất đã gặp. Nguyên nhân: một task ưu tiên cao hơn chờ một mutex mà LVGL đang giữ, nên FreeRTOS cho LVGL mượn ưu tiên đến hết lượt vẽ. Trong lúc đó các task core 0 có ưu tiên thấp hơn mức mượn phải chờ.
  - `machine_store` (timer, ưu tiên 22) không còn chờ khoá: khoá đang bận thì nó thử lại sau 1 giây.
- HMI và app chỉ trao đổi với EtherCAT qua `ecat_axis_command()` / `ecat_axes_read()` (hàng đợi lệnh và snapshot seqlock). **Không bao giờ gọi `ecx_*` từ LVGL** hay từ trình tự.
- **Không attach lwIP/esp_netif vào EMAC.** SOEM nhận frame thô.
- **Khi đang OP:** không xoá flash và không ghi NVS. Lệnh xoá flash làm treo cả hai core lâu hơn watchdog 100 ms của driver. Muốn lưu dữ liệu thì đi qua `machine_store`, nó chỉ ghi vào trang đã xoá sẵn và có giãn cách.
- **Biến tĩnh lớn đặt trong PSRAM** (`EXT_RAM_BSS_ATTR`). RAM trong cần giữ một khối liền cho draw buffer của LVGL (DMA) và dữ liệu EtherCAT.
- **An toàn kiểu fail-safe:**
  - Mất slave, WKC sai hay driver rời Operation enabled thì trục tự tắt và không tự bật lại.
  - E-stop phải cắt nguồn hoặc STO bằng phần cứng.
- **Không sửa `components/soem/SOEM/`** (bản gốc của upstream). Thay đổi cho nền tảng đặt trong `components/soem/port/`.
- `components/ecat/ecat_catalog_gen.c` là file sinh ra, không sửa tay (xem `vendor/ESI/README.md`).
- Code, chú thích và chữ trên giao diện viết bằng **tiếng Anh**; tài liệu viết bằng **tiếng Việt**.
- Mọi số GPIO, và mọi kênh IN/OUT của board IO, chỉ nằm trong `board_pins.h`.
- Bảng thanh ghi Modbus có ở hai nơi (`mb_slave.h` bên STM32, `mb_master.h` bên ESP32). Sửa thì phải sửa cả hai; `test/mb_test.c` sẽ báo lỗi nếu chúng lệch nhau.
- Thông tin phần cứng phải ghi nguồn, và ghi rõ nếu chưa kiểm chứng.
- **Git:**
  - Không commit `sdkconfig`, `build/` và `managed_components/`.
  - Có commit `dependencies.lock`.
  - `.gitattributes` đặt `* -text` để file được giữ nguyên byte, không bị đổi LF thành CRLF.
- **Repo:** https://github.com/tuan161290/WatchButtonInspect, **public**.
  - Code của dự án theo giấy phép MIT (`LICENSE`), ngoại trừ phần của bên thứ ba:
    - **SOEM** (`components/soem/SOEM/`): GPLv3 hoặc giấy phép thương mại của RT-Labs. Firmware có SOEM khi phân phối dạng binary (ví dụ bán máy kèm firmware) phải theo GPLv3, trừ khi mua giấy phép thương mại. Bên EthercatHMI vẫn chưa chốt chuyện này.
    - **Font Open Sans:** giấy phép OFL.
    - **HAL và CMSIS của ST** (`stm32/io_board/Drivers/`): HAL theo BSD-3-Clause, CMSIS theo Apache-2.0 (file `LICENSE.txt` trong từng thư mục).
    - **File ESI:** của Leadshine.
  - Đừng đưa lên repo này mật khẩu hay tài liệu của khách hàng.
