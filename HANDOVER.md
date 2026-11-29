# Bàn giao: Máy kiểm tra lực nút Samsung Watch (WatchButtonInspect)

Cập nhật: 2026-11-29. Dự án độc lập: chỉ cần ESP-IDF 6.1 là build được (mục 3). Firmware build được, test trên PC qua 98/98. Màn hình, cảm ứng và loadcell đã chạy trên board. **Chưa chạy với servo EtherCAT thật lần nào**, nên chu trình đo mới chỉ được kiểm trên PC và trong simulator.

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
- Bàn phím vận hành:
  - Đầu vào: 2 nút START (nhấn hai tay), STOP, EMG STOP.
  - Đầu ra: đèn hai nút START, đèn STOP, van hút chân không giữ đồng hồ.

### Quyết định đã chốt (đừng đổi khi chưa hỏi chủ dự án)

| Quyết định | Ghi chú |
|---|---|
| Chuyển động **Profile Position (PP)**, không dùng CSP | Chốt 2026-11-18. Vị trí Impact (0x6064) vẫn được đọc mỗi chu kỳ 1 ms. |
| Encoder **tương đối** | Phải về gốc (ORG) cả 3 trục trước mọi chuyển động. |
| Bỏ Wi-Fi và đồng hồ thời gian thực | Chốt 2026-11-26 để tiết kiệm bộ nhớ. Thời điểm của alarm tính từ lúc khởi động. |
| Tốc độ nhấn dưới 1 mm/s, khoảng 0,5 s mỗi lần nhấn | Đề xuất 0,8 mm/s, `approach` 0,1 mm, với hành trình khoảng 0,3 mm. Hành trình thật chưa teach, khi có thì tính lại. |
| Spec khách hàng "1,3 kgf ± 20 gf" | **Tạm gác lại** theo ý chủ dự án. Chưa rõ đây là lực kích hoạt hay lực tải thử. Các giới hạn khác do mình tự đặt. |

## 2. Phần cứng

| Thành phần | Chi tiết |
|---|---|
| Board | Waveshare **ESP32-P4-Module-DEV-KIT**. Chip P4 **v3.2**, flash 16 MB, PSRAM 32 MB. |
| Màn hình | Waveshare **4-DSI-TOUCH-A** (4", không phải 4,3"): ST7701S 480×800 xoay ngang thành 800×480, cảm ứng GT911. Bản 4,3" vẫn chọn được trong Kconfig (`BOARD_LCD_GLASS`). |
| Loadcell | 3 kgf, 0,973 mV/V. Dây: đỏ EXC+, trắng EXC−, xanh lá SIG+, xanh dương SIG−, dây trần là shield. |
| ADC | **ADS1220** trên SPI2, chạy 1000 SPS, gain 128, đo tỉ lệ với AVDD. Hệ số lý thuyết 348,25 counts/gf. |
| Servo | EtherCAT, hãng Leadshine theo dự án gốc. Tên trục AX1/AX2/AX3, gán vai trò bằng lệnh `insp machine axis`. |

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

**Bàn phím vận hành** (mức logic 3,3 V; nút 24 V phải qua optocoupler, đầu ra phải qua MOSFET hoặc relay)

| Tín hiệu | P6 | GPIO | Mức tác động |
|---|---|---|---|
| START 1 (NO) | 25 | 32 | Thấp |
| START 2 (NO) | 30 | 33 | Thấp |
| STOP (NC) | 32 | 26 | Thấp; đứt dây đọc thành STOP |
| EMG STOP (NC, tiếp điểm phụ) | 37 | 27 | Thấp |
| Đèn START 1 | 35 | 46 | Cao |
| Đèn START 2 | 38 | 47 | Cao |
| Đèn STOP | 34 | 48 | Cao |
| Van chân không | 21 | 1 | Cao |

**An toàn:** nút EMG STOP phải tự cắt nguồn hoặc STO của driver bằng phần cứng. GPIO 27 chỉ báo cho phần mềm biết.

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
firmware/
  CMakeLists.txt         project ESP-IDF độc lập
  sdkconfig.defaults     toàn bộ cấu hình (P4 v3.x, 400 MHz, PSRAM, EMAC, SOEM, LVGL, PPA...)
  partitions.csv         cùng offset với EthercatHMI (nvs 0x9000, app 6 MB, mstore 0x610000)
  dependencies.lock      phiên bản component đã khoá: commit file này
  main/main.c            app_main: app_core_start, inspect, panel, loadcell
  components/
    inspect/             recipe, trình tự ORG và đo, task trên core 0, console `insp`
    loadcell/            driver ADS1220, hiệu chuẩn, lọc, console `lc`, Kconfig
    panel/               GPIO bàn phím, đèn, van; console `mio`
    ecat/                EtherCAT: danh mục thiết bị, topology, trục CiA402 (PP/PV/HM), IO, SDO
    machine/             machine store (mstore), thông số trục và teach point, alarm
    soem/                SOEM v2 (GPLv3 hoặc giấy phép thương mại) + port ESP-IDF
    board/ app_core/ hmi/    board DEV-KIT, khởi động EtherCAT/HMI/console, giao diện (mục 3)
  test/                  test trình tự trên PC (MSVC): run_test.py + seq_test.c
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
- **Test trình tự trên PC** (cần Visual Studio có MSVC), chạy từ thư mục `firmware`:
  `python -I test/run_test.py`. Kết quả hiện tại: 98 check, 0 lỗi. Test mô phỏng trục, nút có click và nhiễu loadcell.
- **Simulator HMI** (MSVC): chạy `python tools/hmi_sim/sim_build.py run [page ...]`. Ảnh ra `D:\esp\build\watchbtn_sim\shots`. Simulator dùng `sdkconfig.h` của bản build firmware, nên phải build firmware trước. Mọi thay đổi giao diện nên xem trên simulator trước khi nạp.

## 6. Phần mềm chạy thế nào

### Luồng chính

`app_main` lần lượt gọi:
1. `app_core_start()`: EtherCAT master, HMI, alarm, console. Phần này chép từ EthercatHMI.
2. `inspect_start()`: tải recipe, chạy task trình tự trên core 0, mỗi 2 ms một bước.
3. `panel_start()`: bàn phím và van chân không.
4. `loadcell_start()`: nếu không thấy ADC thì máy vẫn ORG, chạy jog và chạy khô được, chỉ có chu trình đo bị từ chối.

Trình tự (`inspect_seq.c`) là C thuần, không gọi ESP-IDF. Trên board, `inspect.c` nối nó với `ecat_axis`; trên PC, `test/seq_test.c` nối nó với trục giả lập.

### Trình tự

Chi tiết ở đầu file `inspect_seq.h`.

- **ORG:** servo on → ORG Impact → Impact về vị trí an toàn → ORG X và A cùng lúc → X, A về vị trí nạp phôi.
- **Chu trình đo:**
  1. Bật van chân không, chờ `vacuum_ms`.
  2. Với mỗi điểm đang bật:
     - Impact về an toàn.
     - X, A đến điểm.
     - Impact đến standby (cách Start `approach_mm`), chờ ổn định, tare.
     - **Nhấn:** một lệnh chạy từ standby đến End ở tốc độ đo.
     - Giữ (dwell) tại End.
     - Nhả về standby.
     - Lặp lại nếu điểm đặt `repeat`.
  3. Impact về an toàn, X/A về vị trí nạp phôi, tắt van.
- **Quy tắc an toàn trong trình tự:**
  - X/A chỉ được ra lệnh khi Impact đứng ở vị trí an toàn.
  - Lực được giám sát liên tục: `collision_gf` khi đang di chuyển, `limit_gf` của từng điểm khi nhấn.
  - Bước nào cũng có time-out.
  - Gặp E-stop thì dừng trục và báo lỗi; phải reset mới chạy tiếp.

### Đo lực

- ADS1220 chạy 1000 mẫu/s. Driver giữ 256 mẫu gần nhất (`loadcell_samples()`).
- **Lực hiển thị** là trung bình trượt `filter_n` mẫu, mặc định 10 (Kconfig). Đổi được trong Settings › Load cell hoặc bằng `lc filter`, giá trị được lưu lại. Lực này chỉ dùng cho hiển thị, phát hiện tiếp xúc khi đang chạy và chống quá tải.
- **Kết quả đo** lấy từ trace đủ tốc độ:
  - Trong lúc nhấn và giữ, mỗi mẫu ADC được lưu kèm vị trí Impact tại thời điểm đó (nội suy giữa các bước 2 ms).
  - Kết thúc giữ thì làm mượt bằng Savitzky–Golay bậc 2, 15 mẫu (`INSPECT_TRACE_HALF` = 7).
  - Từ trace đã làm mượt tính ra: điểm tiếp xúc (chỗ cắt `contact_gf`), lực đỉnh, hành trình, và đường cong lực theo vị trí.
  - Không có trace hoặc bộ đệm đầy (16384 điểm) thì dùng giá trị từng bước làm dự phòng.
- **Nhiễu đo được** (2026-11-27, servo chưa chạy): khoảng 0,9 gf rms mỗi mẫu, chủ yếu do giới hạn của ADC; còn khoảng 0,35 gf sau lọc 10 mẫu. Khi tay chạm vào đầu đo, nhiễu lên 2–3 gf, chủ yếu ở 50 Hz.
- **Hiệu chuẩn:** lưu ở key `lc_cal` trong machine store. Hiện đang hiệu chuẩn theo datasheet (`lc sheet 3000 0.973`) vì chưa có quả cân. Khi có quả cân thì làm `lc zero` rồi `lc cal <gf>`, hoặc dùng Settings › Load cell › Known weight.

### HMI (800×480)

- **Thanh điều hướng:** Main, Teaching, Jog, Alarms, Settings.
- **Main:** trạng thái, kết quả, các nút ORG / RESET / START / STOP ở hàng dưới.
- **Teaching:** danh sách điểm của recipe, teach X/A/Start/End, thông số nhấn từng điểm.
- **Settings:**
  - Load cell: đồ thị lực theo thời gian, bảng số, hiệu chuẩn theo datasheet hoặc bằng quả cân, số mẫu lọc.
  - IO monitor: các GPIO của bàn phím.
  - Servo, EtherCAT, System.

### Lưu dữ liệu

Dữ liệu nằm trong machine store (phân vùng `mstore`), ghi được cả khi EtherCAT đang OP:

| Key | Nội dung |
|---|---|
| `insp_m` | Thiết lập máy |
| `insp_r1` … `insp_r8` | Các recipe |
| `lc_cal` | Hiệu chuẩn loadcell và số mẫu lọc |

Topology EtherCAT (NVS, namespace `ecat`) và thông số trục của Settings › Servo do component `ecat` và `machine` lưu.

### Lệnh console chính

- `insp`: trạng thái máy.
- `insp home | start [n] | dry [n] | goto <n|load> | stop | reset | vac on|off`
- `insp list | add | ins | del | mv | teach <n> [x|a|start|end] | pos | set <n|all> <key> <v>`
- `insp machine [axis|safe|load|dir|approach|...]`
- `insp recipe [n]`
- `lc`: trạng thái loadcell.
- `lc watch | tare | filter [n] | dump [n] | zero | cal <gf> | scale | sheet <gf> <mV/V>`
- `mio`: IO của bàn phím.
- Các lệnh chung của `app_core`: `topo`, `scan`, `accept`, `axis`, `sdo`, `mem`, `screenshot`...

Gõ lệnh không kèm tham số để xem hướng dẫn đầy đủ.

## 7. Đã kiểm đến đâu

| Hạng mục | Trạng thái |
|---|---|
| Màn hình 4", cảm ứng, giao diện 800×480 | Chạy trên board (2026-11-26). |
| Loadcell: đọc, hiệu chuẩn theo datasheet, đo nhiễu, lưu số mẫu lọc qua reset | Chạy trên board (2026-11-27). |
| Đồ thị lực trên trang Load cell | Mới xem trên simulator, **chưa xem trên màn thật**. |
| Trình tự ORG, đo, an toàn, trace có click và nhiễu | Chỉ có test trên PC (98/98) và simulator. |
| EtherCAT với servo thật | **Chưa.** Board chưa nối slave nào (log báo "no Ethernet link yet"). |
| Bàn phím, đèn, van chân không | Có code và trang IO monitor; **chưa có ghi nhận thử với nút và van thật**. |
| Nhiễu loadcell khi servo đang chạy | **Chưa đo.** |

## 8. Việc tiếp theo (theo thứ tự đề xuất)

1. **Đưa servo vào chạy:**
   - Nối slave, vào Settings › EtherCAT và Scan → Accept.
   - Trong Settings › Servo, đặt trục Impact Unit = mm và Distance/Rev đúng. Bắt buộc, vì lực nhấn tính theo mm.
   - Gán trục bằng `insp machine axis x|a|i AXn`.
   - Kiểm tra chiều nhấn bằng `insp machine dir`.
   - Teach `insp machine safe` và `load`, rồi thử `insp home`.
2. **Đo nhiễu khi servo đang chạy:** `python firmware\tools\lc_noise.py COM6 4096`. Nếu nhiễu cao hơn nhiều so với 0,9 gf rms thì xử lý nối đất, đi dây và lọc RC trước khi nghĩ đến đổi ADC.
3. **Teach recipe thật:** teach Start và End cho từng nút. Đặt `insp set all vpress 0.8` và `insp machine approach 0.1`, sau đó tính lại tốc độ theo hành trình thật. Chạy `insp dry` trước rồi mới `insp start`.
4. **Đánh giá OK/NG: chưa có.** Hiện máy chỉ đo và hiển thị (tiếp xúc, đỉnh, hành trình, đường cong); mỗi điểm chỉ có trạng thái DONE hoặc FAILED. Cần:
   - Chạy thử nhiều nút tốt để lấy đường cong chuẩn. Dạng đường cong khác nhau với nút linear, tactile và click.
   - Thống nhất tiêu chí với chủ dự án, kể cả cách hiểu spec 1,3 kgf ± 20 gf.
   - Thêm giới hạn vào `inspect_press_t` và phần đánh giá vào `trace_analyze`.
5. Lưu hoặc xuất kết quả theo từng sản phẩm (bộ đếm, log). Chưa có.
6. Hiệu chuẩn lại bằng quả cân khi có.

Các hướng đã bàn nhưng chưa làm:
- **Đổi sang ADC tốt hơn** (ADS1262/1263, ADS1235): chưa cần, vì nhiễu sau lọc khoảng 0,3 gf trong khi dung sai là ±20 gf.
- **Cho phép đặt số mẫu làm mượt của trace.**
- **Cho lệnh nhả về standby chạy nhanh hơn.**
- **Cổng RS232 qua USB:** EthercatHMI đã có `components/usb_serial` (cáp PL2303 GC phía sau hub, đã chạy trên board JC1060) để tái sử dụng. Hoặc dùng UART của P4 với module MAX3232.

## 9. Cạm bẫy đã gặp

- **Bootloader của P4 v3.x quá cỡ** ở log level INFO, vì phân vùng phía trước chỉ có 0x6000 byte. Vì vậy `sdkconfig.defaults` đặt `CONFIG_BOOTLOADER_LOG_LEVEL_WARN=y`. Đừng bỏ dòng này.
- Màn 4" là màn dọc. LVGL vẽ ngang, rồi PPA xoay từng dải ảnh (`CONFIG_LVGL_PORT_ENABLE_PPA=y`).
- Console không có lệnh `restart`. Muốn reset mà không dùng esptool: mở cổng COM với dtr=False, kéo rts=True khoảng 0,2 s rồi thả.
- **GPIO35 vừa là TXD1 của Ethernet vừa là nút BOOT.** Nhấn BOOT khi đang chạy sẽ làm hỏng khung EtherCAT.
- Khi có lỗi lạ sau lúc đổi Kconfig, xoá `D:\esp\build\ehmi_watchbtn\sdkconfig` rồi build lại.

## 10. Quy tắc kiến trúc và quy ước

Các quy tắc này lấy từ EthercatHMI, và vẫn áp dụng ở đây.

- **Core 1** chỉ dành cho EtherCAT: ISR của EMAC, task `emac_rx`, task chu kỳ `ecat` (1 ms). Trên core 1, khi đang OP, đường chu kỳ không được có `printf`, `malloc` hay ghi flash.
- **Core 0** chạy LVGL, console, trình tự `inspect`, loadcell và mọi logic của app.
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
- Mọi số GPIO chỉ nằm trong `board_pins.h`.
- Thông tin phần cứng phải ghi nguồn, và ghi rõ nếu chưa kiểm chứng.
- **Git:**
  - Không commit `sdkconfig`, `build/` và `managed_components/`.
  - Có commit `dependencies.lock`.
  - `.gitattributes` đặt `* -text` để file được giữ nguyên byte, không bị đổi LF thành CRLF.
- **Repo:** https://github.com/tuan161290/WatchButtonInspect, **public**.
  - Code của dự án theo giấy phép MIT (`LICENSE`), ngoại trừ phần của bên thứ ba:
    - **SOEM** (`components/soem/SOEM/`): GPLv3 hoặc giấy phép thương mại của RT-Labs. Firmware có SOEM khi phân phối dạng binary (ví dụ bán máy kèm firmware) phải theo GPLv3, trừ khi mua giấy phép thương mại. Bên EthercatHMI vẫn chưa chốt chuyện này.
    - **Font Open Sans:** giấy phép OFL.
    - **File ESI:** của Leadshine.
  - Đừng đưa lên repo này mật khẩu hay tài liệu của khách hàng.
