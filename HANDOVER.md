# Bàn giao: Máy kiểm tra lực nút điện thoại (Phone Button Inspect)

## 0. Bản này khác máy đồng hồ ở đâu (2026-12-27)

Tách từ nhánh T153 của WatchButtonInspect (commit 675a9fe). Mạch: Luckfox Lume (T153), màn hình 5-DSI-TOUCH-B chạy ngang 1280×720; sau này đổi sang 7 inch. Các mục từ 1 trở đi viết cho máy đồng hồ và vẫn đúng cho phần chung (servo, loadcell, board IO, lưu dữ liệu). Chỗ nào khác với mục 0 thì theo mục 0.

**Đã kiểm:** test trên PC, simulator, và chạy trên máy thật từ 2026-12-28; bản đang chạy và phần chưa thử ghi ở các dòng dưới.

| Nút | Điểm | Max Force (A) | Click rate |
|---|---|---|---|
| VOL-UP | 1, 2, 3 | 300–380 gf | từ 35 % |
| VOL-DOWN | 4, 5, 6 | 300–380 gf | từ 35 % |
| POWER | 7, 8, 9 | 330–410 gf | từ 35 % |
| FUNCTION | 10, 11, 12 | 330–410 gf | từ 35 % |

- **Recipe:** ô recipe trống tự lấy mẫu 12 điểm (`inspect_recipe_phone()`), tên "Phone Frame". Spec là các hằng `INSPECT_VOLUME_*` và `INSPECT_POWER_*` trong `inspect_recipe.h`; sửa cho từng điểm ở MANUAL › Teach › Press settings.
- **Hai trục servo** (chốt 2026-12-27): **X** là Impact, nhấn vào nút; **Y** chạy dọc thân máy giữa các điểm. Không có trục xoay A.
  - Mặc định X = AX1 (driver đầu tiên trên cáp EtherCAT), Y = AX2. Thứ tự này là giả định, chưa đối chiếu với máy. Nếu đấu ngược: `insp machine axis x AX2` rồi `insp machine axis y AX1`.
  - Trước khi chạy phải đặt Unit mm và Distance/Rev cho cả X và Y ở MANUAL › Settings › Servo. Thiếu của X thì máy từ chối đo.
  - Về gốc: X về gốc trước rồi lùi về Ready, sau đó Y mới về gốc. Y chỉ chạy khi X đã lùi.
  - Trong code vai trò A vẫn còn (để giữ nguyên định dạng dữ liệu đã lưu) nhưng không có tên trục, nên trình tự bỏ qua nó (`inspect_axis_fitted()`). Trong code trục X có tên `INSPECT_AX_IMPACT`.
  - Mạch nào đã từng chạy bản máy đồng hồ thì còn lưu tên trục cũ: gõ `insp machine axis a none`, `insp machine axis x AX1`, `insp machine axis y AX2`, rồi teach lại.
- **Van kẹp:** không có phanh (`CONFIG_PANEL_BRAKE_OUT` = -1), nên mặc định FIX ở OUT14, CLAMP ở OUT12. Chưa đối chiếu với dây trên máy; đổi bằng `mio fix`, `mio clamp`.
- **Kẹp điện thoại (chủ dự án, 2026-12-28):** 2 van điện từ, 4 xy lanh kẹp cùng lúc. `use_clamp` = `INSPECT_HOLD_TOGETHER` (2): AUTO bật và tắt cả hai van cùng lúc, chờ thời gian dài hơn trong hai số. Đây là mặc định trong mã, nhưng máy đã lưu "fix only" nên phải gõ `insp machine clamp both` một lần, và `mio fix <OUT>` vì FIX đang "not wired". Trên màn hình CLAMP = Clamp 1, FIX = Clamp 2. MANUAL › Jog có Clamp all, Clamp 1, Clamp 2 (`inspect_valve()`, chỉ chạy ở MANUAL). Đã nạp 10:09 ngày 2026-12-28 (sha256 bắt đầu `ed7dd856`, có cả trang IO của driver) và đã đặt `insp machine clamp both`; bản trước `b8a3b1d8` là `/opt/ehmi/ehmi.old`, bản sao ở `D:\esp\backup\lume_phone_2026-12-28_truoc_kep`. Dây trên máy (chủ dự án, 2026-12-28): Clamp 1 (CLAMP) = OUT12, Clamp 2 (FIX) = OUT1, đã đặt `mio fix 1`.
- **Trang Teach: đã thử danh sách điểm kiểu dự án 8 rồi trả về hình điện thoại (28/12, anh yêu cầu rollback).** Máy chạy lại bản `6256c760` từ 01:50 (giờ mạch), mã nguồn build ra đúng sha đó. Bản danh sách `dace1fca` giữ ở `/opt/ehmi/ehmi.old`, mã nguồn ở `D:\esp\backup\src_teach_danh_sach`.
- **Lùi gần giữa các điểm (28/12):** đã có sẵn là Clear far, trên máy chưa đặt. Anh Jog X tới khoảng 9,67 mm rồi Teach › Ready › Back-off › Save Clear far; không được quá 11,17 mm.
- **Teach: Save point không còn cần chạm nút (28/12, anh yêu cầu):** chỉ cần đã về gốc và trục đứng yên. Lý do: sau Find contact lực có thể tụt dưới ngưỡng (3,5 gf) làm nút Save bị khóa. Bản `36f54dc7` (gồm cả phần Test kiểm tra kẹp) **đã nạp 28/12 (02:08 giờ mạch)**; bản trước `6256c760` ở `/opt/ehmi/ehmi.old` và `D:\esp\backup\lume_phone_2026-12-28_truoc_test_kep`.
- **Teach: giữ nút Find contact (anh quyết định 28/12).** Đã làm thử nút "Go to -0.5 mm" thay cho nó, chưa nạp, anh bảo bỏ; mã nguồn đã trả về như cũ.
- **Lưu kết quả ra thẻ nhớ và chép sang USB (anh yêu cầu 28/12, bản build `ca8a9654`, **đã nạp 28/12 lúc 16:36**; bản trước `7bb00cb1` là `/opt/ehmi/ehmi.old`, sao lưu cả dữ liệu và insp log lần chạy 5-52 ở `D:\esp\backup\lume_phone_2026-12-28_truoc_the_nho`; chưa thử thẻ và USB thật):** cách dùng và phần chưa thử ở [luckfox/README.md](luckfox/README.md) mục 4. Bản đã nạp ở `D:\esp\build\ehmi_lume_phone_the_nho\ehmi` (kèm `nguon.tar.gz`): đúng chương trình `7bb00cb1` cộng phần thẻ nhớ, KHÔNG có trang IO đủ chân. Build từ cây mã nguồn chung thì có cả trang IO đó.
- **Trang IO đủ mọi chân của card (anh yêu cầu 28/12, bản build `b8745967`, CHƯA nạp):** 14 đầu vào (card không có IN6, IN8) và 16 đầu ra theo số chân, chân chưa dùng ghi Spare. Force outputs bật tắt được từng OUT, kể cả chân Spare (`panel_force_ch()`); trừ OUT13, OUT15 là đèn TX, RX của card. Đầu vào chỉ xem, không cưỡng chế được (tránh làm giả cảm biến hay dừng khẩn cấp). Rời trang hoặc tắt công tắc thì đầu ra trở lại như máy muốn, chân Spare tắt. VNC không cưỡng chế được.
- **Chân IO của máy điện thoại (anh cho biết 28/12; bản build `7bb00cb1`, đã nạp 28/12 lúc 03:31 giờ mạch, đã bật `mio watch on`; bản trước `44c5a50b` ở `D:\esp\backup\lume_phone_2026-12-28_truoc_sua_IO`):** cảm biến có hàng = **IN9** (bật khi có điện thoại, đã thấy trong nhật ký; trước đây chương trình đọc IN14 của máy đồng hồ), OUT4 = đèn START trái, **OUT8 = đèn START phải** (trước là đèn RESET). Hai đèn START cùng sáng khi đang chạy chu trình; máy không có đèn RESET. Trong `board_pins.h` và `panel.c`. Bật kiểm tra hàng: `mio watch on` hoặc công tắc Sensor ở MANUAL › Jog. Các bảng chân bên dưới là của máy đồng hồ.
- **Nút INIT trên Home (anh yêu cầu 28/12, bản build `44c5a50b`, đã nạp 28/12 lúc 03:24 giờ mạch; bản trước `36f54dc7` ở `/opt/ehmi/ehmi.old` và `D:\esp\backup\lume_phone_2026-12-28_truoc_init`; chưa thử INIT trên máy thật):** sau STOP máy đứng với Y ở điểm đo và kẹp còn đóng, RESET chỉ xóa lỗi. `INSPECT_RUN_INIT` (console `insp init`): xóa lỗi và lỗi driver, bật servo nếu tắt, về gốc nếu chưa có gốc, X về Ready, Y về Ready, nhả kẹp (chờ B2, B4), xóa kết quả trên màn; bộ đếm giữ nguyên. Hỏi lại trước khi chạy. Chạy được từ trạng thái lỗi; bị từ chối khi đang chạy, khi STOP hay dừng khẩn cấp đang nhấn, và từ VNC. Khi máy chưa về gốc, ORG hiện ở chỗ của INIT. Sau STOP thanh dưới ghi STOPPED và INIT sáng xanh.
- **AUTO chạy thật 2 lần (28/12):** 54,7–55,4 s cho 12 điểm, Clear far 9,648 mm chạy đúng. Lực lặp lại tốt giữa 2 lần nhưng 11/12 điểm NG, phần lớn vì Max Force thấp (217–302 gf): cần kiểm tra load cell bằng quả cân chuẩn. P10 lần 1 nhận nhầm click ở 5,5 gf vì Contact force 5 gf quá thấp.
- **Test kiểm tra kẹp (28/12, anh yêu cầu):** chưa kẹp (van tắt, hoặc B1/B3 chưa sáng) thì Test bị từ chối (`INSPECT_ERR_NOT_HELD`, `inspect_seq_held()`), màn hình đề nghị Clamp phone. Test xong giữ nguyên kẹp. AUTO vẫn tự kẹp và tự nhả.
- **Teach: lưu điểm khi servo tắt (28/12, anh yêu cầu):** cả X và Y tắt servo, đã về gốc, không lỗi thì Save point lưu vị trí đang đứng, không cần Find contact, lưu xong không trục nào chạy (`by_hand()` trong `hmi_page_teach.c`; giả lập `SIM_OFF=1`). Đã nạp 11:15 28/12 (sha256 bắt đầu `6256c760`); bản trước `a01d3875` là `/opt/ehmi/ehmi.old` và ở `D:\esp\backup\lume_phone_2026-12-28_truoc_luu_servo_tat`.
- **Trang Teach bỏ 3 dòng hướng dẫn 1-2-3 (28/12, anh yêu cầu):** thay bằng bảng Saved / Now at của Y và X (`pos_table()`, `point_update()` trong `hmi_page_teach.c`); chạm nút thì X hiện chữ "contact" màu xanh. Đã nạp 10:42 28/12 (sha256 bắt đầu `a01d3875`); bản trước `450071c1` là `/opt/ehmi/ehmi.old` và ở `D:\esp\backup\lume_phone_2026-12-28_truoc_teach`.
- **Cảm biến xy lanh (chủ dự án, 2026-12-28, đã đối chiếu với IN trên máy; nạp 10:27, sha256 bắt đầu `450071c1`, bản trước `ed7dd856` là `/opt/ehmi/ehmi.old` và ở `D:\esp\backup\lume_phone_2026-12-28_truoc_cam_bien_kep`):** B1 = IN1 Clamp 1 đã kẹp, B2 = IN3 Clamp 1 đã nhả, B3 = IN5 Clamp 2 đã kẹp, B4 = IN7 Clamp 2 đã nhả. Chu trình chờ đủ thời gian rồi chờ cảm biến, tối đa thêm 3 s (`GRIP_MAX_MS`), quá thì báo `INSPECT_ERR_CLAMP`; đang đo mà mất kẹp quá 100 ms thì dừng, X lùi về Ready. Chỉ áp dụng khi hai van bật cùng lúc. Tắt khi cảm biến hỏng: `mio clampsw off`. Không thấy nhả ở cuối chu trình thì chu trình báo lỗi và không có kết quả OK/NG.
- **Máy mới phải dạy đủ 12 điểm** (Y và X) rồi mới START được; trang AUTO báo mới dạy được mấy điểm. Với recipe 12 điểm, màn hình không cho thêm, xoá hay đổi thứ tự điểm, vì trang chính gắn điểm vào nút theo số thứ tự.
- **AUTO và MANUAL** (chủ dự án duyệt mẫu ngày 2026-12-27, mẫu ở `anh-giao-dien/de-xuat/`):
  - Đổi bằng công tắc trên thanh tiêu đề (`hmi_shell.c`). Vào MANUAL phải nhập mật khẩu (chính là mật khẩu mở menu cũ). Bật nguồn thì máy ở AUTO. Để yên 5 phút thì menu tự đóng, nhưng máy vẫn ở MANUAL và START vẫn khóa.
  - Chế độ do `inspect.c` giữ (`inspect_auto()`, `inspect_auto_set()`), không phải do màn hình: ở MANUAL, `inspect_run()` từ chối chu trình đo dù lệnh đến từ 2 nút START, màn hình hay console. Chỉ đổi được khi máy đứng yên. Máy đang có lỗi, chưa nối servo, chưa về gốc hay chưa dạy đủ điểm **vẫn về được trang AUTO** (chủ dự án yêu cầu ngày 2026-12-27, vì lỗi chưa Reset được thì bị kẹt ở MANUAL); trang đó báo việc cần làm và START vẫn bị từ chối. Khi về AUTO, máy chỉ nhả điện thoại nếu hết lỗi và đã về gốc.
  - Trang AUTO (`hmi_page_main.c`) **giữ nút START** theo ý chủ dự án. Hàng dưới có một dòng báo việc cần làm (`message()`), khi cần thì thêm nút ORG hoặc Reset. Mũi tên của điểm đang đo nhấp nháy; xanh là OK, đỏ là NG, xám là chưa đo. Chạm vào đồ thị hoặc dòng trong bảng để xem chi tiết.
  - MANUAL có Jog (`hmi_page_manual.c`), Teach (`hmi_page_teach.c`), Results, Alarms, Settings. Công tắc bỏ qua cảm biến điện thoại nằm ở Jog; khi đang tắt, AUTO hiện nhãn vàng "Sensor: OFF".
  - Trang Jog làm theo bố cục trang Manual của dự án 8 (chủ dự án yêu cầu ngày 2026-12-27): trên cùng là All Reset, All Servo On, All ORG, All Servo Off; bên trái chọn trục X hoặc Y, xem vị trí, lực, trạng thái và có **Servo On, Servo Off, Reset, ORG riêng của trục đó**, cùng STOP; bên phải là Mode, Step, Speed và 2 nút chạy. Khác dự án 8: nút chạy là mũi tên theo chiều máy thay cho dấu − và +, có thêm Hold phone, Zero force, Phone sensor và Wrong way?.
  - Reset của một trục chỉ xóa lỗi driver trục đó; lỗi của chu trình phải dùng All Reset. ORG riêng của Y chỉ chạy khi X đã về gốc và đang ở Ready; ORG riêng cần servo đã bật.
- **Bảo vệ khi chạy tay** (`inspect_guard.h`): lực từ 20 gf coi là đang chạm, khi đó Y bị khóa và X chỉ tiến từng bước tối đa 0,1 mm; từ 600 gf X chỉ lùi được. Đang chạy mà chạm thì trục tự dừng. Các số này do mình tự đặt, chưa thử trên máy.
- **Tự dò chạm** (`INSPECT_RUN_TOUCH`, console `insp touch <n>`): X tiến chậm tới khi lực đạt ít nhất 30 gf thì dừng. Lưu xong, X tự lùi về vị trí chờ (`INSPECT_RUN_BACK`, `insp back`) và màn hình chuyển sang điểm kế tiếp. Chỉ lưu được khi đầu đo đang chạm và trục đứng yên.
- **Mũi tên chạy tay theo chiều máy:** chiều X lấy từ `impact_dir`; chiều Y lấy từ các điểm đã dạy, chưa dạy thì mặc định gốc ở phía VOL-UP. Sai thì đổi ở Jog › Wrong way?.
- **Tiếng Anh:** mọi chữ trên màn hình là tiếng Anh, theo yêu cầu của chủ dự án ngày 2026-12-27 (trước đó là tiếng Việt). Lớp dịch `inspect_vi` đã bỏ. Bản tiếng Việt đầy đủ còn lưu ở `D:\esp\backup\phone_src_tieng_viet_2026-12-27`.
- **Hình điện thoại và vị trí nút:** `firmware/tools/hmi_phone/make_phone.py` tạo `hmi_phone_img.c` từ `phone_frame.png`. Đổi model máy thì thay ảnh, sửa hàng của 4 nút trong script rồi chạy lại.
- **Tổng, OK, NG** đếm theo điện thoại, không đếm theo điểm.
- **Trang Kết quả** không lưu giới hạn cùng kết quả. Lý do NG (lực hay click rate) suy ra từ recipe đang dùng, nên đổi giới hạn thì lý do của kết quả cũ có thể khác.
- **Card IO của máy này** (ảnh ngày 2026-12-27): đầu nạp SWD 5 chân theo thứ tự nRST, 3V3, SWCLK, GND, SWDIO; đầu BOOTLOADER 5 chân RX, TX, GND, 3V3, 5V là UART mức 3,3 V. Trên mặt card không thấy chip RS-232, nên không cắm thẳng cáp COM vào đầu này. Nạp firmware bằng ST-LINK qua đầu SWD. Đọc qua ST-LINK của NUCLEO-F411RE lúc 15:11 ngày 2026-12-27: STM32F100, flash 64 KB trống hoàn toàn, không khóa đọc; bản sao lưu ở `D:\esp\backup\io_card_2026-12-27`. Sơ đồ nối 3 dây: `anh-huong-dan/so-do-nucleo-card-io.png`. Đã nạp `WatchButtonIO.bin` (15.464 byte, `D:\esp\build\io_board_phone`) lúc 15:13 cùng ngày bằng 3 dây SWCLK, GND, SWDIO, không cần nRST; đọc lại khớp, firmware chạy, không tự reset. Lúc đó card chưa nhận byte nào từ T153, và ba đầu vào ở mức cao là IN0, IN3, IN7. Dây card IO ở phía T153 phải vào chân 15 (RX của card), 13 (TX của card), 14 (GND): `anh-huong-dan/so-do-t153-card-io.png`; trong ảnh lúc 10:31 chúng cắm ở đầu gần cổng CAM. Sau khi cắm đúng (15:37 ngày 2026-12-27): 100 lệnh mỗi giây, 40 giây không lỗi khung nào, khoảng cách lớn nhất giữa hai lệnh 13 ms (đọc bộ đếm trong card qua ST-LINK). Không dựa vào màu dây, theo chữ in RX, TX, GND trên card.
- **Thử nút trên máy (2026-12-27, 15:41, đọc từ card IO):** START trái = IN2, START phải = IN4, dừng khẩn cấp = IN0 (NC, đúng). IN10 = STOP, tiếp điểm thường mở (NO): chủ dự án nhấn STOP lúc 16:33 và IN10 bật theo, nên đã đặt `mio stop no` trên máy (đã lưu; mặc định trong mã vẫn là NC). Loại NO không báo được khi đứt dây, NC an toàn hơn. Chưa thấy IN12 (RESET) bật lần nào; chưa rõ máy có nút RESET rời hay không. IN3 đang bật, IN7 lúc bật lúc tắt, chưa biết đấu gì.
- **Nút RESET trên màn AUTO (2026-12-27):** luôn hiện cạnh START, xanh khi có lỗi cần xóa; gọi `inspect_reset()` (lỗi chu trình và lỗi servo X, Y). Từ chối khi đang nhấn dừng khẩn cấp hoặc máy đang chạy. ORG chỉ hiện khi chưa về gốc. Nhãn "Sensor: OFF" chuyển lên thanh tiêu đề. Đã nạp (sha256 bắt đầu `1134f58a`).
- **Bản đang chạy trên T153 của máy** (nạp lúc 16:50 ngày 2026-12-27 qua `eth0`): giao diện tiếng Anh, trang Jog theo dự án 8, nút RESET trên màn AUTO, sha256 bắt đầu `1134f58a`. Bản trước đó (`15450b58`) là `/opt/ehmi/ehmi.old`; bản sao cả `/opt/ehmi` trước khi nạp ở `D:\esp\backup\lume_phone_2026-12-27_truoc_reset`. Sau khi nạp:
  - Bus có 2 driver CL3B-EC507 (AX1, AX2), WKC 6/6, chu kỳ 1 ms không trễ lần nào, card IO 0 lỗi. Khởi động lại chương trình khi servo có điện thì cả 2 driver báo 0x821B, Reset là hết.
  - Chưa làm: đặt Unit mm và Distance/Rev, về gốc, dạy điểm. FIX đang "not wired", cảm biến điện thoại đang tắt, lực không tải chỉ khoảng -39 gf (nhấn Zero ở trang Jog khi đầu đo để trống).
  - Đồng hồ mất giờ khi tắt nguồn (chưa có pin RTC hoặc pin hết); đã đặt lại bằng `res clock`. Ngày 2026-12-28 đã cắm pin: tắt nguồn dưới 2 phút vẫn giữ giờ.
  - **Vì sao đồng hồ lúc giữ lúc mất giờ (kiểm 2026-12-29):** tắt ngắn (dưới 2 phút) thì giữ, tắt lâu thì mất. Sáng 29/12 kernel đọc chip đồng hồ ra 1970 trước khi `ehmi` chạy, thạch anh 32 kHz vẫn tốt, nên là chip mất nguồn nuôi lúc tắt máy: pin yếu/hết, ngược cực, hoặc tiếp xúc kém ở chân RTC (SH1.0 2 chân). Chưa đo điện áp pin. Kết quả số 1–18 và 33–35 vì thế không có ngày.
  - **Kiểm lại RTC 2026-12-29 14:57 (chỉ đọc):** chip và phần mềm tốt (33 s RTC = 33,01 s hệ thống; `clock.log`: tắt ≤ 7 phút còn giờ 2/2 lần, tắt 11:41→khoảng 13:26 mất giờ). Schematic hãng (GitHub `LuckfoxTECH/Luckfox-Lume-docs`, `Hardware/Schematic/Luckfox Lume Sch.pdf`): H6 chân 1 GND, chân 2 (+) → diode D3 → LDO U9 RT9193-18 → VCC-RTC, và **RS20 0,01 Ω nối VCC-RTC vào LDOA-OUT 1,8 V chung với AVCC, LVDS, DRAM**: tắt nguồn thì pin nuôi cả đường 1,8 V. Riêng LDO U9 cũng ăn khoảng 0,1 mA, nên bỏ RS20 thì CR2032 cũng chỉ được khoảng 3 tháng tắt máy. Chưa đo dòng pin. **Hướng đề xuất, chờ anh quyết:** module DS3231 (0x68) ở chân 1 (3,3 V), 3 (SDA, PD21), 5 (SCL, PD20), 9 (GND) = bus TWI5 `/dev/i2c-5` đang chạy sẵn cho cảm ứng (0x5d) và đèn nền (0x45), không trùng địa chỉ. **Không cần build lại image**: `board_rtc_lume.c` đọc DS3231 thẳng qua `/dev/i2c-5` (kernel không có driver DS1307/DS3231, chỉ có `rtc-pcf8563`).
  - **Cách để pin chỉ nuôi đồng hồ (anh hỏi 2026-12-29, chưa làm):** gỡ RS20 (0603, in "010", mặt dưới; hình `anh-huong-dan/go-RS20-mat-duoi-lume.png`, tọa độ lấy từ `Luckfox Lume.step`: x 22,45, y 6,80 mm). Lúc máy chạy VCC-RTC vẫn có nguồn từ VCC-3V3 → D4 → U9. Schematic công khai không vẽ chip T153, nên việc chân VCC-RTC (116) nằm phía U9 là suy từ tên đường. Đo dòng pin lúc tắt máy trước: vài mA thì đúng do RS20, khoảng 0,1 mA thì không phải. Không cần nạp lại chương trình. Sao lưu trước khi hàn: `D:\esp\backup\lume_phone_2026-12-29_truoc_go_RS20`. Cách không đụng mạch: `ntpd` đã chạy sẵn trong image (pool.ntp.org), hoặc máy tính gửi giờ qua cáp.
  - **Bản sửa đồng hồ (2026-12-29, `D:\esp\build\ehmi_lume_phone_dongho\ehmi`, sha256 bắt đầu `177484139`; **nạp 2026-12-29 10:26, đã thay lúc 10:40 bằng bản gộp ghi ở dưới**, chủ dự án đồng ý):** bản trước là `/opt/ehmi/ehmi.old` (`ca8a9654`), sao lưu ở `D:\esp\backup\lume_phone_2026-12-29_truoc_dong_ho`. Gồm đúng nguồn của bản đang chạy `ca8a9654` cộng phần đồng hồ, không có trang IO mới và bản sửa load cell. Mất giờ thì máy mở hộp đặt giờ khi khởi động (điền sẵn giờ cuối còn nhớ), màn AUTO báo SET THE DATE AND TIME, START bị từ chối (`INSPECT_ERR_NO_CLOCK`) để không còn kết quả thiếu ngày. (Từ chối START đã bỏ theo yêu cầu cùng ngày, xem mục "Mất giờ vẫn cho START".) Mỗi lần mở nguồn và mỗi lần đặt giờ ghi một dòng vào `/opt/ehmi/data/clock.log` (giữ hay mất, tắt bao lâu). Tên file kết quả: `2026-12-29_Phone_Frame.csv`. Test: `luckfox/test/clock_test.sh`.
  - **USB thật đã thử trên máy (2026-12-29):** SanDisk 64 GB FAT32, `res test` và `res copy all` ghi được 35 kết quả vào `HISTORY`. "Save to USB" đã bật lúc nạp bản đồng hồ (10:26).
  - **Công cụ build có lỗi đã sửa (2026-12-29):** `build_wsl.sh` giữ thời gian file, nên build một bộ nguồn cũ hơn ngay sau bộ mới hơn sẽ giữ lại phần dịch của bộ trước. Nay so theo nội dung.
- **Nạp card IO không cần ST-LINK:** dùng T153, xem [luckfox/tools/io_card/README.md](luckfox/tools/io_card/README.md) (chưa thử trên mạch thật).
- **Cổng DB9 ở mặt sau máy là cổng nạp SWD của card IO, không phải cổng COM.** Không cắm cáp USB–RS232 vào đây. Màu dây đọc từ ảnh, chưa đo thông mạch: đỏ nRST, vàng 3V3, xanh lá SWCLK, xanh dương GND, trắng SWDIO.
- **Limit của trục X (thử trên máy 2026-12-28):** cảm biến chủ dự án gọi là Limit − đang cắm vào IN3 (driver hiểu là Home), Limit + vào IN1 (Probe 1); mặc định của CL3B là Limit + = IN4, Limit − = IN5. Cảm biến loại NO, đúng với driver. Khi số vị trí tăng thì X đi về phía cảm biến gọi là Limit −, nên với driver đầu đó là Limit +. Method 17 vì vậy chạy về đầu kia mà không thấy limit nào. Chủ dự án chọn **sửa dây, không ghi vào driver**. Y để Method 27 (cần Home ở IN3) nhưng tín hiệu đang ở IN2.
- **Đảo chiều motor X trong driver (2026-12-28 khoảng 09:30, chủ dự án đồng ý; thay cho ý "không ghi vào driver" ở trên):** dây đã đấu theo tên, Limit + = IN4, Limit − = IN5, X chỉ có hai limit. Đã ghi driver AX1 `0x225C` = 2 (trước là 0) và `0x607E` = 0xC0 (trước là 0), đã lưu bằng 0x1010, đọc lại khớp. Quay lại: ghi cả hai về 0 rồi lưu. **Chưa xác nhận:** sau khi tắt mở nguồn driver, jog số tăng phải về Limit +; Homing method của X phải đổi từ 19 sang 17 rồi Save; IN4 của X chưa thấy sáng lần nào. Tín hiệu Home của Y nay đã vào IN3.
- **Y cũng đã đảo chiều motor trong driver (2026-12-28, chủ dự án yêu cầu):** AX2 `0x225C` = 2, `0x607E` = 0xC0 (trước đều là 0), đã lưu, đọc lại khớp. Y để Method 27 (cần Home = IN3 và Limit − = IN5). Chưa thử chiều sau khi tắt mở nguồn, IN4 và IN5 của Y chưa thấy sáng. Cùng lúc đó X đang ở Method 17 và báo đã về gốc (vị trí 8 xung); chưa biết số 17 đã lưu vào driver chưa.
- **Dòng đỉnh driver Y (2026-12-28, chủ dự án yêu cầu):** `0x2000` (Motion Studio: PA5.00, đơn vị 0,1 A) từ 60 xuống 30 = 3,0 A, rồi 40 = 4,0 A, rồi **35 = 3,5 A** (số đang dùng), đã lưu, đọc lại khớp. Lý do: Y kêu rè. X giữ 60 = 6,0 A. Chưa biết dòng định mức trên nhãn motor Y và chưa thử lại sau khi đổi. Driver chạy vòng hở ở tốc độ thấp (PA2.01 = 18, khoảng 108 rpm), nên ORG 60 rpm có thể vẫn rung. Y đã ORG được với Method 27, X với Method 17.
- **Trang IO có thêm "Servo drives"** (`hmi_page_io_drives.c`, luật kiểm ở `ecat/ecat_drive_in.c`, test `din_test`): IN1 đến IN6 của hai driver, đầu vào nào đã lên, và chân nào đấu sai so với mặc định. Chỉ đọc. Bảng chân lấy từ tài liệu CS3E của Leadshine. Bật/tắt lấy từ 0x60FD: trên máy mới đối chiếu được IN2 và IN3.
- **Bản đang chạy trên T153 từ 2026-12-28 khoảng 09:00** (thay cho bản `1134f58a` ghi ở trên): sha256 bắt đầu `b8a3b1d8`, gồm trang IO "Servo drives" và VNC mới của phiên khác. `/opt/ehmi/ehmi.old` là bản `0ea05a8a`. Sao lưu chương trình và dữ liệu trước khi nạp: `D:\esp\backup\lume_phone_2026-12-28_truoc_servo_drives`.
- **Đổi sang màn 10.1-DSI-TOUCH-B (2026-12-28, 16:58):** mạch được nạp image gốc của Luckfox cho màn mới nên mất chương trình và dữ liệu cũ. Đã cài lại chương trình `ca8a9654` và dữ liệu sao lưu lúc 16:36 (`D:\esp\backup\recipe_2026-12-28_1636`). Khởi động lại: servo WKC 6/6, card IO 0 lỗi, load cell 983 SPS, đủ 12 điểm. Cách bật các cổng: [luckfox/README.md](luckfox/README.md) mục 2. Độ phân giải vẫn 1280×720. Ngay sau đó tại máy đã RESET, về gốc và chạy AUTO. Chưa thử: máy quét QR. Giới hạn lực trong recipe lúc này thấp hơn spec (điểm 1–6: 200–280, 7–10: 230–310, 11: 330–410, 12: 230–330 gf). Mẫu giao diện mới, chờ duyệt: `anh-giao-dien/de-xuat-10inch/`.
- **GÁC LẠI, KHÔNG NẠP (anh bảo 2026-12-29 chiều: "tạm thời chưa thêm gì"; mã nguồn trong cây này và `src_gop` đã trả về đúng bản đang chạy `99800ddf`, giao diện Mica chỉ còn trong `nguon.tar.gz` của nó):** `D:\esp\build\ehmi_lume_phone_mica\ehmi` (sha256 `108f399d…`, version `675a9fe-mica-1229`, mã nguồn `nguon.tar.gz` cạnh nó) = bản đang chạy `99800ddf` + **giao diện kiểu Mica Alt** (anh yêu cầu 2026-12-29; bản nền sóng `12c4b201` anh chê xấu, bỏ; bản `7d543655` trong hơn, kính 18/50 %, anh xem rồi bảo để nền như cũ, bỏ). Nền xanh băng nhòe, ngả tím nhẹ, tính lúc khởi động (`hmi_backdrop.c`): 3 ảnh 1280×720 RGB565, 5,5 MB RAM: nền trần, nền nhìn qua kính 42 % trắng (khung) và 78 % trắng (hàng trên của AUTO, nút); đổi độ trong ở `s_white`. `hmi_glass()` vẽ nền khung bằng phần ảnh tương ứng, không trộn màu lúc vẽ vì RGB565 trộn màu nhạt bị ngả xám/hồng/xanh. Ô có màu nền khác trắng và mọi thứ trong hộp thoại thì đặc. Hình điện thoại tách nền trắng (RGB565A8, `make_phone.py`); thanh MANUAL vẫn vàng. Dòng thông báo góc dưới trái ẩn trong lúc chu trình AUTO chạy, hiện lại khi xong, khi lỗi hoặc EMG; các nút không đổi chỗ. Đã thử trên PC: `flow` và `flow_type` 0 lỗi, `remote_test` 5 phần đạt; chưa đo trên máy (xem dòng `hmi_backdrop: 3 pictures … drawn in … ms` trong log, `ehmi-cmd cpu`, `free` sau khi nạp). Cân bằng màu lưu trong máy là R 95 G 100 B 95 % (chỉnh cho màn 5 inch cũ, làm màn 10 inch ám xanh lá): cần đưa về 100/100/100 (`ehmi-cmd "display rgb 100 100 100"` hoặc Settings > Display).
- **ĐIỀU TRA "đầu đo không chạm nút, không đo được lực" (2026-12-29 14:45, chỉ đọc, chưa sửa gì):** lịch sử 66 chu trình / 792 điểm trong máy: 0 điểm "not touched". Vị trí chạm so với Start lúc 14:13–14:44: −0,14…+0,05 mm; các máy khác từng gặp: gần hơn tới 0,9 mm (VOL-DOWN, 29/12 trưa), sâu hơn tới 0,42 mm (P4, 28/12 16:01); vùng tìm là −0,5…+1,0 mm. Hai chu trình dừng giữa chừng (14:36 P6, 14:38 P10) là M112 "No load cell reading" khi X còn đang chạy tới nút: `loadcell.c` cắt lực vì `link_ok()` đọc lại thanh ghi sai 2 lần liền. Cả 8 lần "out of step" trong ngày (5 lần 10:40–11:12, 3 lần từ 14:13) mẫu lực ngay lúc đó đều bình thường (lệch < 900 count), nên có thể phần kiểm tra báo oan hoặc chỉ là nhiễu thoáng qua; log chưa ghi byte đọc về nên chưa kết luận được. Đề xuất, chờ anh cho phép: mẫu còn bình thường thì đọc lại thanh ghi thêm vài lần trước khi cắt lực, và ghi byte đọc về vào log. Ngoài ra 4 điểm NG click 5,6–13,5 % (P2 14:28, P4 14:32, P8 14:39, P11 14:46) là lực tụt 11–27 gf trong ≤ 0,003 mm giữa đường ấn rồi tăng lại, máy nhận nhầm là click; bình thường các điểm này 48–67 %.
- **TightVNC từ PC không vào được (2026-12-29 17:50):** VPN SoftEther của XArena trên PC giành đường 169.254.0.0/16. Đã thêm đường cố định trên PC (chủ dự án đồng ý): `New-NetRoute -DestinationPrefix 169.254.62.246/32 -InterfaceAlias "Ethernet 2" -NextHop 0.0.0.0 -RouteMetric 1`; gỡ: `Remove-NetRoute -DestinationPrefix 169.254.62.246/32`. Mạch đổi địa chỉ hoặc cắm cổng mạng khác thì phải thêm lại.
- **ĐANG CHẠY trên máy, nạp 2026-12-29 19:00** `D:\esp\build\ehmi_lume_phone_stop_xanh\ehmi` (`d4f9fbae`, 675a9fe-1229p; bản trước nó `86a89ef9`, sao lưu `D:\esp\backup\lume_phone_2026-12-29_truoc_stop_xanh`): STOP ở trang AUTO nền xanh dương `0x005DB5`, chữ trắng (`STOP_BLUE`); START vẫn cam nhạt. Logic không đổi.
- đã chạy trên máy từ 18:35 tới 19:00 ngày 2026-12-29 `D:\esp\build\ehmi_lume_phone_mau_nut\ehmi` (`86a89ef9`, 675a9fe-1229o; bản trước nó `b930536f`, sao lưu `D:\esp\backup\lume_phone_2026-12-29_truoc_mau_nut`): START và STOP ở trang AUTO màu cam nhạt `0xFFB672`, chữ đen (`RUN_PEACH`, `RUN_INK` trong `hmi_page_main.c`). START chưa bấm được thì vẫn xám. STOP ở Jog và Teach giữ cam đậm. Logic không đổi.
- đã chạy trên máy từ 18:21 tới 18:35 ngày 2026-12-29 (bản trước còn ở `/opt/ehmi/ehmi.old` = `bc18e132`, sao lưu `D:\esp\backup\lume_phone_2026-12-29_truoc_copy`): **Teach > Press settings > "Copy to points" chọn được điểm nhận** (yêu cầu 2026-12-29): chọn từng điểm, cả phím hoặc All points; Max Force chỉ chép khi bật nút "Max Force … too". `D:\esp\build\ehmi_lume_phone_copy\ehmi` (sha256 `b930536f…`, 675a9fe-1229n). Bài thử: `sim_build.py run flow_copy` với `SIM_READY=1`.
- **Đã chạy trên máy 2026-12-29 17:57–18:21** (bản trước nó `bc2d4245`, sao lưu `D:\esp\backup\lume_phone_2026-12-29_truoc_always`): **mở khóa bấm từ PC kiểu "Always"** (yêu cầu 2026-12-29: ngồi ở PC bấm được, không phải mở khóa mỗi lần kết nối). Hộp hỏi tại máy có ba nút Always / This time / Cancel. Always lưu ở khóa `rc_keep`, còn sau khi khởi động lại, không có hạn 10 phút; dừng khẩn cấp thì khóa tới khi RESET tại máy; chạm nhãn "PC control ON" thì bỏ. Vẫn chỉ tại máy: jog giữ nút, Force outputs, phanh, cài đặt STOP và cảm biến điện thoại. `D:\esp\build\ehmi_lume_phone_pc\ehmi` (sha256 `bc18e132…`, 675a9fe-1229m). Bài thử: `luckfox/test/remote_test.sh` phần `always` (chạy riêng, không cùng lúc với build).
- **Đã chạy trên máy 2026-12-29 17:31–17:57** (bản trước nó `b5fc0c06`, sao lưu `D:\esp\backup\lume_phone_2026-12-29_truoc_an_dong`): **ẩn dòng báo góc dưới trái khi chu trình AUTO đang chạy** (yêu cầu 2026-12-29), hiện lại khi đo xong, có lỗi, dừng khẩn cấp; ORG, INIT, Test vẫn hiện. `D:\esp\build\ehmi_lume_phone_an_dong\ehmi` (sha256 `bc2d4245…`, 675a9fe-1229k). Hàng nút canh phải để không xê dịch.
- **Đã chạy trên máy 2026-12-29 17:02–17:31** (bản trước nó `f7cd96d8`, sao lưu `D:\esp\backup\lume_phone_2026-12-29_truoc_click_max`). **Click rate cả 12 điểm đặt 40–75 %**, đã khởi động lại và đọc lại đúng. **Hộp Press settings có thêm ô Click rate to và mũi tên < > qua lại giữa các điểm.** `D:\esp\build\ehmi_lume_phone_click_max\ehmi` (sha256 `b5fc0c06…`, 675a9fe-1229j, `nguon.tar.gz` bên cạnh). `click_max_pct` trong `inspect_press_t`, 0 = không giới hạn trên (mặc định của mọi điểm đang có, chấm như cũ). Recipe vẫn lưu dạng phiên bản 7, giới hạn trên lưu riêng ở khóa `insp_c<slot>`, nên nạp lại bản cũ vẫn đọc được recipe (chỉ mất giới hạn trên). Console: `insp set <n|all> clickmax 75`. Bài thử: `sim_build.py run flow_press` với `SIM_READY=1`. chartlink (chỉ bo ESP32) chưa gửi giới hạn trên.
- **Đã chạy trên máy 2026-12-29 16:49–17:02, đồ thị AUTO gọn lại** (bản trước nó `ba58aa0d`, sao lưu `D:\esp\backup\lume_phone_2026-12-29_truoc_do_thi`): `D:\esp\build\ehmi_lume_phone_do_thi\ehmi` (sha256 `f7cd96d8…`, version `675a9fe-1229i`, nguồn cạnh đó) = bản trước + chỉ `hmi_page_main.c` (`build_key`, `key_draw`): đồ thị thu nhỏ, thang lực bên trái với vạch ở lực tròn, 96 điểm vẽ mỗi đường.
- **Recipe trên máy, đổi 2026-12-29 ngay trước lần nạp này (chủ dự án đồng ý): Click drop 10 → 40 gf cho cả 12 điểm.** Lý do: 16:44 điểm 5 bị chốt A = 202,5 gf vì lực chớp tụt 26,6 gf trong 0,002 mm; từ 14:00 có 7 lần như vậy (tụt 11–27 gf). Click thật của 546 điểm OK tụt ít nhất 88,8 gf. Nguyên nhân nhịp chớp chưa rõ.
- **Giới hạn điểm 7–12 (POWER, FUNCTION) đổi trên máy 2026-12-29, khoảng 16:50, theo yêu cầu người dùng:** Max Force 180–300 gf, click rate từ 40 % (trước: điểm 7–9 200–300, điểm 10–12 190–290 gf, 35 %). Điểm 1–6 giữ nguyên (VOL-UP 250–380, VOL-DOWN 200–330 gf, 35 %). Chỉ đổi recipe bằng `insp set`, không nạp lại. Recipe trước khi đổi: `D:\esp\backup\recipe_2026-12-29_truoc_spec_p7_p12`.
- **File Excel ghi đúng trên máy thật (2026-12-29 16:44):** 12 ms, đọc lại đủ 21 dòng.
- **Đã chạy trên máy 2026-12-29 16:41–16:49, tên phím chuyển xanh / đỏ** (bản trước còn ở `/opt/ehmi/ehmi.old` = `c6c5dff1`, sao lưu `D:\esp\backup\lume_phone_2026-12-29_truoc_phim_xanh_do`): `D:\esp\build\ehmi_lume_phone_key_xanh_do\ehmi` (sha256 `ba58aa0d…`, version `675a9fe-1229h`, nguồn cạnh đó) = bản đang chạy + chỉ `hmi_phone.c`, `hmi_page_main.c`, `hmi_internal.h` (`hmi_key_result`): ở AUTO, tên phím trên hình điện thoại và trong bảng 3-Point Results có nền xanh lá khi mọi điểm của phím OK, nền đỏ khi có một điểm NG (hoặc chu trình dừng lỗi ở đó). Trên hình, phím đang đo vẫn xanh dương. Trang Teach không đổi. `flow` 0 bad.
- **Đã chạy trên máy từ 2026-12-29 16:30 (chưa chạy chu trình nào), file Excel đã định dạng + cột Click Rate** (bản trước còn ở `/opt/ehmi/ehmi.old` = `d31b30b9`, sao lưu `D:\esp\backup\lume_phone_2026-12-29_truoc_excel`): `D:\esp\build\ehmi_lume_phone_excel\ehmi` (sha256 `c6c5dff1…`, version `675a9fe-1229f`, nguồn `nguon.tar.gz` cạnh đó) = bản `2edda72b` ở dòng dưới + `components/result/result_xlsx.c`: cạnh mỗi file CSV trên USB (thư mục gốc và HISTORY) có file `.xlsx` cùng tên, dựng lại từ CSV sau mỗi lần đo (ghi ra `.tmp` rồi đổi tên; CSV vẫn là bản gốc). Chỉ có trên Lume. File chép từ thẻ nhớ sang `RESULTS` vẫn chỉ là CSV. Đã thử: `luckfox/test/xlsx_test.py` 31 mục (openpyxl), LibreOffice mở đúng, bộ PC 409, `files_test` 57, 0 lỗi. Chưa mở bằng Excel thật (Excel trên PC chưa kích hoạt nên không điều khiển được), chưa ghi USB thật bằng bản này.
- **Không nạp riêng, đã gộp vào bản trên (2026-12-29 16:20, cột Click Rate):** `D:\esp\build\ehmi_lume_phone_click_rate\ehmi` (sha256 `2edda72b…`, version `675a9fe-1229e`, nguồn `nguon.tar.gz` cạnh đó) = bản `d31b30b9` đang chạy + chỉ `components/result`: sau cột Counter có thêm một cột `P<n> Click Rate %` cho mỗi điểm (số trần, `x` khi không có click). Cột cũ không đổi chỗ. Bộ đệm tiêu đề 128 → 512 ký tự (`RESULT_HDR_MAX`; để 128 thì không ghi được file), file có sẵn được dò tới tiêu đề **cuối cùng** (`result_csv_look`) nên không lặp tiêu đề mỗi lần bật máy. Đã thử: `result_test` 20, cả bộ PC 409, `files_test` 57, 0 lỗi; xuất lại 82 lần đo thật trong `reslog.bin` của máy, 984 giá trị khớp (mẫu: `mau-file-usb/`). Chưa thử ghi USB thật bằng bản này.
- **Manh mối thanh ghi ADS1220 đọc sai (bản `d31b30b9`, 2026-12-29 16:16, giữa một chu trình, chu trình vẫn xong và OK):** đọc `0E C5 80 01` thay vì `0E C4 C0 00` = mất đúng 1 bit ở byte thứ hai rồi mọi bit sau dịch 1, tức ADC đếm thừa một xung **SCLK** (chân 23). Nghi dây SCLK/GND hơn dây CS. Tới 16:26 có thêm ba lần: `0E 1D 80 01`, `1D 89 80 01` hai lần (cả bốn byte dịch đúng 1 bit), lần nào số lực cũng đúng và máy không dừng.
- **Đã chạy trên máy 2026-12-29 16:08–16:30, ô Force không nhảy + tự kiểm tra load cell không báo nhầm** (bản trước còn ở `/opt/ehmi/ehmi.old` = `10e82f06`, sao lưu `D:\esp\backup\lume_phone_2026-12-29_truoc_force_lc`): `D:\esp\build\ehmi_lume_phone_force_lc\ehmi` (sha256 `d31b30b9…`, version `675a9fe-1229d`, nguồn `nguon.tar.gz` cạnh đó) = bản `10e82f06` + hai phần:
  - Ô số Force ở Jog và Teach bề rộng cố định, canh phải (`hmi_page_manual.c`, `hmi_page_teach.c`); `hmi_number()` trong `hmi_widgets.c`: số làm tròn thành 0 thì không có dấu trừ (cả Position của Jog, tọa độ của Teach). Bộ giả lập có thêm `SIM_FORCE=<gf>`.
  - `loadcell.c`: thanh ghi ADS1220 đọc lại sai thì xem tiếp ở các mẫu sau, sai `DOUBT_MAX` = 5 mẫu liền mới cắt lực; mẫu gần mẫu trước (dưới `LOOK_COUNTS`) vẫn dùng, mẫu nhảy xa thì bỏ. Nhật ký ghi các byte đọc được; `lc` có thêm "in doubt". **Lý do:** ngày 29/12 có 18 lần báo "out of step", lần nào mẫu trước đó cũng bình thường, 3 chu trình bị dừng M112 (14:36, 14:39, 15:59 điểm 2). Vì sao thanh ghi đọc sai thì chưa biết (nghi CS chân 24 không tới chip): xem các byte trong nhật ký sau khi nạp. Thử: `luckfox/test/loadcell_test.sh`.
- **Đã chạy trên máy từ 15:46 tới 16:08 ngày 2026-12-29, bản hết đơ màn hình** (bản trước nó `99800ddf`, sao lưu `D:\esp\backup\lume_phone_2026-12-29_truoc_het_do`): `D:\esp\build\ehmi_lume_phone_het_do\ehmi` (sha256 `10e82f06…`, version `675a9fe-1229b`, nguồn `nguon.tar.gz` cạnh đó) = bản `99800ddf` + đúng một file `luckfox/port/label_copy_lume.c` (`--wrap=lv_draw_label` trong `luckfox/CMakeLists.txt`). **Lỗi:** khoảng 15:33 máy đơ khi mở Settings, màn đứng ở trang Alarms, cảm ứng chết, chương trình vẫn chạy (EtherCAT, inspect, console bình thường), không ai nối VNC. Một luồng vẽ của LVGL (tid 518, 100 % một lõi) lặp mãi trong `lv_draw_label_iterate_characters` với dòng "Version … · up …" của Settings: nhãn kiểu DOTS cất "..." ngay trong chữ của nó, `LV_EVENT_GET_SELF_SIZE` (hỏi từ `draw_scrollbar` của chính nhãn đó, sau mỗi lần đổi chữ) gỡ dấu ra rồi gắn lại trong lúc luồng vẽ đang đọc; độ dài dòng lấy lúc chưa có dấu dài hơn chữ còn lại (dấu "·" 2 byte) thì vòng lặp không bao giờ hết. Bản `99800ddf` dễ gặp vì tên phiên bản dài làm dòng này bị cắt. Sửa: mọi chữ được chép riêng (`text_local`) trước khi giao cho luồng vẽ. Thử: `luckfox/test/label_test.sh` (không sửa thì treo, có sửa thì chạy hết 1000 khung). Bằng chứng lấy từ máy lúc đơ nằm trong scratchpad `treo/`, chép ở `D:\esp\backup\treo_man_hinh_2026-12-29`.
- **Đã chạy trên máy từ 14:03 tới 15:46 ngày 2026-12-29** (bản trước nó `eebc35df`, sao lưu `D:\esp\backup\lume_phone_2026-12-29_truoc_chay_het`): `D:\esp\build\ehmi_lume_phone_chay_het\ehmi` (sha256 `99800ddf…`, version `675a9fe-fullrun-1229`, mã nguồn `nguon.tar.gz` cạnh nó) = bản mở khóa ở dòng dưới + **chu trình AUTO chạy hết 12 điểm dù có điểm quá lực** (anh yêu cầu 2026-12-29). Trong chu trình đủ điểm: (1) lực vọt quá 1,5 × giới hạn (1500 gf) khi đang ấn: điểm đó NG, X lùi, sang điểm sau; trước đây dừng máy; (2) X chạm phím sớm lúc chạy nhanh tới vị trí chờ, cách Start đã dạy tối đa 2 mm (`HIT_NEAR_MM`), trạng thái mới `INSPECT_ST_HIT`: X dừng, lùi về Ready, kiểm tra hết lực, điểm NG (`limit_hit`, `presses = 0`), sang điểm sau; trước đây M113. Vẫn dừng máy: chạm xa hơn 2 mm, Y chạm vật, lực không hết sau 0,5 s hoặc còn khi X đã ở Ready, mất loadcell, lỗi trục. Test một điểm giữ như cũ. Màn AUTO ghi "Over … gf" dưới điểm đó. Đã thử trên PC: `seq_test`/`log_test` 409 mục, `remote_test` 5 phần, `flow` 0 lỗi; **chưa thử chu trình trên máy**. Lý do: log máy 13:41–13:54 có hai lần M113 ở điểm 4 (VOL-DOWN), chạm sớm 0,905 và 0,65 mm, trong khi standby chỉ 0,5 mm.
- (đã gộp vào bản trên, không nạp riêng) **Mở khóa từ PC, 2026-12-29 11:40:** `D:\esp\build\ehmi_lume_phone_mo_khoa\ehmi` (sha256 `8f072ebf…`, version `675a9fe-unlock-1229`) = bản đang chạy `eebc35df` + mở khóa điều khiển từ PC qua VNC, chủ dự án yêu cầu (`luckfox/hmi/hmi_remote_lume.c`, cách dùng ở `luckfox/README.md`). Không kèm trang IO mới. Đã thử trên PC bằng `luckfox/test/remote_test.sh`; chưa thử trên máy.
- đã chạy trên máy từ 11:23 tới 14:03 ngày 2026-12-29: `D:\esp\build\ehmi_lume_phone_hai_khoi\ehmi` (sha256 `eebc35df…`, version `675a9fe-blocks-1229`) = bản `bca26187` + trang AUTO tách hàng trên thành hai khối viền đậm: Force và Tact time; Total, OK, NG và Reset count (`tile()`, `frame()` trong `hmi_page_main.c`). Chỉ đổi giao diện. Không kèm trang IO mới. Bản trước `bca26187` là `/opt/ehmi/ehmi.old`; sao lưu `D:\esp\backup\lume_phone_2026-12-29_truoc_hai_khoi`.
- **Mất giờ vẫn cho START, cảnh báo đỏ (2026-12-29, chủ dự án yêu cầu; `D:\esp\build\ehmi_lume_phone_canh_bao_gio\ehmi`, sha256 bắt đầu `bca26187`; đã chạy trên máy từ 11:12 tới 11:23 ngày 2026-12-29, chủ dự án đồng ý):** bản trước nó là `54802566`, sao lưu ở `D:\esp\backup\lume_phone_2026-12-29_truoc_canh_bao_gio`. bỏ `INSPECT_ERR_NO_CLOCK`. Chưa đặt giờ thì "Set clock" nền đỏ trên thanh tiêu đề ở mọi trang, cả lúc đang đo; màn AUTO báo đỏ "DATE AND TIME NOT SET" khi đã sẵn sàng đo (chạm vào để đặt giờ, thay nút SET). Kết quả lúc đó không có ngày, file USB tên `NODATE_...`. Hộp đặt giờ lúc bật máy vẫn còn, bấm Cancel là chạy tiếp được. Cùng bản này: `loadcell.c` đọc lại thanh ghi ADC ngay khi lực nhảy quá 13 gf giữa hai mẫu (`LOOK_COUNTS`); bản trước có thể lọt số lực sai tới 32 ms khi bit lệch. Nguồn: bản `54802566` cộng hai phần này, không có trang IO mới.
- **ADC trên máy vẫn thỉnh thoảng lệch bit (2026-12-29, bản `54802566`):** trong 22 phút đầu có 5 lần, đều lúc máy không chạy chu trình (10:45, 10:48, 10:59 hai lần, 11:01), tự nối lại sau 0,07 giây. Nếu xảy ra lúc đang đo thì chu trình dừng với lỗi NO FORCE. Cần kiểm dây CS (chân 24), GND, độ dài dây.
- **Bản gộp (đã thay lúc 11:12 bằng bản ở trên; `D:\esp\build\ehmi_lume_phone_gop\ehmi`, sha256 bắt đầu `54802566`, nạp 2026-12-29 10:40, chủ dự án đồng ý):** bản trước là `/opt/ehmi/ehmi.old` (`177484139`), sao lưu cả chương trình và dữ liệu ở `D:\esp\backup\lume_phone_2026-12-29_truoc_ban_gop`. Sau khi nạp: 12 điểm giữ nguyên, WKC 6/6, card IO 0 lỗi, ADC 983 SPS, mất 0 lần. Hai driver báo 0x821B vì chương trình khởi động lại, RESET là hết. Số 0 lực lưu trong máy là số sai (-288363, lưu lúc ADC lệch bit), nên mỗi lần khởi động lực hiện khoảng 733 gf cho tới khi ORG, INIT hoặc Zero; muốn sửa hẳn thì Zero khi đầu đo để trống rồi lưu lại hệ số ở Settings > Load cell. Chưa thử trên máy: nhập số ở Teach, tare khi INIT, tự nối lại ADC. Nguồn: bản `177484139` (đã build lại để đối chiếu, chỉ khác giờ build) cộng phần sửa load cell, tare khi INIT và nhập số ở trang Teach; không có trang IO mới. Nguồn kèm theo: `nguon.tar.gz` cùng thư mục. Không nạp bản `ehmi_lume_phone_loadcell` nữa: bản đó thiếu phần sửa đồng hồ.
- **Teach bằng cách nhập số (2026-12-29, chủ dự án yêu cầu; `hmi_page_teach.c`, `type_cb` tới `type_go_cb`):** chạm ô Y hoặc X ở cột Saved để gõ; điểm chưa dạy thì hỏi Y rồi X. Lưu xong trục không chạy và vẫn ở điểm đó. X là vị trí chạm nút: máy chạy nhanh tới trước đó `approach_mm`, nên X sâu hơn điểm chạm đã biết từ `approach_mm` trở lên thì hộp hỏi báo đỏ, vẫn cho lưu. Khoảng nhận: Y cách Ready tối đa 300 mm, X từ `approach_mm` đến 50 mm trước Ready; đây là chặn gõ nhầm, không phải giới hạn hành trình (chưa biết hành trình thật). Ready và Clear vẫn dạy bằng vị trí trục. Thử trên simulator: `flow_type` với `SIM_TAUGHT=5`. Bố cục 10 inch mới phải giữ tính năng này.
- **Lực load cell nhảy loạn, máy dừng M113 (2026-12-29, bản sửa nằm trong bản gộp ở trên, đã nạp 10:40):**
  - Đo được: dữ liệu ADS1220 lệch 7 bit nên lực sai hàng nghìn gf; load cell vẫn tốt (nhiễu khoảng 300 đếm sau khi ghép lại bit). Người dùng thấy AGND chưa nối DGND và cho đấu thông.
  - ADC vẫn trả lời 20/20 lần khi đảo mức CS, nên nghi dây CS (chân 24) không tới module; chưa kiểm chứng bằng đồng hồ. Có CS thì một xung nhiễu không gây lệch lâu được.
  - Từ 08:14 ADC không trả lời nữa (10:28 đã chạy lại: 983 SPS, nhiễu khoảng 250 đếm, 0 lỗi SPI), chương trình cũ vẫn báo 0.00 gf hợp lệ trong vài phút: **bảo vệ quá lực mù lúc đó**.
  - `loadcell.c` nay đọc lại thanh ghi ADC mỗi 32 mẫu, khi mẫu nhảy vọt hoặc đứng yên, và trước khi tare. Sai thì báo không có lực, ngừng clock 70 ms rồi cài lại ADC. Lệnh `lc` có thêm số lần mất (`lost n times`).
  - INIT cũng tare lực về 0 khi X đã về Ready (ORG vốn đã có).
  - Thử trên PC: `run_test.py` và `luckfox/test/loadcell_test.sh` (ADS1220 giả lập) đều đạt; code cũ chạy cùng phép thử thì sai như trên máy.
- **Build trên PC, không cần NAS** (2026-12-27): `luckfox\tools\lume.ps1 build`, dùng Ubuntu trong WSL; nạp: `lume.ps1 deploy -Board root@<IP>`. Đã chạy thử bằng bộ giả lập ARM, chưa nạp vào mạch thật. Mạch phải có sẵn image của máy (màn hình, SPI, UART); image đang ở NAS, xem [luckfox/README.md](luckfox/README.md) mục 2.
- **Build trên NAS** dùng chung container `lume-build-watch` với máy đồng hồ, nhưng ở thư mục riêng `/work/phone-src` và `/work/phone-build`.
- Trong code vẫn còn tên `watch` (`use_watch`, `INSPECT_ERR_NO_WATCH`, lệnh `mio watch`): đó là cảm biến có sản phẩm. Trên màn hình ghi là "Cảm biến điện thoại".
- **Ảnh giao diện:** thư mục `anh-giao-dien/`, chụp từ simulator với dữ liệu mô phỏng.

---

*Từ đây trở xuống là bản bàn giao của máy đồng hồ (WatchButtonInspect).*

Cập nhật: 2026-12-05. Dự án độc lập: firmware ESP32 chỉ cần ESP-IDF 6.1 (mục 3), firmware board IO STM32 cần STM32CubeIDE 1.18 (mục 5). Cả hai build được; test trên PC qua 129/129 (trình tự), 14/14 (file kết quả) và 86/86 (Modbus). Màn hình, cảm ứng và loadcell đã chạy trên board. **Servo EtherCAT thật đã vào OP nhưng chưa chạy trục lần nào**, nên chu trình đo mới chỉ được kiểm trên PC và trong simulator. **Board IO (STM32, Modbus RTU) đã giao tiếp với ESP32 ngày 2026-12-05**; một phần nút, còi và hai van chưa thử (mục 7). Chu trình chạy hiện tại (kẹp bằng hai van, đánh giá lực tại 3 vị trí) ở mục 6 › Chu trình đo.

**Bản Luckfox Lume (T153) + 5-DSI-TOUCH-B:** cùng mã nguồn, phần riêng ở [`luckfox/`](luckfox/README.md) (đấu dây, nạp image, build). Tính đến 2026-12-23 màn hình và cảm ứng đã chạy trên board thật; chưa thử với servo, loadcell và board IO thật.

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
| Loadcell | **Máy điện thoại (T153): Bongshin CBFSC-3kgf, 1,057 mV/V** (nhãn), dây đỏ EXC+, trắng EXC−, xanh lá SIG+, xanh dương SIG−, dây trần shield; sơ đồ `luckfox/so-do-dau-day-loadcell-cbfsc.png`. Phần sau của ô này là máy đồng hồ. Từ 2026-12-03: **K101-5-20**, 20 N (2039,4 gf), 2,0 mV/V ±10 %, quá tải an toàn 150 % (3059 gf), giới hạn 200 %, nguồn cầu khuyến nghị 5–12 V (máy đang cấp 3,3 V). Dây theo sơ đồ của hãng (SiRON): **đỏ EXC+, đen EXC−, xanh lá SIG+, trắng SIG−, vàng shield** (khác loại cũ: ở đây trắng là tín hiệu). Loại cũ: 3 kgf, 0,973 mV/V, 348,25 counts/gf; đỏ EXC+, trắng EXC−, xanh lá SIG+, xanh dương SIG−, dây trần là shield. |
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
| | | | Van kẹp đồng hồ (CLAMP) | máy 1: OUT12; máy 2: không có (`mio clamp none`) |
| | | | Van giữ đồng hồ (FIX) | máy 1: OUT14; máy 2: **OUT12** (`mio fix 12`) |
| | | | Rơ-le phanh trục Z (chỉ máy 2, AX3) | OUT14 |

- **Máy 2 (máy có trục Z, 2026-12-09):** OUT14 là rơ-le phanh motor trục Z, van FIX ở OUT12, không có van CLAMP. Kênh của hai van được lưu trong máy (`mio clamp <0-15|none>`, `mio fix <0-15|none>`); mặc định là OUT12 và OUT14 như máy 1, trừ kênh đã dành cho phanh (`CONFIG_PANEL_BRAKE_OUT` = 14, `CONFIG_PANEL_BRAKE_AXIS` = "AX3" trong menuconfig; đặt -1 cho máy không có phanh). Hai van không được trùng kênh: máy 2 phải gõ `mio clamp none` trước rồi mới `mio fix 12` (đã làm 2026-12-09).
- **Phanh trục Z** (máy 2): nhả (OUT14 bật) khi servo AX3 đang bật, hoặc khi người vận hành giữ nút **Release brake** (trang Manual khi chọn AX3, và trên đầu trang Teaching) lúc servo tắt, để đẩy trục bằng tay khi dạy điểm. Thả tay thì phanh đóng sau 0,3 s; giữ liền quá 60 s thì phanh tự đóng, phải thả ra rồi giữ lại. Nút bị từ chối khi đang dừng khẩn, đang chạy chu trình hoặc ORG, hoặc khi board IO không trả lời. Không ép (Force) phanh được ở IO monitor. Driver không biết phanh này (chân BRK của driver không đấu), nên phanh theo trạng thái servo chậm khoảng 10 ms; trên máy này trục Z không tụt khi nhả phanh lúc servo tắt.

- **STOP là NC hay NO**: máy 1 chưa xác nhận, mặc định NC; máy 2 là **NO** (đo ngày 2026-12-09: nhả thì IN10 hở, nhấn thì đóng; đã đặt `mio stop no`). Đổi ở IO monitor (chạm dòng STOP) hoặc `mio stop no`. Mất kết nối board IO thì luôn coi là STOP.
- **STOP đang tác động** (đang nhấn, hoặc NC mà dây hở) thì không bắt đầu được chu trình, Test hay chạy khô, dù bấm từ nút START ngoài, màn hình hay console (từ 2026-12-09). Lý do: STOP chỉ dừng máy khi chuyển sang trạng thái nhấn, nên một STOP đã tác động sẵn không dừng được gì.
- **Cảm biến đồng hồ:** không có đồng hồ thì không cho chạy chu trình. Tắt được ở IO monitor (chạm dòng WATCH) hoặc `mio watch off`.
- **Thứ tự van do mình chọn:** CLAMP bật → chờ `clamp` ms → FIX bật → chờ `fix` ms → đo. Xong thì FIX tắt trước, CLAMP tắt sau. Chỉnh thời gian bằng `insp machine clamp|fix <ms>` (mặc định 300). Dừng giữa chừng hoặc lỗi thì đồng hồ vẫn bị giữ; nhấn STOP khi máy đang đứng yên để nhả.
- **Mất kết nối** board IO hơn 200 ms thì watchdog của STM32 tắt mọi đầu ra, **kể cả hai van**, và phanh trục Z đóng lại.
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
3. `panel_start()`: mở UART1 tới board IO, rồi chạy task bàn phím, đèn, van.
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
| 2 | CLAMP | Bật van CLAMP (kênh `mio clamp`; máy 1 là OUT12), chờ | `clamp` 300 ms |
| 3 | FIX | Bật van FIX (kênh `mio fix`; máy 1 OUT14, máy 2 OUT12), chờ | `fix` 300 ms |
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
| Một điểm quá lực, hoặc X chạm phím sớm (tối đa 2 mm trước Start) trong chu trình đủ điểm (từ bản `99800ddf`) | Điểm đó NG, X lùi, **chạy tiếp điểm sau** | Như chu trình thường | Không cần |
| Lỗi (lực không hết khi đã lùi, va chạm ngoài vùng phím, lỗi trục, time-out, mất loadcell) | Dừng, Impact về an toàn nếu còn chạy được | Vẫn bị kẹp | RESET |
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
- **File:** bật **Save to USB** thì mỗi sản phẩm ghi một dòng vào `<ngày>_<model>.csv` (ví dụ `2026-12-29_Phone_Frame.csv`) ở thư mục gốc của USB (FAT32):
  `Date,Time,QR,Model,Result,P1,P2,...,Counter,P1 Click Rate %,P2 Click Rate %,...`, trong đó mỗi P là `A-B-click rate-OK/NG`, ví dụ `291.1-121.2-58.4-OK`, và cột Click Rate là số của riêng điểm đó (từ bản `675a9fe-1229e`). Lực âm ghi là 0.0, không có click hoặc không chạm thì ghi `x` (chi tiết: `result_csv.h`). Chỉ ghi chu trình chạy đủ mọi điểm và chạy xong.
  - Mỗi dòng đều mở file, ghi rồi đóng. Không có USB thì máy vẫn chạy, báo W301 và giữ tối đa 500 dòng trong RAM (mất khi tắt nguồn), cắm USB vào là ghi bù.
  - Số điểm đo thay đổi trong ngày thì ghi thêm một dòng tiêu đề mới.
- **Cổng USB:** jumper **H3** trên board chọn cổng USB-A nối thẳng (tháo jumper) hay ba cổng qua hub CH334F (jumper kéo SEL xuống GND). Firmware bật hỗ trợ hub nên cả hai đều dùng được.
- **Đồng hồ:** module **DS3231** trên I2C (P6-4 SDA, P6-6 SCL, 3,3 V, GND), tự nhận khi khởi động. Không có module thì giờ mất khi tắt nguồn (báo W303). Chỉnh giờ ở Settings › Results.
- **Bộ đếm** (Counter, OK, NG) lưu trong machine store key `res_cnt`, cài đặt ở `res_cfg`. Khi kho lưu đầy quá 3/4, bộ đếm chỉ lưu 5 phút một lần cho đến lần khởi động sau.
- **Console `res`:** `res save|needqr on|off`, `res qr <mã>` (giả lập quét), `res test` (ghi thử một dòng), `res eject`, `res reset`, `res clock YYYY-MM-DD HH:MM`.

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
- `mio`: trạng thái board IO (trả lời hay không, version, bộ đếm lỗi hai phía), IO của bàn phím, phanh trục Z, và cả 16 bit vào/ra.
- `mio clamp|fix <0-15|none>`: kênh OUT của van CLAMP / FIX (lưu trong máy; không được trùng kênh phanh, đèn, còi hay van kia).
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
  - Ngoại lệ duy nhất (2026-12-15): task `panel` (board IO, ưu tiên 5, thấp hơn `ecat` 19 và `emac_rx` 20; `CONFIG_PANEL_TASK_CORE`). Ở core 0, mỗi lần vẽ lại trang Home (nút ☰, về Home) làm nó trễ 220–320 ms, quá watchdog 200 ms của board IO, và board tắt hết ngõ ra.
  - Task này không ghi flash, và ưu tiên của nó phải giữ ≤ 6 (`MACHINE_LOCK_CEIL`): nó dùng chung khoá `inspect` với màn hình.
  - Ngắt UART của nó vẫn ở core 0.
  - Lúc `ecat` khởi động bus (bật máy, Scan), SOEM chờ bận các khoảng dưới 1 ms (`osal_usleep`), nên `panel` có thể trễ tới khoảng 160 ms (đo ngày 2026-12-15 lúc khởi động). Khi đó bus chưa ở OP, servo tắt, phanh Z đóng.
  - Lệnh `mio` in khoảng cách dài nhất giữa hai bản tin. Lệnh `cpu` in số lần task LVGL bị kéo ưu tiên lên.
- **Core 0** chạy LVGL, console, trình tự `inspect`, loadcell và mọi logic còn lại của app.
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
