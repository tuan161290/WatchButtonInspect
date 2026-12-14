# Danh sách lỗi cần sửa: máy ép dọc, màn JC1060 7"

Lập ngày 2026-12-13, theo kết quả soát của Fable (HMI và chương trình máy) và các lần thử trên máy.

- [x] = đã sửa trong code và đã nạp vào máy.
- [x] *(chờ nạp)* = đã sửa trong code, test trên PC đã qua, chưa nạp.
- [ ] = chưa làm.

Code nằm ở thư mục `9.Ep doc JC1060P470C`, nhánh `maydoc-jc1060`. Thư mục `9.Ep doc` (bản 4") giữ nguyên làm bản dự phòng.

---

## Bước 1: an toàn (sửa 13/12, nạp 13/12 chiều)

- [x] **1.1 EMG:** trục Z đang bật servo thì giữ servo thêm 300 ms cho phanh đóng rồi mới tắt. Trước đây servo tắt ngay nên Z có thể tụt trước khi phanh ăn. (`ecat_axis.c`)
- [x] **1.2 STOP lúc Z đang bật servo** (khoảng 1,5–2 s sau Servo on): cũng chờ phanh đóng như trên.
- [x] **1.3 Scan / Re-check ở trang EtherCAT, hoặc mạng dừng:** Z chờ phanh đóng rồi mới tắt servo.
- [x] **1.4 Servo on lại ngay sau Servo off:** Z không chạy tiếp lệnh cũ đang dở.
- [x] **1.5 Z trôi khi nhả phanh:** nếu lệnh tắt servo không gửi được thì chương trình tự gửi lại. (`panel.c`)
- [x] **1.6 Khóa trang Manual:**
  - Khi đang chạy Auto: Servo on/off, Jog, Home, All on, All off bị từ chối.
  - Khi đang nhấn EMG: không bật servo và không chạy trục được.
  - Stop luôn bấm được. (`hmi_axis.c`, `hmi_page_manual.c`, `hmi_page_teach.c`)
- [x] **1.7 Khóa Scan / Re-check** khi đang chạy Auto. (`hmi_page_ethercat.c`)
- [x] **1.8 Khóa load cell khi đang chạy Auto:** Tare, Invert, hiệu chuẩn. (`hmi_page_loadcell.c`)
- [x] **1.9 Lỗi đọc cảm ứng:** coi như nhả tay, không làm ESP khởi động lại nữa. (`hmi.c`)
- [ ] **1.10 Thử EMG trên máy** khi Z đang bật servo ở Ready, rồi đọc log xem phanh có đóng trước khi servo tắt và Z có tụt không. *Cần anh làm, nhắn "bắt log" trước khi nhấn EMG.*
- [ ] **1.11 Thử khóa trang Manual:** đang chạy Auto, bấm Servo off hoặc Jog thì màn hình phải báo "Not while a run is in progress" và trục không nhúc nhích.

## Bước 2: sửa trong code, không đổi cách máy chạy (đợt 1 nạp 13/12 khoảng 15h; đợt 2 gồm 2.14, 2.15 nạp 13/12 khoảng 15h45, rồi gỡ ra theo yêu cầu của anh)

- [x] **2.1 Màn hình tự tối hoặc tắt:**
  - Không tối, không tắt khi máy đang chạy.
  - Khi chỉ tối (vẫn đọc được), chạm vẫn ăn nút. Hiện tại lần chạm đầu bị "nuốt", kể cả nút Stop.
- [x] **2.2 Bàn phím số:** số gõ đầu tiên phải thay số cũ. Hiện tại đang là 3000, gõ 500 thì thành 3000500.
- [x] **2.3 Reset ở trang Alarms:** cũng phải xóa lỗi trình tự (M1xx), giống Reset ở trang Home.
- [x] **2.4 Reset ở trang Home:** báo đúng lý do khi bị từ chối (EMG còn nhấn, đang chạy). Hiện tại lúc nào cũng báo "Reset".
- [x] **2.5 Mất liên lạc board IO rất ngắn:** trước đây phanh nhấp nhả mà không chốt lỗi. Giờ mất liên lạc là dừng khẩn ngay, chu kỳ đang chạy báo lỗi, phải bấm Reset.
- [ ] **2.5b** Báo lỗi khi liên lạc với board IO rớt lẻ tẻ mà chưa tới mức mất hẳn. *Board IO ghi đã có 23 lần watchdog, phần lớn là do ESP khởi động lại.*
- [ ] **2.6 Màn hình vẽ lại liên tục** (trang Manual 20 lần/giây dù không có gì đổi). Sửa để chỉ vẽ khi có thay đổi. Có thể hết luôn cảnh báo PPA timeout và nút Jog nhạy hơn.
- [ ] **2.7 Giới hạn lực tối đa:** không cho đặt quá sức chịu của load cell (khoảng 2039 gf; hiện tại cho đặt tới 5000 gf).
- [ ] **2.8 Tare:** chờ tare xong mới bắt đầu ép.
- [ ] **2.9 Lưu recipe / điểm Teaching:** báo đúng khi chưa ghi được vào bộ nhớ. Hiện tại có lúc báo đã lưu mà thật ra chưa.
- [ ] **2.10 Lúc đang lưu, EMG phản ứng trễ khoảng 10–15 ms:** sửa để không bị trễ.
- [ ] **2.11 Watchdog board IO (200 ms) dài hơn watchdog driver (khoảng 100 ms):** khi ESP treo, phanh đóng chậm hơn lúc driver nhả. Cần rút ngắn, phải thử để tránh báo lỗi vặt.
- [ ] **2.12 Cảm ứng không chạy lúc bật nguồn:** hiện cảnh báo trên màn hình thay vì chỉ ghi log.
- [x] **2.13 Lệnh console `mio`:** sửa câu "released while its servo is on or the brake button is held", vì nút nhả phanh tay đã bị khóa.
- [ ] **2.14 Chỉ mở phanh Z khi driver thật sự có dòng (gấp, an toàn).** **ĐÃ GỠ 13/12 theo yêu cầu của anh.** Sau khi nạp, 11/11 lần Servo on Z đều đọc dòng 0% nên phanh không nhả và báo M203. Chưa rõ driver không cấp dòng thật hay 0x6077 không đáng tin (X, A đang bật servo chỉ đọc 2,6% và 7,8%; 0x5013 "Motor Not Work Code" của Z = 20, của X = 0). Code đã gỡ còn lưu ở scratchpad: panel.c.test_214, panel.h.with_214.
  - Từ 1,3 s sau khi driver báo Operation enabled, chương trình đọc dòng 0x6077 qua SDO (đọc kiểu không chờ, vòng lặp panel không bị treo). Phanh chỉ mở khi dòng từ 20% trở lên (bình thường 50%), sớm nhất ở 1,5 s như cũ.
  - Dòng còn thấp thì đọc lại sau mỗi 0,1 s. Đến 1,7 s vẫn thấp, hoặc không đọc được: phanh giữ đóng, tắt servo, báo lỗi mới **M203 "Servo on without motor current"**. Lỗi tự xóa ở lần Servo on sau.
  - Log ghi thêm statusword lúc bật servo và dòng lúc mở phanh. Lệnh `mio` in dòng đo được ở lần bật servo gần nhất.
- [ ] **2.15 (ĐÃ GỠ 13/12 cùng 2.14) Log "servo on" giả ngay sau Servo off:** chương trình chỉ coi là servo bật khi nó đang ra lệnh bật (controlword có Enable operation). Trước đây 300 ms sau Servo off, driver còn báo Operation enabled thêm vài ms nên log ghi sai và có thể xóa M202 sớm.

## Bước 3: đổi cách máy chạy, anh quyết trước

- [ ] **3.1 Nút Start trên màn hình** chạm 1 lần là chạy, bỏ qua START 2 tay. Bỏ nút, hay bắt giữ 1 giây?
- [ ] **3.2 Luật chấm Click: có thể báo PASS sai.** Khi hành trình kết thúc lúc lực đang rơi giữa chừng, máy vẫn tính tỉ lệ và cho OK. Đề xuất: chỉ OK khi lực đã rơi xong. *Nên hỏi lại khách về luật chấm.*
- [ ] **3.3 Mật khẩu kỹ thuật** cho Teaching, Servo, Load cell và Settings.
- [ ] **3.4 Bypass sensor:**
  - hỏi xác nhận khi bật;
  - hiện chữ cảnh báo màu vàng trên thanh tiêu đề;
  - tự tắt khi bật nguồn.
- [ ] **3.5 Go to / To Start ở Teaching:** hỏi xác nhận, có ghi vị trí sẽ chạy tới, và đặt xa nút Teach.
- [ ] **3.6 Giới hạn lực khi jog Z bằng tay:** lỡ chạm đồng hồ thì dừng lại.
- [ ] **3.7 Cảm biến Watch:** kiểm tra lại trước mỗi lần ép, không chỉ lúc bấm START.
- [ ] **3.8 Trang Servo:**
  - đánh dấu giá trị đã sửa mà chưa ghi;
  - hỏi trước khi rời trang;
  - Write phải xác nhận, có ghi giá trị cũ và mới.

## Bước 4: giao diện

- [ ] **4.1 Báo lỗi:** thêm dải đỏ to ngay dưới thanh tiêu đề, chạm vào thì mở trang Alarms. Hiện tại chỉ có chấm đỏ nhỏ ở góc.
- [ ] **4.2 Nút nhỏ hơn 60 px thì làm to lên:** Test, Set Start (38 px), Timers, ...
- [ ] **4.3 Chữ bị cắt ở trang Teaching:** tiêu đề, tên điểm, dòng thông báo.
- [ ] **4.4 Tên trục:** thống nhất một tên (Z hay Impact), không lúc Y lúc Impact. Có đơn vị (rev / mm) trên thanh tiêu đề và trên nút bước jog.
- [ ] **4.5 Lặt vặt:**
  - Hộp chỉ để thông báo thì chỉ có nút OK.
  - Chữ "IN10" đang viết cố định trong câu.
  - Jog bị từ chối ở Teaching thì phải có thông báo.

## Bước 5: phần cứng, anh kiểm tra trên máy

- [ ] **5.1 Nút EMG có cắt nguồn driver không?** Nếu có, phần giữ servo chờ phanh ở mục 1.1 không có tác dụng: Z sẽ tụt một chút cho tới khi phanh ăn.
- [ ] **5.2 Chân phanh OUT14 (PA15 của STM32, chân JTAG):** đo xem có nháy mức cao khi board IO khởi động không. Nếu có, phanh có thể mở thoáng khi servo đang tắt.
- [ ] **5.3 Nút STOP:** đổi sang tiếp điểm NC, để đứt dây thì máy coi như đang nhấn STOP.
- [ ] **5.4 Che chắn vùng ép:** tấm chắn, hoặc cảm biến rèm.
- [ ] **5.5 Cách 2: driver Z tự điều khiển phanh.** Relay phanh nối vào ngõ ra SO của driver, đặt chức năng phanh trong Motion Studio. Đây là cách sửa tận gốc cú giật khi nhả phanh.
- [ ] **5.6 Hỏi Leadshine** về trình tự đúng giữa bật servo và nhả phanh trên trục đứng (CL3B-EC507).

## Đang theo dõi

- [ ] **Z giật khi nhả phanh: CHƯA RÕ NGUYÊN NHÂN.** Đã bị 3 lần ngày 13/12, lần nào M202 cũng chặn kịp.
  - **Xem lại 13/12 tối:** Z không có xi lanh, nên nếu không có lực thì Z chỉ tụt xuống. Z lại nhảy **lên** (ra xa nút), tức là động cơ đẩy, nghĩa là driver có dòng. Kết luận "dòng bằng 0" bên dưới vì vậy **không đúng**: số đọc 0x6077 không đáng tin. Lần tới bắt log thêm 0x6062 (vị trí driver đang nhắm tới) và 0x60F4 (độ lệch).
  - **Đổi thời gian 13/12 tối, theo yêu cầu của anh:** phanh nhả 0,5 s sau khi driver báo bật (trước là 1,5 s). Z được theo dõi 0,5 s, rồi mới Origin ở 1,0 s (trước là 2,0 s). Hai hằng số: `PANEL_BRAKE_SERVO_MS` 500, `ECAT_BRAKE_ON_MS` 1000. Đã build, chờ nạp.
  - **ORG ở màn Home chờ 3 s, 13/12 tối, theo yêu cầu của anh:** ở màn Manual, làm All on → chờ khoảng 3 s → All ORG thì không lỗi. Vì vậy khi chính nút ORG bật servo, máy chờ đủ 3 s kể từ lúc bật rồi mới về gốc. Nếu servo đã bật sẵn thì về gốc ngay. Sửa trong `inspect_seq.c` (`HOME_SERVO_MS` 3000), có thêm test. Test PC 204/204, build sạch, chờ nạp.
  - Lần 1, sáng: Z dịch 800 đơn vị. Lần 2, chiều, sau Reset rồi ORG: khoảng 1223 đơn vị. Lần 3 bắt được log khi thử Servo off/on 20 lần: −293 đơn vị sau 29 ms, tổng khoảng 1238 đơn vị (0,5 mm). Cả 3 lần Z đều dịch về phía âm (ra xa nút).
  - **Log lần 3 (đọc dòng driver 0x6077 qua SDO):**
    - Lần bật bình thường: driver chạy 100% dòng khoảng 0,4 s **rồi mới** báo "Operation enabled", sau đó giữ 50%.
    - Lần lỗi: driver báo "Operation enabled" nhưng **dòng bằng 0 suốt 1,5 s**. Chương trình tin báo đó nên mở phanh, động cơ không có dòng giữ, Z trôi. Khoảng 2 s sau driver mới có dòng.
    - Ngay trước lần lỗi, servo vừa bật chưa tới 0,1 s thì tắt. Lỗi buổi chiều thì xảy ra sau Reset lỗi 0x821B. Có thể driver lỗi trình tự sau những lần chuyển bất thường như vậy (chưa chắc).
  - Phán đoán cũ "vòng kín tích lực khi phanh đóng" và "xi lanh đẩy Z lên": **sai**, bỏ.
  - Thông số đọc ngày 13/12, 3 driver giống hệt nhau (trừ dòng đỉnh 0x2000: X 3 A, A 2 A, Z 3 A):
    - 0x201A: dòng lúc bật servo 100%, dòng chờ 50%. 0x201B: khóa trục khi bật 200.
    - 0x2024: chế độ chạy = 2. 0x2025: chuyển hở/kín theo tốc độ = 18 / 12 / 5 / 250 / 50.
    - 0x2092: hệ số vòng vị trí 25. 0x6065 / 0x6066: cửa sổ sai lệch 10000, thời gian 100.
  - Không có tài liệu CL3B-EC trên mạng. Nên hỏi Leadshine vì sao driver báo Operation enabled khi chưa có dòng (mục 5.6).
- [ ] **Z báo lỗi driver 0x8306 khi ORG:** lỗi xảy ra lúc Z về gốc, gần sát điểm gốc; ORG lần hai thì xong. Hôm nay đã 2 lần, lần trước là lúc Servo off. Cần tra nghĩa mã 0x8306 trong tài liệu CL3B-EC (có thể là quá tải hoặc kẹt rotor). Ngày 9/12 cũng có 0x8306 khi phanh chưa nhả mà động cơ cố chạy, nên có thể là quá tải hoặc kẹt rotor (theo Motion Studio: Err100 hoặc Err102).
- Ghi chú bắt log: đọc mô-men qua SDO (khoảng 8 lần mỗi giây) làm EtherCAT trễ chu kỳ 18 lần trong 4 phút. Không lỗi WKC, không lỗi driver, nhưng lần sau nên đọc thưa hơn.
- [ ] **Động cơ kêu "tách" khi chuyển Teaching ↔ Manual:** không còn kêu sau lần nạp chiều 13/12. Log không thấy lệnh nào gửi tới trục. Chưa rõ vì sao, nếu kêu lại thì báo em bắt log.

## Việc chung

- [ ] Commit code lên nhánh `maydoc-jc1060`. *Hỏi anh trước.*
- [ ] Cập nhật `HANDOVER.md`: màn JC1060, cổng COM15, phanh Z, các mục đã sửa ở trên.
