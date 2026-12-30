# Nhánh T153: máy kiểm tra lực nút điện thoại (Phone Button Inspect)

Chương trình của máy đo lực nhấn 4 phím × 3 điểm (12 điểm), chạy trên mạch **Luckfox Lume (Allwinner T153, Linux)**. Tách từ máy đồng hồ. Các nhánh khác của kho này là máy đồng hồ, trên mạch ESP32-P4.

| Phần cứng | Loại |
|---|---|
| Mạch chính | Luckfox Lume, T153 |
| Màn hình | Waveshare 10.1-DSI-TOUCH-B, giao diện 1280×720 |
| Servo | 2 trục EtherCAT Leadshine (X nhấn nút, Y chạy dọc máy), cắm ở `eth1` |
| Loadcell | Bongshin CBFSC-3kgf qua ADS1220, xem [sơ đồ đấu dây](luckfox/so-do-dau-day-loadcell-cbfsc.png) |
| Card IO | STM32, Modbus RTU qua UART3 |

## Mã nguồn

| Thư mục | Nội dung |
|---|---|
| `firmware/components/` | Phần chung: `inspect` (chu trình đo), `hmi` (màn hình), `ecat`, `loadcell`, `panel` (card IO), `result` (lưu kết quả) |
| `luckfox/` | Phần riêng của mạch T153: cổng, màn hình, VNC, thẻ nhớ, USB, công cụ build và nạp |
| `stm32/io_board/` | Firmware card IO |
| `firmware/test/`, `luckfox/test/` | Bài thử trên PC và trên bộ giả lập ARM |
| `anh-giao-dien/`, `anh-huong-dan/` | Ảnh các trang màn hình, ảnh hướng dẫn đấu dây |

## Tải về và build (Windows, có Ubuntu trong WSL)

```powershell
git clone -b T153 https://github.com/tuan161290/WatchButtonInspect.git
git clone --depth 1 -b v9.6.0 https://github.com/lvgl/lvgl.git
cd WatchButtonInspect
luckfox\tools\lume.ps1 build -Lvgl (Resolve-Path ..\lvgl).Path
```

Lần đầu tự tải trình biên dịch vào `/root/lume` trong WSL (khoảng 65 MB). File ra: `D:\esp\build\ehmi_lume_phone\ehmi` (hoặc ổ C nếu không có `D:\esp`).

Bài thử trình tự đo (cần Visual Studio C++): `python firmware/test/run_test.py`

## Cách sửa chung

Tạo nhánh riêng từ `T153`, sửa xong mở Pull Request vào `T153`:

```
git switch -c T153-leader
git push -u origin T153-leader
```

**Đẩy code lên không làm máy thay đổi.** Nạp vào máy là việc riêng (`lume.ps1 deploy`): báo người đang đứng máy trước, hai servo phải tắt, và sao lưu `/opt/ehmi`.

## Tình trạng ngày 2026-12-30

- Máy đang chạy bản nạp ngày 29/12 lúc 19:00 (`d4f9fbae`). Code trong nhánh là bản đó **cộng trang IO hiện đủ chân của card IO, phần này chưa nạp và chưa thử trên máy**.
- Đã chạy trên máy: đo 12 điểm ở AUTO, dạy điểm, ghi CSV và Excel ra USB, xem màn hình từ PC bằng TightVNC.
- Chưa thử: thẻ nhớ thật. Lực chưa được kiểm bằng quả cân chuẩn.
- Lỗi còn mở: ADS1220 thỉnh thoảng đọc lệch bit (nghi dây SCLK, GND hoặc CS). Đồng hồ mất giờ khi tắt máy lâu.

Đọc tiếp: [HANDOVER.md](HANDOVER.md) mục 0 (nhật ký thay đổi, IO, thông số máy) và [luckfox/README.md](luckfox/README.md) (đấu dây, nạp image, build, VNC, lưu kết quả).
