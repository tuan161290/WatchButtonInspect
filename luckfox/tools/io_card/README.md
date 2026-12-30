# Nạp card IO (STM32F100) từ mạch T153, không cần ST-LINK

**Trạng thái 2026-12-27:** công cụ đã build và khởi động được trong bộ giả lập ARM; **chưa thử trên mạch thật**.

RX/TX không đủ để nạp: chip chỉ nhận nạp qua UART khi BOOT0 (chân 44) ở mức 3,3 V lúc reset, mà card không đưa chân này ra ngoài. Vì vậy dùng lại 3 dây của UART3, nhưng cắm sang đầu SWD và cho T153 giả làm ST-LINK (OpenOCD, driver `linuxgpiod`).

| T153, header 40 chân | Bình thường, đầu BOOTLOADER | Khi nạp, đầu SWD |
|---|---|---|
| 15 (PD14) | RX | SWCLK |
| 13 (PD15) | TX | SWDIO |
| GND | GND | GND |

Tắt nguồn cả hai mạch khi đổi dây. Không cắm dây nào vào 3V3 hoặc 5V.

Bộ công cụ đầy đủ (OpenOCD 0.12 bản tĩnh, script, firmware) nằm ở `D:\esp\build\io_card_tool`. Chép lên mạch, ví dụ `/tmp/io`, rồi chạy lần lượt:

```sh
./io-flash.sh probe                     # chỉ nhận dạng chip
./io-flash.sh backup /tmp/io/cu.bin     # sao lưu 64 KB
./io-flash.sh write WatchButtonIO.bin   # xóa, nạp, kiểm lại, chạy
```

Trong lúc chạy, HMI dừng và UART3 được nhả ra; xong thì cả hai được bật lại. Nạp xong cắm 3 dây về đầu BOOTLOADER.
