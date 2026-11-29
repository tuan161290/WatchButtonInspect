# File ESI (EtherCAT Slave Information)

| File | Thiết bị | Nguồn |
|---|---|---|
| `Leadshine/CL3B-EC_V1.08 XML.xml` | Driver step vòng kín Leadshine CL3B-EC: **CL3B-EC507**, CL3B-EC808AC, CL3B-EC503 | Leadshine. Chép từ `EthercatHMI/vendor/ESI/Leadshine/` ngày 2026-11-29, giữ nguyên từng byte (CRLF). |

Đây là file của hãng: **không sửa**. Muốn cập nhật thì thay bằng bản mới của Leadshine.

## Danh mục thiết bị của firmware

Firmware chỉ nhận một slave khi cặp vendor/product của nó có trong `firmware/components/ecat/ecat_catalog_gen.c`. File đó do `firmware/tools/esi2catalog.py` sinh ra.

Bản đang dùng được sinh bên EthercatHMI từ bốn file ESI: CL3B-EC, L3N, L5N và R1EC. Vì vậy servo L5N/L3N và remote IO R1EC vẫn được nhận, dù repo này chỉ chứa file ESI của CL3B-EC.

**Cẩn thận khi sinh lại.** Nếu chạy lại chỉ với thư mục này, danh mục sẽ chỉ còn dòng CL3B-EC:

```powershell
cd firmware
python tools/esi2catalog.py ../vendor/ESI/Leadshine -o components/ecat/ecat_catalog_gen.c
```

Muốn giữ các thiết bị kia thì chép file ESI của chúng vào đây trước khi sinh lại.
