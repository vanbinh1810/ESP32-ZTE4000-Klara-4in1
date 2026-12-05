# ESP32 All-in-1 (4-trong-1): Điều Khiển Sạc ZTE ZXD4000 + JK BMS BLE + Mở Tốc Klara LingBo (.foc) + VinFast Pack B/LFP + Makita 18V

**🛵 Bình Ebike Huế : 0869924488**

Bộ firmware hợp nhất **2 phần mềm vào chung 1 bo màn hình cảm ứng `ESP32-2432S028R` (CYD 2.8" 320×240)**, hỗ trợ đầy đủ cả **2 biến thể phần cứng màn hình**:
- **`cyd_ili9341`** — Mạch CYD 2.8" loại **1 cổng Micro-USB** (driver `ILI9341_2`)
- **`cyd_st7789`** — Mạch CYD 2.8" loại **2 cổng Micro-USB + USB Type-C** (driver `ST7789`)

---

## 1. Tổng hợp 4 Chế độ tích hợp trên 1 mạch ESP32

### ⚡ Chế độ 1: Sạc Thông Minh ZTE ZXD4000 + Giám Sát Pin JK BMS (BLE / Web LAN / 4G MQTT)
- Điều khiển nguồn sạc **ZTE ZXD4000 (42–58.5V, 5–75A)** qua **CAN Bus (`500K / 125K / 250K`)**, tự động phục hồi `BUS_OFF`, hỗ trợ lưu mức V/A mặc định Offline an toàn vào EEPROM (`0x12780022`).
- Giám sát không dây **JK BMS qua Bluetooth BLE** (tự nhận diện chuẩn khung `JK02_24S` & `JK02_32S`, hiển thị tới **32 cell**, lưu tới **8 bộ pin**, hiển thị **Danh sách chọn Pin JK trực tiếp trên màn hình cảm ứng 2.8"** sắp xếp theo vạch sóng dBm mạnh nhất, có nút **Nhường BLE cho App ĐT**).
- **Bảo vệ an toàn đa tầng luôn bật:** Quá áp từng cell JK BMS (`cellLimit`), quá nhiệt ZXD4000 (`>= 75°C`), quá nhiệt MOS/Pin BMS, BMS đóng MOS sạc, mất CAN `> 15s` khi đang sạc, giới hạn giờ tối đa, ngắt khi không cắm tải, **Khởi động mềm (`+5A/s`)**, **Giảm dòng theo nhiệt độ (Thermal Derating)** và **Dừng sạc theo mức `SOC %` mục tiêu (`50%–100%`)**.
- Điều tốc **Quạt làm mát PWM 25 kHz** trên `GPIO 26` (Tự động theo nhiệt ZXD4000/BMS hoặc chỉnh tay `0–100%`).
- Tích hợp **Web UI nội bộ** (`http://192.168.4.1` hoặc Wi-Fi nhà `http://zxd4000.local`), **Điều khiển từ xa qua 4G MQTT** bảo mật chữ ký số **`HMAC-SHA256` + `seq`**, và **cập nhật OTA** trực tuyến / nạp file `.bin` qua trình duyệt.
- Tích hợp nút **`MENU`** ngay góc dưới phải màn hình cảm ứng 2.8" (có khóa xác nhận 2 chạm nếu đang sạc để tránh chạm nhầm, tự gửi lệnh tắt công suất ZXD4000 an toàn trước khi chuyển chế độ) và thanh chuyển nhanh sang LingBo / VinFast / Makita ngay trong Web LAN & 4G.

### 🚀 Chế độ 2: Mở Tốc & Tinh Chỉnh IC LingBo FOC (UART 9600 / 19200 bps)
- Tích hợp sẵn **19 file `.foc`** trong bộ nhớ Flash (`klara s ban chuan.foc`, `klara A1.foc`, `A1motoczin.foc`, `a1 zin moded ver1.foc`, `pegaS zin moded.foc`, `pega S 72182.foc`, `Yadea buy e.foc`, `newtechQS2000.foc`...).
- Hỗ trợ cả **v121 CRC16** (mã hóa theo `seed`) và **Gen2 Sum8**.
- Đọc/Ghi chuẩn 3 khối dữ liệu `.foc` (`0x10/0x14/0x18` & `0x20/0x24/0x28`), ghi thử RAM hoặc lưu Flash vĩnh viễn (`0x80` kèm hộp thoại xác nhận).
- Tinh chỉnh trực tiếp **10 thông số** trên màn hình cảm ứng: `Dòng tổng`, `Dòng pha`, `Max RPM`, `Cặp cực (PP)`, `Tốc độ Cao/Trung/Thấp %`, `Phanh EBS`, `Thấp áp UV`, `Hồi áp mềm Soft-UV` (ràng buộc an toàn `Soft-UV >= UV + 1.0V`).
- Đọc thông số Live (`0x42`): Điện áp, Dòng, RPM (`60000 / TSNS`), Nhiệt độ và mã lỗi IC.

### 🔋 Chế độ 3: Chẩn Đoán & Live BMS Pin VinFast Pack B / LFP (CAN 500K / 250K UDS)
- Hỗ trợ **4 profile UDS/ISO-TP**: `PackB 6F1` (`0x6F1 -> 0x6E2`), `LFP 006` (`0x006 -> 0x002` Extended Addressing), `OBD 7E0` (`0x7E0 -> 0x7E8`), `All 7DF` (`0x7DF -> 0x7E8`).
- Đọc lỗi DTC (`0x19 0x02 0xFF` tự fallback `0x08`), Xóa lỗi DTC (`0x14 0xFF 0xFF 0xFF` tự fallback `0x14 0xFF 0xFF`), Reset BMS (`0x11 0x01`), Đọc DID (`VIN 0xF190`, `Serial 0xF18C`, `HW 0xF191`, `SW 0xF189`).
- Tab **Live BMS**: Giải mã thời gian thực `SOC %`, `Pack V/I`, trạng thái Sạc/Xả, điện áp từng cell (`0x310..0x31B`) & độ lệch `mV`, kèm CAN Sniffer.

### 🔧 Chế độ 4: Pin Makita 18V LXT (One-Wire OBI Standard & F0513)
- Giao tiếp chuẩn **Open-Drain** + `portMUX` từng bit (tắt hoàn toàn Wi-Fi/BLE ở chế độ công cụ nên xung micro-giây chính xác tuyệt đối, không bị nhiễu sóng hay Watchdog Reset).
- Tự nhận diện mạch **Standard** (`0xDC 0x0C`) và **F0513** (`0x99 / 0x31`), đọc Model, Dung lượng (`Ah`), Chu kỳ sạc (`Cycles`), Trạng thái khóa (`LOCKED / UNLOCKED`), `Pack V`, `C1..C5`, độ lệch `mV`, `T_Cell`, `T_MOS`.
- Hỗ trợ **Reset Lỗi** (`0x33 + 0xD9 0x96 0xA5` -> `0x33 + 0xDA 0x04`) và **Test LED** (`0xDA 0x31 / 0x34`).

---

## 2. Kiến trúc Tối ưu Phần cứng & Bộ nhớ

1. **Dùng chung 1 mạch CAN `SN65HVD230` không cần hàn lại dây (Đảo chân `CN1` bằng phần mềm):**
   - Trong bản gốc, phần mềm Sạc ZTE dùng `GPIO 22 = CTX, GPIO 27 = CRX`, còn phần mềm Klara dùng `GPIO 27 = CTX, GPIO 22 = CRX`.
   - Bản tích hợp bổ sung nút **đảo chân `22 ↔ 27` lưu trong Flash NVS** ngay trên màn hình cảm ứng (ở cả **Sạc ZTE**, **Pin VinFast** và **LingBo UART**) cũng như trong Web LAN:
     - Nếu bạn hàn cố định `SN65HVD230` theo chuẩn ZTE (`IO22 -> CTX`, `IO27 -> CRX`): khi sang chế độ **Pin VinFast**, chỉ cần chạm nút **`TX27/RX22` → `TX22/RX27`** 1 lần (mạch tự nhớ vĩnh viễn trong NVS) là dùng chung luôn giắc CAN đó!
2. **Giao diện tương phản cao nút bấm lớn & Cảm ứng `CydTouch` tự nhận trục:**
   - Toàn bộ 4 chế độ được thiết kế đồng nhất trên `TFT_eSPI` (bảng màu OLED Slate độ tương phản cao, chữ Font 2 & Font 4 sắc nét, nút bấm cao `34–96px`, chia trang rõ ràng thay cho thanh trượt nhỏ khó chạm).
   - Driver cảm ứng **`CydTouch` (XPT2046 12-bit lọc trung vị 3 mẫu)** tự động nhận trục `swapXY`, tự kế thừa cấu hình cân cảm ứng đã lưu trên mạch, chống nhảy đúp khi chuyển màn hình và hỗ trợ **nhấn giữ tăng/giảm nhanh** thông số (`-0.5V/+0.5V`, `-1A/+1A`, tinh chỉnh LingBo). Giữ nút cứng `BOOT (IO0)` 3 giây bất cứ lúc nào để cân chỉnh lại cảm ứng 3 điểm.
3. **Cô lập hoàn toàn bộ nhớ RAM & Phân vùng OTA (`min_spiffs.csv`):**
   - Khi chạy **Chế độ Sạc ZTE**, giữ nguyên **> 100 KB Heap trống** cho đồng thời **Wi-Fi + WebServer + MQTT + Bluetooth BLE JK BMS + TLS HTTPS OTA**.
   - Khi chạy **Menu 4-in-1 / LingBo / VinFast / Makita**, Wi-Fi và BLE tắt hoàn toàn giúp chuyển qua lại giữa các công cụ tức thì (`< 10ms`) và xung 1-Wire Makita chính xác tới từng micro-giây; chân quạt `GPIO 26` tự động khóa ở mức `LOW` an toàn.
4. **Tùy chọn chế độ khi cấp nguồn (`KD:MENU` ↔ `KD:SAC ZTE`):**
   - Trên góc trên Menu chính (hoặc trang Cài đặt 2/2 của Sạc ZTE / Web LAN), bấm **`KD:MENU`** (mặc định: bật điện hiện Menu 4-in-1) hoặc **`KD:SAC ZTE`** (bật điện vào thẳng bộ điều khiển Sạc ZTE + kết nối 4G tự động).
   - Kể cả khi đang bật `KD:SAC ZTE`, bấm nút **`MENU`** trên màn hình Sạc (hoặc bấm nhả nhanh nút cứng `BOOT (GPIO 0)` khi vừa cấp điện) vẫn về ngay Menu 4-in-1.

---

## 3. Sơ đồ đấu nối cổng `CN1` (`GPIO 22` & `GPIO 27`) và `GPIO 26`

> ⚠️ **Cảnh báo an toàn:** Chân GPIO của ESP32 chỉ chịu mức áp logic **3.3V**. Tuyệt đối không đưa trực tiếp 18V / 48V–72V hoặc TX 5V vào ESP32!

| Chế độ | Chân `GPIO 22` (CN1) | Chân `GPIO 27` (CN1) | Chân phụ / Mạch giao tiếp |
| :--- | :--- | :--- | :--- |
| **1. Sạc ZTE ZXD4000** | Mặc định: `CTX` *(đảo được sang `CRX`)* | Mặc định: `CRX` *(đảo được sang `CTX`)* | Module **SN65HVD230** (`3.3V`, `GND`) + Quạt PWM `25 kHz` tại **`GPIO 26`** |
| **2. Mở tốc IC LingBo** | Mặc định: `RX2` <- TX(S1) *(đảo được)* | Mặc định: `TX2` -> RX(S1) *(đảo được)* | Mạch chuyển mức logic **3.3V ↔ 5V** + chung `GND` |
| **3. Pin VinFast CAN** | Mặc định: `CRX` *(bấm `TX22/RX27` nếu chung mạch ZTE)* | Mặc định: `CTX` *(bấm `TX22/RX27` nếu chung mạch ZTE)* | Module **SN65HVD230** (`3.3V`, `GND`, trở đầu cuối `120Ω` nếu cần) |
| **4. Pin Makita 18V** | `ENABLE` -> Chân 6 Pin | `DATA` <-> Chân 2 Pin | **Bắt buộc điện trở kéo lên `4.7kΩ` nối giữa `GPIO 27` và `3.3V`** + chung `GND` |

---

## 4. Thông tin đăng nhập mặc định (Chế độ Sạc ZTE)

- **Wi-Fi phát dự phòng (AP):** `ZXD4000_Charger` — Mật khẩu: `Binh2026`
- **Trang quản trị Web LAN (`http://192.168.4.1` hoặc `http://zxd4000.local`):** Tài khoản `admin` / Mật khẩu `Binh2026`
- **Khóa ký lệnh điều khiển 4G (`web/remote.html`):** Mặc định `Binh2026` (chạm vào thanh trên cùng màn hình 2.8" để xem nhanh **4G Key** và **Mã ký** bất cứ lúc nào).

---

## 5. Cách Nạp Firmware & Biên dịch

### Cách 1: Nạp nhanh 1 file gộp duy nhất tại địa chỉ `0x0`
Thư mục `release_bins/` và `web/firmware/` đã biên dịch sẵn 2 file gộp `0x0`:
- **Mạch CYD 1 cổng Micro-USB (`ILI9341`):**
  `release_bins/ESP32_4in1_ZTE_Klara_cyd_ili9341_merged_0x0.bin`
- **Mạch CYD 2 cổng Micro-USB + Type-C (`ST7789`):**
  `release_bins/ESP32_4in1_ZTE_Klara_cyd_st7789_merged_0x0.bin`

Nạp bằng `esptool.py`:
```bash
# Bản 1 cổng USB (ILI9341)
esptool.py --chip esp32 --baud 921600 write_flash 0x0 release_bins/ESP32_4in1_ZTE_Klara_cyd_ili9341_merged_0x0.bin

# Bản 2 cổng USB (ST7789)
esptool.py --chip esp32 --baud 921600 write_flash 0x0 release_bins/ESP32_4in1_ZTE_Klara_cyd_st7789_merged_0x0.bin
```

### Cách 2: Nạp qua trình duyệt Chrome / Edge (`ESP Web Tools`) hoặc Cập nhật OTA từ bản ZTE cũ
- Mở trang `web/index.html` qua HTTP server cục bộ (hoặc GitHub Pages) bằng Chrome/Edge để nạp 1 chạm qua cáp USB.
- **Đặc biệt:** Vì firmware 4-in-1 sử dụng đúng bảng phân vùng `min_spiffs.csv` như bản Sạc ZTE v3.0, các mạch đang chạy Sạc ZTE v3.0 có thể vào thẳng trang Web LAN (`http://192.168.4.1` -> mục **Nạp `.bin`**) và chọn file `web/firmware/ili9341/firmware.bin` (hoặc `st7789/firmware.bin`) để nâng cấp không dây lên bản **4-in-1** mà không cần cắm cáp USB!

### Cách 3: Tự biên dịch lại trên máy tính
- Trên Windows (kể cả khi đặt trong thư mục có dấu Tiếng Việt như `HỌC LỆNH`), chạy trực tiếp:
  ```bat
  BUILD_NHANH_WINDOWS.bat
  ```
- Hoặc dùng lệnh PlatformIO (trong thư mục đường dẫn không dấu):
  ```bash
  pio run -e cyd_ili9341
  pio run -e cyd_st7789
  ```
- Chạy kiểm thử tự động toàn bộ giao thức 4-in-1:
  ```bash
  python tools/selftest_4in1.py
  ```
