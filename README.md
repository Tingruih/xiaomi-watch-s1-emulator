# Xiaomi Watch S1 Emulator

以 Renode 模擬 Xiaomi Watch S1 主晶片（STM32U5A9）與板外周邊，並透過瀏覽器提供即時觸控、實體按鍵、充電／電量調整、通知推送、韌體日誌與 Renode Monitor 指令執行介面

![開機到簡單操作（2 倍速）](resource/bootup.gif)

## Requirements

- [Renode](https://renode.io/)
- Python 3.10+
- `pyfatfs`

## Setup

```bash
./download.sh
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
python3 emulator.py
```

## Project Structure

```text
watch-s1-emulator/
├── emulator.py      # 主程式：映像初始化、Renode 控制與本機 Web Server
├── hooks.py         # Renode IronPython hook：韌體日誌與事件擷取
├── firmware/        # 原廠 1.4.174 OTA 檔案
├── platform/        # Renode 平台描述（.repl / .resc）
├── peripherals/     # STM32U5 與板外周邊 C# 模型
├── web/             # 網頁前端介面
├── resource/        # README 使用的展示素材（bootup.gif）
└── requirements.txt
└── download.sh      # 下載 Xiaomi Watch S1 firmware
```

## 已模擬功能

| 項目 | 模擬內容 | 簡化與限制 |
| --- | --- | --- |
| 主控與開機 | STM32U5A9（Cortex-M33）、原廠 Bootloader、OTA 解包驗簽、FreeRTOS、RTC、IWDG、STOP2 喚醒 | 非 cycle-accurate；UID、OPTR（RDP／WRP／TZEN）與 flash 脈衝／斷電規則為假設值 |
| 記憶體與儲存 | 4 MB Flash、SRAM／BKPSRAM、32 MB PSRAM（HSPI1）、1 GiB FAT32 eMMC（SDMMC1） | eMMC 讀寫立即完成；僅含原廠 OTA 資源，無個人設定與健康資料 |
| 顯示與繪圖 | 466×466 AMOLED（LTDC／DSI、60 Hz TE、熄屏／AOD）、GPU2D、DMA2D | 繪圖與刷新立即完成；未模擬亮度／HBM、AOD 降色與完整反鋸齒／shader |
| 觸控與按鍵 | Parade 觸控（點擊、滑動、雙擊喚醒）、K1／K2 實體按鍵 | 單指座標注入；未模擬壓力、硬體手勢門檻與觸控韌體更新 |
| 電源與充電 | CW2218 電量計、DA9168 充電 IC、SY65153 無線充電（插拔、階段切換、熄屏喚醒） | 電量須手動調整（充電不自動升電）；未模擬低電斷電、故障事件與充電座私有封包 |
| BES2500Y 對端 | SPI1 COMM（開機同步、校時、通知推送、震動紀錄、TCP DC）、Bootloader UART 燒錄 | 僅模擬對端協定，未執行 BES 韌體；sys info 為佔位值，跳過 BLE 加密層 |
| Wi-Fi | BCM43013（SDIO）韌體下載與 AP 掃描 | 僅回傳固定測試 AP（`Renode Test AP`）；無連線、DHCP 與網路流量 |
| GNSS | BCM57752（SPI2）原廠 patch 載入與 NMEA 定位訊號 | 僅輸出固定合成座標；無真實衛星訊號與 A-GPS |
| 網頁控制介面 | 即時畫面／截圖、暫停、實時限速、開機顯示設定、日誌篩選、Monitor 指令列 | 模擬速度視主機效能（約實機 0.2×） |

## 未模擬功能

| 項目 | 現況 |
| --- | --- |
| 健康與運動感測 | 心率／血氧（PPG）、加速度計／陀螺儀、氣壓計、地磁、溫度、ECG（僅可經 BES DC 手動注入） |
| 環境光感測 | ALS308 僅回報晶片 ID 通過開機檢查，無動態照度與自動亮度 |
| NFC | PN548 僅提供開機最低限度 NCI 回應，無讀卡、門禁卡模擬與 eSE |
| 真實無線連線 | 無真實 BLE 配對（無法連手機 App）、Wi-Fi 連網與真實衛星定位 |
| 音訊與實體震動 | 無喇叭、麥克風與音訊串流；震動僅記錄事件與網頁搖晃回饋，無實體馬達波形 |
| 底層硬體細節 | TrustZone（SAU／GTZC）、精確周邊時序、未映射位址 BusFault、USB OTG |

