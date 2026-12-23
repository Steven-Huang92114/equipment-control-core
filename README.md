# equipment-control-core

單軸馬達設備的控制核心：啟停流程、安全連鎖、首發警報鎖存，並以 Modbus RTU 控制變頻器。C++17，不依賴任何硬體，可在電腦上完整測試。

*Motor start/stop sequence with interlocks, latched first-out alarm and a non-blocking Modbus RTU master, tested against a simulated drive.*

```
IDLE → STARTING → RUNNING → STOPPING → IDLE
  任何狀態 ──(異常)──> FAULT ──(原因排除 + 馬達靜止 + 按 RESET)──> IDLE
```

## 流程

**主迴圈（約每 1 ms 一次）**

```mermaid
flowchart TD
  n0["透過 Modbus 送指令，讀回變頻器狀態"]
  n1{"有異常嗎？（急停、門開、斷線、過電流、變頻器故障）"}
  n2["依目前狀態處理按鈕與轉速"]
  n3["輸出接觸器與警示燈"]
  n0 --> n1
  n1 -->|"有"| f1["停馬達，鎖存第一個警報，進入 FAULT"]
  n1 -->|"沒有"| n2
  n2 --> n3
  n3 -.->|"回到開頭"| n0
```

**啟停流程**

```mermaid
flowchart TD
  n0["IDLE 待機"]
  n1{"按下 START，而且門已關？"}
  n2["STARTING：等轉速到達設定值"]
  n3{"8 秒內到速？"}
  n4["RUNNING：監看電流與通訊"]
  n5["按 STOP 後 STOPPING，轉速歸零回到 IDLE"]
  n0 --> n1
  n1 -->|"否"| f1["留在待機"]
  n1 -->|"是"| n2
  n2 --> n3
  n3 -->|"否"| f3["START_TIMEOUT 警報"]
  n3 -->|"是"| n4
  n4 --> n5
```

**故障復歸**

```mermaid
flowchart TD
  n0["FAULT"]
  n1{"原因已排除、馬達靜止、按下 RESET？"}
  n2["回到 IDLE，不會自己重新啟動"]
  n0 --> n1
  n1 -->|"缺一個"| f1["繼續停在 FAULT"]
  n1 -->|"都成立"| n2
```

## 設計重點

| 問題 | 做法 |
|---|---|
| 通訊線斷了，馬達還在轉 | 控制器 0.8 秒後跳 `COMMS_LOST`；變頻器端也要設通訊逾時停車（模擬中為 1 秒） |
| 雜訊造成錯誤封包 | CRC 檢查加重試，不直接跳機 |
| 多個警報同時出現 | 只鎖存第一個原因，方便追查 |
| 故障排除後突然自己啟動 | 復歸後一律回 IDLE，必須重新按啟動 |
| 開機時按鈕卡住或一直按著 | 只認按下的瞬間（上升緣） |
| 啟動電流造成誤跳 | 過電流只在達速後判斷，並需持續 0.5 秒 |
| 毫秒計時器 49.7 天溢位 | 用無號數相減，有專門測試 |

## 執行

```sh
cmake -B build && cmake --build build
./build/tests   # 13 項測試
./build/demo    # 模擬雜訊、斷線、開門、復歸
```

demo 節錄：

```
    8000  RUNNING   -               50.00  RS485 cable cut
    8801  FAULT     COMMS_LOST      50.00
   12000  FAULT     COMMS_LOST       0.00  cable repaired
   13000  IDLE      -                0.00  press RESET
```

## 限制

- 目前只在模擬器上驗證，尚未接實機。
- `drive.hpp` 的暫存器位址是範例，實際使用需依變頻器手冊修改。
- 移植到 MCU 時，實作 `ITransport`（UART 讀寫與 RS485 方向控制），並在主迴圈呼叫 `update(inputs, millis())`。
- 軟體連鎖不能取代硬體安全迴路。急停必須由安全繼電器直接切斷動力。
