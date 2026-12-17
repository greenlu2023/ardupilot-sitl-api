# ArduPilot SITL + MAVLink-router + FastAPI Drone Simulator

在單一 Docker container 中運行 **ArduPilot Quad SITL (`arducopter`)**、**MAVLink-router (`mavlink-routerd`)** 與 **FastAPI 無人機控制服務**，並讓 host 端的 **QGroundControl** 透過 MAVLink-router 即時檢視與共同控制無人機飛行。

---

## Architecture

```text
Host (macOS / Linux / Windows)             Docker Container (ardupilot-sitl-api)
┌────────────────────────────┐             ┌──────────────────────────────────────────────┐
│ QGroundControl (UDP 14550) │◄── UDP ────►│ mavlink-routerd                              │
└────────────────────────────┘             │  ├─ TcpEndpoint  -> 127.0.0.1:5760 (SITL)    │
                                           │  ├─ UdpEndpoint  -> host:14550     (QGC)     │
┌────────────────────────────┐             │  └─ UdpEndpoint  -> 127.0.0.1:14540 (API)    │
│ Web UI / Swagger / CLI     │◄── HTTP ───►│         ▲                       ▲            │
│ http://localhost:8000      │    :8000    │         │ TCP 5760              │ UDP 14540  │
└────────────────────────────┘             │         ▼                       ▼            │
                                           │  arducopter (Quad)    FastAPI + pymavlink    │
                                           │  (copter.parm)        (sysid=254)            │
                                           └──────────────────────────────────────────────┘
```

- **原生多架構編譯**：`Dockerfile` 採用 multi-stage build，原生編譯 ArduPilot `Copter-4.5.7` SITL 與 `mavlink-router`，同時支援 Apple Silicon (`arm64`) 與 `amd64`。
- **無衝突共享控制**：QGroundControl 使用 `sysid=255`，FastAPI (`pymavlink`) 使用 `sysid=254`，且 `/goto` 採單次 Guided 座標指令，與 QGroundControl 的 **Fly Go To** 可無縫交替操作。

---

## Quick Start

### 1. 啟動模擬器容器

```bash
docker compose up --build -d
```

> 首次建置會從原始碼編譯 ArduPilot SITL 與 `mavlink-router`，約需 4–6 分鐘；之後修改程式碼重建會使用 Docker layer cache。

查看容器日誌確認 `arducopter`、`mavlink-routerd`、`fastapi` 均已啟動：

```bash
docker compose logs -f
```

### 2. 連接 Host 端 QGroundControl

1. 在本機開啟 **QGroundControl**。
2. QGroundControl 預設監聽 UDP `14550`，容器內的 `mavlink-routerd` 會自動將 MAVLink 封包送往 `host.docker.internal:14550`，無人機將自動出現在地圖上（預設出發點為台北 `25.033964, 121.564468`）。
3. **備用連線方式**：若本機防火牆阻擋 UDP，可在 QGroundControl 新增一個 **TCP** Comm Link 連線至 `127.0.0.1:5790`（`mavlink-routerd` TCP Server）。

### 3. 環境變數設定（選用）

可在啟動前覆寫 `docker-compose.yml` 中的環境變數：

| 變數 | 預設值 | 說明 |
| :--- | :--- | :--- |
| `QGC_HOST` | `host.docker.internal` | Host 端 QGroundControl 的 IP 或主機名稱 |
| `QGC_PORT` | `14550` | QGroundControl 監聽的 UDP port |
| `SITL_HOME` | `25.033964,121.564468,10,0` | 無人機初始位置 (`lat,lon,alt_amsl,heading`) |

---

## API Reference

| Method | Endpoint | Description | Request Body Example |
| :--- | :--- | :--- | :--- |
| `POST` | `/takeoff` | 切換至 `GUIDED`、解鎖並起飛至指定高度（預設 `10.0` m） | `{"altitude": 10.0}` |
| `POST` | `/land` | 切換至 `LAND` 模式，原地降落 | *(無需 body)* |
| `POST` | `/rtl` | 切換至 `RTL` 模式，自動飛回出發點並降落 | *(無需 body)* |
| `POST` | `/goto` | 切換至 `GUIDED` 並飛往指定經緯度與相對高度 | `{"lat": 25.034684, "lon": 121.564468, "alt": 15.0}` |
| `GET` | `/status` | 查詢即時遙測（連線狀態、模式、武裝、座標、高度、航向） | — |
| `GET` | `/health` | 服務健康檢查 | — |

---

## API Testing Tools（API 測試工具）

本專案內建三種便於測試的工具：

1. **Built-in Web Control Panel**：瀏覽器開啟 `http://localhost:8000/`
   - 即時顯示遙測數據（Mode、Armed、高度、經緯度、速度、SITL 訊息）
   - 提供一鍵按鈕測試 `takeoff`、`land`、`rtl`、`goto`（含 `+80m N/E/S/W` 快速座標偏移按鈕）
2. **FastAPI Swagger UI**：瀏覽器開啟 `http://localhost:8000/docs`
   - 互動式 OpenAPI 文件，已預填預設參數可直接點擊 **Try it out → Execute**
3. **Python CLI 測試腳本**（免安裝額外套件）：
   ```bash
   # 查詢狀態
   python3 scripts/test_api.py status

   # 單一指令測試
   python3 scripts/test_api.py takeoff --alt 10
   python3 scripts/test_api.py land
   python3 scripts/test_api.py goto --lat 25.034684 --lon 121.564468 --alt 15
   python3 scripts/test_api.py rtl

   # 互動式 7 步驟 QGroundControl 驗收引導
   python3 scripts/test_api.py --walkthrough

   # 全自動 API 飛行循環測試
   python3 scripts/test_api.py --auto
   ```

4. **`curl` 指令範例**：
   ```bash
   curl -X POST http://localhost:8000/takeoff -H "Content-Type: application/json" -d '{"altitude": 10}'
   curl -X POST http://localhost:8000/land
   curl -X POST http://localhost:8000/goto -H "Content-Type: application/json" -d '{"lat": 25.034684, "lon": 121.564468, "alt": 15}'
   curl -X POST http://localhost:8000/rtl
   curl http://localhost:8000/status
   ```

---

## 驗收步驟（Acceptance Checklist）

依序執行以下步驟（可搭配 `http://localhost:8000/` Web 介面或 `python3 scripts/test_api.py --walkthrough`）：

1. **在 QGroundControl 上可看到無人機**：啟動容器並開啟 QGroundControl，確認地圖上出現 Quad 無人機。
2. **呼叫 `takeoff` API**：`POST /takeoff`，確認 QGroundControl 上的飛機升空至目標高度。
3. **呼叫 `land` API**：`POST /land`，確認飛機原地降落並自動上鎖（Disarm）。
4. **再次呼叫 `takeoff` API**：`POST /takeoff`，確認飛機再次解鎖升空。
5. **在 QGroundControl 地圖上點選一點，使用 Fly Go To 功能**：確認飛機飛往地圖上指定位置。
6. **呼叫 `goto` API**：`POST /goto`，確認飛機立即轉向並飛往 API 指定座標。
7. **呼叫 `RTL` API**：`POST /rtl`，確認飛機飛回出發點並降落。

---

## Stop & Cleanup

```bash
docker compose down
```
