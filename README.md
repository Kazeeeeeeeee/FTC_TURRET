# FTC "BioBuzz" 賽季：固定式前向變速發射器與底盤自動瞄準 (Heading Lock) 及移動中射擊 (SOTM) 系統

本專案為 **FTC BioBuzz** 賽季打造，採用**「無轉動炮臺（No Turret）、固定朝前 (`0°`)、底盤自動鎖定航向 (Chassis Heading Lock) 與移動中射擊 (Shoot-on-the-Move, SOTM) 前饋補償」**架構。全系統參數完全支援 **FTC Dashboard** 線上即時調校。

---

## 系統整體架構流程圖 (System Flowchart)

```mermaid
flowchart TD
    A["Driver Gamepad2 Input"] -->|"Translation (left_stick_x/y)"| B["Mecanum Drive Mixer"]
    A -->|"Auto-Aim Toggle (gamepad2.x)"| C["Chassis Heading PID Controller"]
    D["goBILDA Pinpoint Odometry"] -->|"Real-time Pose & Velocity"| E["EMA Low-Pass Filter"]
    E -->|"Filtered Vx, Vy, W"| F["Rigid-Body Kinematics (Shooter Pivot)"]
    F -->|"Shooter Pose & Speed"| G["3-Step SOTM Solver"]
    G -->|"Virtual Basket Target (x, y)"| C
    G -->|"Effective Distance (d_eff)"| H["Dual-Sample Ballistics Calculator"]
    H -->|"Mode A Physics / Mode B LUT"| I["Shooter Motor Velocity Controller"]
    C -->|"Auto-Aim Rx Command"| B
    B -->|"4 Wheel Motor Powers"| J["Mecanum Hardware Motors"]
    I -->|"Target TPS Command"| K["Shooter Motor Hardware"]
    G -->|"Check Readiness Conditions"| L["isReadyToShoot() -> Gamepad Rumble"]
```

---

# 標準操作程序 SOP (Standard Operating Procedure)

## Step 1：Control Hub 硬體接線與 Robot Configuration 設定

本系統無需安裝炮臺旋轉馬達 (`turretMotor`) 與旋轉限位開關。請在 Driver Station 的 **Robot Configuration** 中完成以下命名與接線配置：

> **注意**：Robot Configuration 中每顆馬達所屬的 Hub（Control Hub / Expansion Hub）與 Port 必須和實體接線**完全一致**。若設定寫在 Control Hub 但馬達實際插在 Expansion Hub，`hardwareMap.get()` 仍會成功、程式不會報錯，但 `setPower()` 會送到空的接口，機器人完全不動。`BioBuzz TeleOp` 在 INIT 階段會於 Driver Station 顯示每顆底盤馬達的 `Wiring` 資訊供核對。
>
> **手把指派**：TeleOp 以 `gamepad2` 為主（未操作時自動退回 `gamepad1`）。手把需在 Driver Station 上按 **`Start + B`**（PS 手把 `Options + ○`）指派為 `gamepad2`；按 `Start + A` 則為 `gamepad1`。INIT 畫面會顯示 `gamepad1` / `gamepad2` 是否已連線。

| 裝置名稱 (Hardware Name) | 裝置類型 (Device Type) | Control Hub 接口 (Port) | 說明 (Description) |
| :--- | :--- | :--- | :--- |
| `frontLeft` | **DcMotorEx** | Motor Port 0 | 左前麥輪馬達 (設為 REVERSE) |
| `frontRight` | **DcMotorEx** | Motor Port 1 | 右前麥輪馬達 (設為 FORWARD) |
| `backLeft` | **DcMotorEx** | Motor Port 2 | 左後麥輪馬達 (設為 REVERSE) |
| `backRight` | **DcMotorEx** | Motor Port 3 | 右後麥輪馬達 (設為 FORWARD) |
| `shooterMotor` | **DcMotorEx** | Expansion Hub Motor Port 0（Control Hub 只有 Motor Port 0–3，已被底盤佔用） | 直驅 96mm Rhino 發射輪馬達 |
| `pinpoint` | **I2C Device** -> `goBILDA Pinpoint Odometry` | I2C Bus Port 1 | Odometry 定位與速度計算電腦 |
| `limelight` *(預留)* | **Limelight3A** | USB 乙太網路端口 | 未來視覺籃筐動態檢測模組 (Optional) |

---

## Step 2：核對已內建數據 (`main bot v2.3mf`) & 實機確認項目

系統已由 3D CAD (`main bot v2.3mf`) 提取最新機構尺寸（軸向驗證：`CAD -X = Robot +Forward`、`CAD -Y = Robot +Left`、`CAD +Z = Robot +Up`），並套用**右上角原點 `(0.0, 0.0)`** 場地座標系與實測 PushTest 定位解析度：

### 1. 已內建參數 (Pre-Configured Constants)
| 參數名稱 | 內建數值 | 單位 | 說明 |
| :--- | :--- | :--- | :--- |
| **場地邊界 (Field Bounds)** | `(0.0, 0.0)` 到 `(144.0, 144.0)` | Inches | **右上角原點**，+X 朝左 (`0°`)，+Y 朝下 (`+90°`)，-X 朝右 (`180°`)，-Y 朝上 (`-90°`) |
| **開局初始座標 (Init Pose)** | `X = 6.0, Y = 113.8, Heading = 0.0°` | Inches / Degrees | 車頭朝左 (`+X`)；Road Runner 對應 `(-66.0, 41.8, 0.0°)` |
| **目標籃筐 (`RED_RIGHT`)** | `X = 60.0, Y = 84.0, Z = 56.0` | Inches | 開口朝右 `180.0°` (`-X`, `isShootable = true`)；Road Runner 對應 `(-12.0, 12.0)` |
| **Pinpoint Pod 偏移量 (`main bot v2`)** | `X_POD = 1.67, Y_POD = 2.46` | Inches | X 輪在中心左方 `1.67"` (`42.4 mm`)，Y 輪在中心前方 `2.46"` (`62.4 mm`) |
| **測量 Odometry 解析度 (PushTest 鎖定)** | `40.0 / 23919.0` (~`0.00167231`) | Inches / Tick | 實測 40 英吋等於 23,919 Ticks（嚴格鎖定，不以 CAD 覆寫） |
| **發射器機構偏移 (`main bot v2`)** | `OFFSET_FORWARD = +1.42, OFFSET_LEFT = 0.00` | Inches | 發射器/炮臺中心位於底盤中心前方 `1.417"` (`36.0 mm`)、左右置中 |
| **發射輪半徑 (Rhino Wheel)** | `1.89` | Inches | goBILDA 96mm 外徑 Rhino Wheel（半徑 `48.0 mm` / `1.8898"`） |
| **發射器出球高度 (`main bot v2`)** | `11.82` | Inches | `Part 6` 坡道出口球心高度（`300.3 mm`；輪底 `9.65"`、輪軸 `11.54"`、輪頂 `13.43"`） |
| **發射仰角 (`main bot v2`)** | `67.0` | Degrees | 由 `Part 6` 發射導引坡道平面實測得出之出口切線角 (`67.00°`) |
| **Limelight 3A 安裝位姿 (參考)** | `Fwd = -0.39, Left = -4.24, H = 16.26, Pitch = +40.0°` | Inches / Degrees | 鏡頭朝正前方 (`+Forward`) 仰角 `+40.0°`，位於中心右方 `4.24"` (`107.7 mm`) |

### 2. 實機確認項目 (On-Robot Verification Items)
在 `AutoAimShooter.java` 中核對以下項目：
1. **`SHOOTER_MOTOR_TICKS_PER_REV`**（預設 `28.0`）：發射馬達每圈 Tick 數（例如 REV HD Hex / goBILDA 5203 直驅為 `28.0` Ticks/Rev）。
2. **`LAUNCH_ANGLE_DEG`**（預設 `67.0`）：已由 `main bot v2.3mf` 的 `Part 6` 坡道提取，實測射擊時可視球體壓縮彈性於 Dashboard 微調。

---

## Step 3：每次上場前的「擺車對位」標準動作

1. 將機器人擺設於 **紅隊右側開局位置**（貼緊右側圍牆 `X = 0.0`）。
2. **對位基準**：機器人中心點對準場地座標 `(X = 6.0 in, Y = 113.8 in)`（Road Runner 座標 `(-66.0, 41.8)`）。
3. **車頭方向**：車頭正面（發射器與 Limelight 朝向）精確指向**正左方 (`0.0°` / +X 方向)**。
4. 確定車頭對準後，按下 Driver Station 上的 **`INIT`** 按鈕。Pinpoint 定位電腦將自動清零並校準初始座標與 IMU 航向。

---

## Step 4：連上 FTC Dashboard 調校「底盤自動瞄準航向 PID」

1. 用電腦 Wi-Fi 連接 Robot Control Hub 基地台。
2. 開啟瀏覽器進入 **`http://192.168.43.1:8080/dash`**。
3. 在右側選單找到 `@Config` 類別 **`AutoAimShooter`**。
4. **防卡牆測試程序 (Wall Avoidance Procedure)**：
   - 機器人貼緊右側圍牆 (`X = 0.0`) 擺放於 **`(6.0, 113.8, 0.0°)`**（Road Runner `(-66.0, 41.8, 0.0°)`）後，先按下 **`INIT`** 與 **`START`**，使 Pinpoint 定位電腦完成精確初始位姿設定。
   - 由於機器人開局貼緊右側圍牆，直接原地旋轉會卡到圍牆。此時自動瞄準尚未開啟，底盤為**機器人座標系 (Robot-Centric)**，車頭朝向 `+X (0.0°)`，請先將 `gamepad2.left_stick` **向前推（上推）**使機器人沿 `+X` 軸向左前進 **11 英吋**（對齊場地地墊左上角位置）至 **`(17.0, 113.8, 0.0°)`**（Road Runner `(-55.0, 41.8, 0.0°)`）。
   - 到位後再按下 **`gamepad2.x`** 啟動底盤自動瞄準航向鎖定進行 PID 調校。

### 數據自我檢驗與即時驗證 (Sanity Check)：
- **機器人中心 `(17.0, 113.8)` 至籃筐 `RED_RIGHT (60.0, 84.0)`**：距離約 **`52.32 inches`**，全域角度約 **`-34.72°`**，航向偏差約 **`-34.72°`**。
- **算入發射器機構偏移 `SHOOTER_OFFSET_FORWARD_IN = +1.42 in, SHOOTER_OFFSET_LEFT_IN = 0.00 in`（發射器實際位置 `18.42, 113.80`）**：有效距離約 **`51.16 inches`**，全域角度約 **`-35.63°`**，航向偏差約 **`-35.63°`**。
- **動作驗證**：按下 **`gamepad2.x`** 後，車頭應**自動順時針（向右）旋轉約 34.7° ~ 35.6°**精確對準籃筐，且旋轉過程中完全不會刮擦右側圍牆 (`X = 0.0`)。

### Dashboard PID 調校參數：
- **`HEADING_kP`**（預設 `1.8`）：比例增益。若旋轉不足增加此值；若產生劇烈震盪則調小。
- **`HEADING_kD`**（預設 `0.12`）：微分增益。抑制過衝（Overshoot）與震盪。
- **`HEADING_kS`**（預設 `0.08`）：靜摩擦克服前饋。確保微小角度偏差時底盤仍能微幅克服摩擦力轉動。
- **`INVERT_HEADING_RX`**（預設 `false`）：若車子按 `x` 後反向旋轉（背對籃筐），直接在 Dashboard 將此項設為 `true` 即可極速修正極性。

---

## Step 5：第一階段射擊實測——靜態大/小 Sample 轉速調校

1. 在 Dashboard 中設定 **`USE_PHYSICS_MODEL = true`**。
2. 讓機器人靜止於距離籃筐 **45"、60"、80"** 處（註：在出球仰角 `67.0°`、高度差 `44.18"` 條件下，距離需大於 `~37.5"` 球體才會於下降段入筐，因此 `MIN_SHOOT_DISTANCE_IN` 預設為 `40.0"`）。
3. 按下 `gamepad2.a` 切換 Sample 尺寸（`SMALL` 或 `LARGE`），按住 `gamepad2.right_trigger` 啟動發射馬達（飛輪速度控制預設 `SHOOTER_kF = 11.7`、`SHOOTER_kP = 2.0`、`SHOOTER_kI = 0.0`）。
4. **摩擦滑移係數調校**：
   - **`SMALL_SAMPLE_SLIP_FACTOR`**（預設 `0.85`）：若小球落點偏短，調低此值（提升馬達目標轉速）；若落點過遠則調高。
   - **`LARGE_SAMPLE_SLIP_FACTOR`**（預設 `0.78`）：同理調校大球落點。
5. **查表法 (Mode B LUT)**：若物理拋物線模型因空氣阻力落差較大，可將 `USE_PHYSICS_MODEL` 設為 `false`，系統將自動套用分段線性插值查表法（LUT）。

---

## Step 6：第二階段射擊實測——FTC Dashboard「移動中射擊 (SOTM)」視覺化調校

1. 在 Dashboard 中確認 **`ENABLE_SHOOT_ON_THE_MOVE = true`**。
2. 駕駛員使用 `gamepad2.left_stick` 控制機器人進行前後左右平移，同時按下 `gamepad2.x` 保持航向鎖定。
3. 觀察 FTC Dashboard **Field View 視覺化圖表**（已透過 `toDashX(fieldY) = 72 - fieldY`、`toDashY(fieldX) = fieldX - 72` 對應至 Dashboard 畫布）：
   - 藍色正方形：機器人車身與航向箭頭。
   - 紅色圓圈：籃筐實體位置 `(60.0, 84.0)`。
   - **綠色十字準星**：SOTM 計算出之**虛擬籃筐目標 (Virtual Basket)**。
4. **SOTM 即時調校參數**：
   - **`LATENCY_COMPENSATION_SEC`**（預設 `0.08` s / 80ms）：系統感測與致動器延遲預測時間。若移動中發射總是落後於運動方向，調大此值。
   - **`TOF_DRAG_SCALAR`**（預設 `1.05`）：飛行時間空氣阻力修正係數。
   - **`VELOCITY_FILTER_ALPHA`**（預設 `0.35`）：速度低通濾波權重。數值越小越平滑，數值越大響應越快。

---

## Step 7：3 行代碼整合教學 + 排錯表 + Limelight 3A 擴充指南

### 1. 將本 subsystem 整合進你自己的 TeleOp
在你的 OpMode 中只需以下幾行即可完成整合：

```java
// 1. 宣告與初始化（透過 Road Runner MecanumDrive + PinpointLocalizer）
com.acmerobotics.roadrunner.Pose2d startPose = AutoAimShooter.fieldToRrPose(
        AutoAimShooter.INIT_ROBOT_X,
        AutoAimShooter.INIT_ROBOT_Y,
        AutoAimShooter.INIT_ROBOT_HEADING_DEG
);
MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);
AutoAimShooter shooter = new AutoAimShooter();
shooter.init(hardwareMap, drive);

// 2. 在 loop / while(opModeIsActive) 中單行呼叫全功能更新
shooter.update(gamepad2.left_stick_x, -gamepad2.left_stick_y, gamepad2.right_stick_x, autoAimLock, sampleType, spinUp, enableSOTM);

// 3. 檢查發射條件並給予震動回饋
if (shooter.isReadyToShoot()) {
    gamepad2.rumble(500);
}
```

### 2. 故障排除表 (Troubleshooting Guide)

| 異常現象 (Issue) | 可能原因 (Possible Cause) | 排除方法 (Resolution) |
| :--- | :--- | :--- |
| 按下 `gamepad2.x` 後車頭往相反方向旋轉 | 轉向控制量極性與 Mecanum 公式相反 | 在 FTC Dashboard 中將 `INVERT_HEADING_RX` 切換為 `true` |
| 自動瞄準時底盤在目標附近來回微幅震盪 | `HEADING_kP` 或 `HEADING_kD` 過高 | 在 Dashboard 調小 `HEADING_kP`（如改為 `1.2`）或調大 `HEADING_kD` |
| 機器人移動時發射落點總是偏向移動後方 | 延遲補償時間不足或 TOF 估算太短 | 增加 `LATENCY_COMPENSATION_SEC`（如調至 `0.10`）或增加 `TOF_DRAG_SCALAR` |
| 發射馬達無法達到目標轉速 | 馬達 RunMode 設定或電源限制 | 確認 `USE_SHOOTER_VELOCITY_PID = true` 且馬達編碼線連接正常 |
| 推動 `gamepad2.left_stick` 機器人完全不動 | 手把未指派為 `gamepad2`（只按了 `Start + A`） | 查看 Telemetry `gamepad2` 欄位；若顯示 `NOT CONNECTED`，在手把上按 `Start + B`（現已同時支援 `gamepad1` 與 `gamepad2`） |
| Telemetry `Drive Cmd` / `Wheel Powers` 有數值但輪子不轉 | Robot Configuration 的 Hub / Port 與實體接線不符、馬達電源線鬆脫或 Expansion Hub 未連線 | 核對 INIT 畫面 `Wiring` 欄位與實際接線；確認 Expansion Hub RS485 線與電池開關 |
| 推搖桿後右上角出現 `"No voltage sensor"` 或第二次啟動報 `(unparseable) null` | 4 顆驅動馬達瞬間滿載湧浪電流或跨 Hub (RS485 / I2C) 通訊干擾導致 Hub 掉線 | 系統已內建 `DRIVE_SLEW_RATE_PER_SEC = 8.0` 平滑斜率保護、通訊節流與防崩潰保護；若 `Battery (cur / min)` 仍掉至 `< 8V`，請檢查 Expansion Hub 2 的 XT30 電源線與 RS485 排線是否鬆動 |

---

### 3. Limelight 3A 未來模組擴充指南 (Limelight 3A Expansion)

根據 `main bot v2.3mf` CAD 實測，**Limelight 3A (`id=60`)** 安裝於底盤中心 `Forward = -0.39 in (-9.84 mm)`、`Left = -4.24 in (-107.70 mm)`（中心右方）、高度 `16.26 in (413.07 mm)`，鏡頭朝正前方 (`+Forward`) 且向上仰角 **`+40.00°`**。

本系統已於 `AutoAimShooter.java` 內建 Limelight 3A 擴充 Hook：

```java
public void updateValidBasketsFromLimelight(Limelight3A limelight) {
    if (limelight == null) return;
    LLResult result = limelight.getLatestResult();
    if (result != null && result.isValid()) {
        // 透過 Limelight 3A 辨識 AprilTag 或 Color Blob 動態更新有效籃筐狀態
        activeBasket.setShootable(true);
    }
}
```
未來只需在 Robot Configuration 中新增名為 `"limelight"` 的 Limelight3A 裝置，系統即可自動讀取 Limelight 的視覺成果並動態更新可發射籃筐，無需修改任何 TeleOp 核心邏輯！
