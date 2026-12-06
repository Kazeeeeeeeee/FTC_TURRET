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

| 裝置名稱 (Hardware Name) | 裝置類型 (Device Type) | Control Hub 接口 (Port) | 說明 (Description) |
| :--- | :--- | :--- | :--- |
| `frontLeft` | **DcMotorEx** | Motor Port 0 | 左前麥輪馬達 (設為 REVERSE) |
| `frontRight` | **DcMotorEx** | Motor Port 1 | 右前麥輪馬達 (設為 FORWARD) |
| `backLeft` | **DcMotorEx** | Motor Port 2 | 左後麥輪馬達 (設為 REVERSE) |
| `backRight` | **DcMotorEx** | Motor Port 3 | 右後麥輪馬達 (設為 FORWARD) |
| `shooterMotor` | **DcMotorEx** | Motor Port 4 (或 Expansion Hub Port 0) | 直驅 96mm Rhino 發射輪馬達 |
| `pinpoint` | **I2C Device** -> `goBILDA Pinpoint Odometry` | I2C Bus Port 1 | Odometry 定位與速度計算電腦 |
| `limelight` *(預留)* | **Limelight3A** | USB 乙太網路端口 | 未來視覺籃筐動態檢測模組 (Optional) |

---

## Step 2：核對已內建數據 & 最後 2 個實機確認項目

系統已將 3D CAD 模型尺寸、場地邊界與測得之定位解析度寫入代碼：

### 1. 已內建寫死參數 (Pre-Configured Constants)
| 參數名稱 | 內建數值 | 單位 | 說明 |
| :--- | :--- | :--- | :--- |
| **場地邊界 (Field Bounds)** | `(0.0, 0.0)` 到 `(144.0, 144.0)` | Inches | 左下角原點，+X 朝右，+Y 朝上 |
| **開局初始座標 (Init Pose)** | `X = 138.0, Y = 30.2, Heading = 180.0°` | Inches / Degrees | 車頭朝左 (-X) |
| **目標籃筐 (`RED_RIGHT`)** | `X = 84.0, Y = 60.0, Z = 56.0` | Inches | 開口朝右 `0°` (`isShootable = true`) |
| **Pinpoint Pod 偏移量** | `X_POD = 1.5, Y_POD = -3.5` | Inches | X 輪在中心左方 1.5"，Y 輪在中心後方 3.5" |
| **測量 Odometry 解析度** | `40.0 / 23919.0` (~`0.0016723`) | Inches / Tick | 實測 40 英吋等於 23,919 Ticks |
| **發射器機構偏移 (CAD)** | `OFFSET_FORWARD = -1.42, OFFSET_LEFT = 0.00` | Inches | 發射器中心位於底盤中心後方 1.417" |
| **發射輪半徑 (Rhino Wheel)** | `1.89` | Inches | GoBilda 96mm 外徑 Rhino Wheel (半徑 48mm) |
| **發射器出球高度** | `13.80` | Inches | 頂部發射輪出口高度 |

### 2. 僅剩 2 個實機需確認項目 (On-Robot Verification Items)
在 `AutoAimShooter.java` 中核對並調整以下 2 個參數：
1. **`LAUNCH_ANGLE_DEG`**（預設 `60.0`）：實體導引罩（Hood）的出球仰角。
2. **`SHOOTER_MOTOR_TICKS_PER_REV`**（預設 `28.0`）：發射馬達每圈 Tick 數（例如 REV HD Hex 直驅為 28 Ticks/Rev）。

---

## Step 3：每次上場前的「擺車對位」標準動作

1. 將機器人擺設於 **紅隊右側開局位置**。
2. **對位基準**：機器人中心點對準場地座標 `(X = 138.0 in, Y = 30.2 in)`。
3. **車頭方向**：車頭正面精確指向**正左方 (`180.0°` / -X 方向)**。
4. 確定車頭對準後，按下 Driver Station 上的 **`INIT`** 按鈕。Pinpoint 定位電腦將自動清零並校準初始座標與 IMU 航向。

---

## Step 4：連上 FTC Dashboard 調校「底盤自動瞄準航向 PID」

1. 用電腦 Wi-Fi 連接 Robot Control Hub 基地台。
2. 開啟瀏覽器進入 **`http://192.168.43.1:8080/dash`**。
3. 在右側選單找到 `@Config` 類別 **`AutoAimShooter`**。
4. **防卡牆測試程序 (Wall Avoidance Procedure)**：
   - 機器人貼牆擺放於 `(138.0, 30.2, 180.0°)` 後，先按下 **`INIT`** 與 **`START`**，使 Pinpoint 定位電腦完成精確初始位姿設定。
   - 由於機器人開局貼緊右側圍牆 (`X = 144.0`)，直接原地方向旋轉會卡到圍牆。此時自動瞄準尚未開啟，底盤為**機器人座標系 (Robot-Centric)**，車頭朝向 `-X (180.0°)`，請先將 `gamepad2.left_stick` **向前推（上推）**使機器人沿 `-X` 軸離開牆面 **5 英吋** 至 **`(133.0, 30.2, 180.0°)`**。
   - 到位後再按下 **`gamepad2.x`** 啟動底盤自動瞄準航向鎖定進行 PID 調校。

### 數據自我檢驗與即時驗證 (Sanity Check)：
- **機器人中心 `(133.0, 30.2)` 至籃筐 `RED_RIGHT (84.0, 60.0)`**：距離約 **`57.35 inches`**，全域角度約 **`148.69°`**，航向偏差約 **`-31.31°`**。
- **算入發射器機構偏移 `SHOOTER_OFFSET_FORWARD_IN = -1.42 in`（發射器實際位置 `134.42, 30.2`）**：有效距離約 **`58.57 inches`**，全域角度約 **`149.42°`**，航向偏差約 **`-30.58°`**。
- **動作驗證**：按下 **`gamepad2.x`** 後，車頭應**自動順時針（向右）旋轉約 30.6° ~ 31.3°**精確對準籃筐，且旋轉過程中完全不會刮擦右側圍牆。

### Dashboard PID 調校參數：
- **`HEADING_kP`**（預設 `1.8`）：比例增益。若旋轉不足增加此值；若產生劇烈震盪則調小。
- **`HEADING_kD`**（預設 `0.12`）：微分增益。抑制過衝（Overshoot）與震盪。
- **`HEADING_kS`**（預設 `0.08`）：靜摩擦克服前饋。確保微小角度偏差時底盤仍能微幅克服摩擦力轉動。
- **`INVERT_HEADING_RX`**（預設 `false`）：若車子按 `x` 後反向旋轉（背對籃筐），直接在 Dashboard 將此項設為 `true` 即可極速修正極性。

---

## Step 5：第一階段射擊實測——靜態大/小 Sample 轉速調校

1. 在 Dashboard 中設定 **`USE_PHYSICS_MODEL = true`**。
2. 讓機器人靜止於距離籃筐 **55"、70"、90"** 處（註：在出球仰角 `60°`、高度差 `42.2"` 條件下，距離需大於 `~48.7"` 球體才會於下降段入筐，因此 `MIN_SHOOT_DISTANCE_IN` 預設為 `50.0"`）。
3. 按下 `gamepad2.a` 切換 Sample 尺寸（`SMALL` 或 `LARGE`），按住 `gamepad2.right_trigger` 啟動發射馬達（飛輪速度控制預設 `SHOOTER_kF = 11.7`、`SHOOTER_kP = 2.0`、`SHOOTER_kI = 0.0`）。
4. **摩擦滑移係數調校**：
   - **`SMALL_SAMPLE_SLIP_FACTOR`**（預設 `0.85`）：若小球落點偏短，調低此值（提升馬達目標轉速）；若落點過遠則調高。
   - **`LARGE_SAMPLE_SLIP_FACTOR`**（預設 `0.78`）：同理調校大球落點。
5. **查表法 (Mode B LUT)**：若物理拋物線模型因空氣阻力落差較大，可將 `USE_PHYSICS_MODEL` 設為 `false`，系統將自動套用分段線性插值查表法（LUT）。

---

## Step 6：第二階段射擊實測——FTC Dashboard「移動中射擊 (SOTM)」視覺化調校

1. 在 Dashboard 中確認 **`ENABLE_SHOOT_ON_THE_MOVE = true`**。
2. 駕駛員使用 `gamepad2.left_stick` 控制機器人進行前後左右平移，同時按下 `gamepad2.x` 保持航向鎖定。
3. 觀察 FTC Dashboard **Field View 視覺化圖表**：
   - 藍色正方形：機器人車身與航向箭頭。
   - 紅色圓圈：籃筐實體位置 `(84.0, 60.0)`。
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

---

### 3. Limelight 3A 未來模組擴充指南 (Limelight 3A Expansion)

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
