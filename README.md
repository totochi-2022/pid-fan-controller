# PID Fan Controller

Raspberry Pi Pico + MAX6675 + MOSFET による DC ファン PID 温度制御システム。
PC 側は FastAPI Web アプリでリアルタイムモニタ・パラメータ変更・オートチューニングを行う。

## ファイル構成

```
pico_fan_pid/
├── README.md               ← このファイル
├── pico_main.py            ← Pico 側ファームウェア
└── pc_app/
    ├── requirements.txt
    ├── server.py           ← PC 側 FastAPI サーバ
    └── static/
        └── index.html      ← ブラウザ UI
```

## ハードウェア

### 部品

| 部品 | 型番 |
|---|---|
| マイコン | Raspberry Pi Pico |
| 熱電対 IC | MAX6675 + K 型熱電対 |
| MOSFET 基板 | デュアル MOSFET トリガーモジュール (5V-36V, 15A) |
| OLED | SSD1315 0.96" I2C 128x64 (後日接続、なくても動作) |
| ファン | DC ファン (12V 等、MOSFET 基板経由) |

### ピンアサイン

```
Pico GPIO          接続先
────────────────────────────────
GP0  (I2C0 SDA)  → OLED SDA
GP1  (I2C0 SCL)  → OLED SCL
GP2  (SPI0 SCK)  → MAX6675 SCK
GP4  (SPI0 RX)   → MAX6675 SO
GP5  (GPIO)      → MAX6675 CS
GP16 (PWM)       → MOSFET SIG
3V3(OUT)         → MAX6675 VCC, OLED VCC
GND              → 全モジュール共通 GND
```

MOSFET 基板側は別途電源 (12V 等) を Vin/GND に接続し、出力にファンを接続。

### 配線図

```
          Pico                    MOSFET基板
     ┌──────────┐              ┌──────────┐
     │      GP0 ├─→ OLED SDA  │ SIG ←────┤ GP16
     │      GP1 ├─→ OLED SCL  │ VIN ←─── 12V
     │      GP2 ├─→ TC SCK    │ GND ──┐  │
     │      GP4 ├─← TC SO     │ OUT+ ─┼→ FAN+
     │      GP5 ├─→ TC CS     │ OUT- ─┼→ FAN-
     │     GP16 ├─→ MOSFET SIG└───────┘
     │  3V3 OUT ├─→ TC VCC, OLED VCC
     │      GND ├─→ 全 GND 共通
     └──────────┘
```

## Pico 側

### モード

| モード | 動作 | 起動時 |
|---|---|---|
| auto | PID 温調。設定温度に向けてファン Duty を自動調整 | ● デフォルト |
| manual | 指定 Duty で固定出力。温調なし | |

PC 切断時は最後の状態で自走する（auto なら PID 継続）。

### セットアップ

1. Pico に MicroPython をインストール
2. `pico_main.py` を Pico の `main.py` としてコピー
3. ハードウェア未接続でテストするなら `DUMMY_MODE = True` に変更

### シリアルコマンド (USB 115200bps, LF 区切り)

```
コマンド            説明
────────────────────────────────────────
target=60.0        設定温度 [°C]
Kp=5.0             P ゲイン
Ki=0.3             I ゲイン
Kd=1.0             D ゲイン
freq=25000         PWM 周波数 [Hz]
interval=250       制御周期 [ms]
mode=auto          自動制御モード
mode=manual        手動モード
duty=50            手動 Duty [%] (manual 時に即反映)
status             全パラメータ返答
reset_pid          PID 積分値リセット
oled=on/off        OLED 表示 ON/OFF
```

### データ出力 (制御周期毎)

```
D,<ms>,<温度>,<設定温度>,<duty%>,<mode>,<P項>,<I項>,<D項>
```

例: `D,12500,62.3,60.0,45.2,auto,11.50,8.20,3.10`

### 応答プレフィックス

```
D,  → データ行
OK, → コマンド受理
NG, → コマンド拒否
E,  → エラー (thermocouple_fault 等)
S,  → ステータス応答
```

## PC 側

### セットアップ

```bash
cd pc_app
pip install -r requirements.txt
```

### 起動

```bash
# Pico 接続時
python server.py --port /dev/ttyACM0      # Linux
python server.py --port COM3              # Windows

# ポート自動検出 (ttyACM/usbmodem を探す)
python server.py

# ダミーモード (Pico 未接続で UI 動作確認)
python server.py --dummy
```

ブラウザで http://localhost:8000 を開く。

### アーキテクチャ

```
ブラウザ ←WebSocket→ FastAPI ←USB Serial→ Pico
                        │
                  オートチューニング
                  (リレー制御はPC側)
```

### Web UI 構成

ヘッダー: 接続状態、現在のモード表示 (AUTO / MANUAL / TUNING)

左: リアルタイムグラフ (温度・設定温度・Duty%)、P/I/D 各項表示

右サイドバー:
- **Manual Control** - 手動 ON/OFF トグル + Duty/Freq 設定
- **Target Temperature** - 設定温度
- **PID Parameters** - Kp/Ki/Kd
- **PWM / Control** - PWM 周波数、制御周期
- **Autotune** - リレーパラメータ + 開始/停止
- **Chart** - クリア、CSV 出力

### UI 排他制御

```
通常 (AUTO)
├── 全パラメータ変更可
├── オートチューニング開始可
└── 手動 ON 可

手動 ON
├── Duty / Freq のみ操作可
├── Target, PID, PWM セクション → ロック (グレーアウト)
├── Autotune セクション → ロック
└── 手動 OFF → auto に復帰

オートチューニング中
├── 全パラメータ → ロック
├── 手動トグル → ロック
├── Stop ボタンのみ有効
├── 完了 → 結果表示 + 適用/破棄 選択
└── 途中 Stop → 2 サイクル以上あれば途中結果表示
```

### オートチューニングの流れ

```
1. Start ボタン押下
   └→ PC が Pico を mode=manual に切替
   └→ PC がリレー制御 (temp > target+band → duty=100, < target-band → duty=0)

2. 温度が振動 → PC がピーク/谷を検出

3. 規定サイクル到達 or Stop
   └→ Ku, Tu を計算
   └→ Ziegler-Nichols 3 種 (Basic / Less OS / No OS) を提示

4. ユーザー選択
   適用 → Kp/Ki/Kd を Pico に送信 + mode=auto
   破棄 → mode=auto (元のパラメータのまま)
```

途中 Stop 時:
- 2 サイクル以上: 「⚠ 途中停止 (3/5 サイクル)」と表示し、途中結果を提示
- 2 サイクル未満: 「データ不足」で結果なし、auto に復帰

### REST API

| メソッド | パス | 説明 |
|---|---|---|
| GET | / | Web UI |
| WS | /ws | WebSocket (リアルタイムデータ + コマンド) |
| GET | /api/status | 現在の状態 |
| GET | /api/history?last=600 | 温度履歴 |
| POST | /api/cmd | Pico にコマンド送信 `{cmd:"Kp=5.0"}` |
| POST | /api/manual/on | 手動 ON `{duty:50}` |
| POST | /api/manual/off | 手動 OFF (auto 復帰) |
| POST | /api/manual/duty | 手動 Duty 変更 `{duty:75}` |
| POST | /api/autotune/start | AT 開始 `{relay_hi, relay_lo, noise_band, cycles}` |
| POST | /api/autotune/stop | AT 停止 |
| GET | /api/autotune/result | AT 結果取得 |
| POST | /api/autotune/apply | AT 結果適用 `{type:"basic_pid"}` |
| POST | /api/autotune/discard | AT 結果破棄 |

## 開発フロー

```
Phase 1: UI 動作確認
  python server.py --dummy
  → ブラウザで操作感を確認

Phase 2: Pico ファーム確認
  DUMMY_MODE = True で USB シリアルのみ確認
  → Thonny or Tera Term でコマンド送受信テスト

Phase 3: ハードウェア接続
  MAX6675 + MOSFET 接続
  python server.py --port COM3
  → 手動モードで接続確認 (0%/25%/50%/100%)
  → 温度データ受信確認

Phase 4: PID チューニング
  → オートチューニング実行
  → 結果適用後、手動で微調整

Phase 5: スタンドアロン
  → OLED + ボタン実装 (後日)
  → PC 不要で PID 自走
```
