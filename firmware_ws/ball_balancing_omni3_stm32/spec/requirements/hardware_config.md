# ハードウェア構成仕様

本ファイルは `ball_balancing_omni3_stm32` ファームウェアが対象とする基板のハードウェア仕様を定義する。ピンアサインの確定は本ファイルを正本とし、`boards/nucleo_g474re.overlay`（devicetree）をその機械実行可能な写像として同期させる。

## 構成要素

| 要素 | 部品 | 概要 |
|---|---|---|
| MCU ボード | NUCLEO-G474RE | STM32G474RE、Cortex-M4F 170 MHz、単精度 FPU、Flash 512 KB、SRAM 128 KB（SRAM1 80 KB + SRAM2 16 KB + CCM 32 KB） |
| IMU | LSM6DSO(X) ブレークアウト（ユニバーサルシールド実装） | 3軸加速度 + 3軸ジャイロ、I2C 接続 |
| モータ | DFRobot FIT0521 ×3 | 6 V ギヤード DC モータ、正交ホールエンコーダ 341.2 PPR（出力軸換算） |
| モータドライバ | Cytron MDD3A ×2 | 3 チャネル・デュアル DC モータドライバ、PWM/DIR 制御 |
| 電源 | NiMH 7.2 V | MDD3A モータ電源直結。5 V 系は MDD3A-A の 5VO のみから Nucleo E5V へ供給（MDD3A-B の 5VO は未接続）。全 GND 共通 |

## MCU リソース割当

| 機能 | ペリフェラル | ピン | Arduino 端子 | 備考 |
|---|---|---|---|---|
| ENC0 A/B | TIM2 CH1/CH2（エンコーダモード） | PA0 / PA1 | A0 / A1 | ホイール0（P0、+X 方向） |
| ENC1 A/B | TIM1 CH1/CH2（エンコーダモード） | PA8 / PA9 | D7 / D8 | ホイール1 |
| ENC2 A/B | TIM3 CH1/CH2（エンコーダモード） | PA6 / PA7 | D12 / D11 | ホイール2 |
| M0A（正転PWM） | TIM17 CH1 | PB5 | D4 | MDD3A-A M1A |
| M0B（逆転PWM） | TIM8 CH1N（相補出力） | PB3 | D3 | MDD3A-A M1B。M0A=D4 と隣接 |
| M1A（正転PWM） | TIM16 CH1 | PB4 | D5 | MDD3A-B M1A |
| M1B（逆転PWM） | TIM15 CH1 | PB14 | モルフォ CN10-28 | MDD3A-B M1B。M1A=CN10-27 と隣接 |
| M2A（正転PWM） | TIM4 CH1 | PB6 | D10 | MDD3A-B M2A |
| M2B（逆転PWM） | TIM8 CH2 | PC7 | D9 | MDD3A-B M2B。M2A=D10 と隣接 |
| I2C1 SCL/SDA | I2C1 | PB8 / PB9 | D15 / D14 | IMU 接続。Fast-mode Plus 1 MHz。アドレス 0x6B/0x6A を起動時に走査 |
| 非常停止（外部） | GPIO 入力（プルアップ、EXTI） | PC0 | A5 | 低レベル = 停止要求 |
| 非常停止（基板ボタン） | GPIO 入力（EXTI） | PC13 | B1 | ユーザボタン、押下 = 停止要求 |
| 状態表示 LED | GPIO 出力 | PA5 | D13 | Nucleo 緑 LED |
| 診断 UART | USART2 TX/RX | PA2 / PA3 | （ST-LINK VCP） | 115200 8N1、テレメトリ出力 |
| リンク UART | USART1 TX/RX | PC4 / PC5 | モルフォ CN10 | 115200 8N1、`uart_wireless_converter_esp32`（GPIO16 TX→PC5 RX、GPIO17 RX←PC4 TX）への BLE リンク |
| 制御タイムベース | TIM6 | — | — | 1 kHz 周期割込（内側タスク）。外側 200 Hz は 5 カウント分周 |

## タイミング要件

| タスク | 周期 | 根拠 |
|---|---|---|
| 外側タスク（推定 + LQI + モード） | 5 ms（200 Hz） | `p.controller.sampleTime = 0.005` |
| 内側タスク（車輪サーボ + duty） | 1 ms（1 kHz） | `p.controller.servoSampleTime = 0.001` |
| 輪速計測窓 | 5 ms | 1 ms 後退差分では量子化フリッカ ~18.5 rad/s が発生するため |

## 周辺 IC 仕様

### LSM6DSO(X)（IMU）

- I2C アドレス: 0x6B（SDO プルアップ）/ 0x6A（SDO 接地）。WHO_AM_I = 0x6C で照合して確定する。
- 加速度: ±4 g、ODR 833 Hz、感度 0.122 mg/LSB（1.19625e-3 m/s²/LSB）
- ジャイロ: ±2000 dps、ODR 833 Hz、感度 70 mdps/LSB（1.22173e-3 rad/s/LSB）
- FIFO: accel/gyro 同一 833 Hz batch、timestamp 各 slot、continuous mode。I2C1 は Fast-mode Plus 1 MHz とし、実機で波形とエラー率を確認する
- 内蔵デジタルフィルタ（#21、詳細は `detail_design/device/lsm6dso.md`）: accel は LPF2 を ODR/45（≒18.5 Hz カットオフ）、gyro は LPF1 を FTYPE=100（≒96.6 Hz）で有効化する。gyro は 49.4 Hz 設定で閉ループ回帰が悪化した実績から、回帰合格を確認した ≒100 Hz 相当とした。ODR は 833 Hz を維持する（1.667 kHz は制御・FIFO 排出との整合が取れず、カットオフ候補 ≒18.5/16.7 Hz がほぼ同等のため）。フィルタは `lsm6dso` ドライバの直接 I2C アクセスで設定・読み戻し検証し、整定待機後に FIFO batch を開始する。プリフィルタ波形の計測用に `config.enable_builtin_filters` で無効化できる。
- 加速度レンジ飽和の評価: NFR-06 の暫定振動レベルに対し、E2 床ピーク 1.5 m/s² が構造共振（Q≒14 想定）で機上 ≒21 m/s² まで増幅されても、重力 9.81 m/s²＋運動・自励成分を合わせた総和 ≒3.3 G で ±4 g レンジを下回る。余裕は 2 割弱と小さく、内蔵 LPF は AD 変換後のデジタル処理のため飽和対策にはならない。#20 の機上計測で実ピークを確認することが前提である。
- 出力は比力（specific force）。静止時は +1 g が鉛直上向きに観測される。
- 機体座標系: +X は P0 モータ方向、+Z は鉛直上向き（右ねじ系）。
  IMU 実装向きから機体軸への変換は `lsm6dso::config` の設定定数とする。
- 実機検証で確定した軸写像: 加速度・角速度ともセンサ軸は機体軸と一致し
  `accel_axis_map = I` / `gyro_axis_map = I`。
  （旧 `accel_axis_map = diag(-1,-1,-1)` は正位置で tilt=180°・裏返しで
  tilt=0° となる誤りと実機で判明し、単位写像へ修正した。）
  加速度は比力を出力するため、下げた側の軸成分は負・静置で +Z≈+1 g
  が正しい値。角速度はデータシートの規約（counterclockwise 正転で
  正出力）どおり、機体軸まわり右ねじ正転で正となる。
  再検証の結果、符号が異なる場合は各マップを修正する。

### FIT0521（モータ + エンコーダ）

- 定格 6 V、無負荷 210 rpm、ストール 3.2 A、エンコーダ電源 3.3 V
- エンコーダ分解能: 341.2 PPR（出力軸 1 回転あたり）。タイマの x4 デコードで得る生カウントとの換算係数は `countsPerRev` 定数に集約し、実機で確認する。
- devicetree の `st,counts-per-revolution` は Zephyr qdec ドライバが TIM ARR を算出するために使う値で、上記の分解能とは無関係。`encoder_counter` の int16 差分が折返しを正しく処理するには ARR+1 が 2^16 の倍数（`<65536>` 指定、ARR=0xFFFF）が必須となる。

### MDD3A（モータドライバ）

- 制御方式: MxA/MxB は CW/CCW 2入力（H,L=正転 / L,H=逆転 / 同値=停止）で、
  両方とも PWM 駆動とする。正転は MxA、逆転は MxB を PWM し、オフ期間は
  両入力 L のブレーキとなる（詳細は `detail_design/device/mdd3a_motor.md`）
- ロジック: 3.3 V 対応。モータ電源はバッテリ直結 7.2 V。
- 連続トルク上限、デューティ上限 0.8333 はソフト定数側で強制する。

## 未確定事項

- エンコーダの生カウント/回転（x4 デコード込み）: 実機で 1 回転分のカウントを測り `countsPerRev` を確定する。
- IMU 軸写像は `accel_axis_map = I` / `gyro_axis_map = I` で確定済み
  （再検証で不一致が出た場合は修正する）。
- 5 V 系の実測電流: 200 mA 予算に対して起動後に実測する。
