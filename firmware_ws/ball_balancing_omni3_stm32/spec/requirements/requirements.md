# 要件仕様書

`ball_balancing_omni3_stm32` ファームウェアの機能要求・非機能要求を ID 付きで管理する。正本となる制御・推定アルゴリズムは `matlab_ws/ball_balancing_omni3` の rev2 構成（`ballbotLqiControllerUpdateRev2.m` / `ballbotEstimatorStep.m` / `ballbotWheelServoDutyStep.m`）であり、ファームウェアはその挙動を `float`・組込み環境へ移植する。

## 機能要求

| ID | 要求 | 個別仕様 |
|---|---|---|
| FR-01 | IMU・輪速から姿勢・速度・ボール状態を推定する | [functional/FR-01.md](functional/FR-01.md) |
| FR-02 | エンコーダ変位から輪速を計測する | [functional/FR-02.md](functional/FR-02.md) |
| FR-03 | 200 Hz で LQI 姿勢トルク制御を実行する | [functional/FR-03.md](functional/FR-03.md) |
| FR-04 | 1 kHz で車輪サーボと PWM デューティ生成を実行する | [functional/FR-04.md](functional/FR-04.md) |
| FR-05 | 制御モード遷移と安全監視を行う | [functional/FR-05.md](functional/FR-05.md) |
| FR-06 | 非常停止入力でモータを即時遮断する | [functional/FR-06.md](functional/FR-06.md) |
| FR-07 | 移動指令（速度・ヨーレート）を生成・適用する | [functional/FR-07.md](functional/FR-07.md) |
| FR-08 | 診断情報を UART で出力する | [functional/FR-08.md](functional/FR-08.md) |
| FR-09 | USART1 でロボットリンクプロトコルを受付・応答する | [functional/FR-09.md](functional/FR-09.md) |
| FR-10 | 目標位置への位置制御を行う | [functional/FR-10.md](functional/FR-10.md) |
| FR-11 | 自己位置・ログをプロトコルイベントとして送出する | [functional/FR-11.md](functional/FR-11.md) |
| FR-12 | アプリ指示で待機 ⇔ 動作中を遷移しモータ駆動を管理する | [functional/FR-12.md](functional/FR-12.md) |
| FR-13 | IMU キャリブレーション（ジャイロバイアス）と初期位置設定をリンク経由で行う | [functional/FR-13.md](functional/FR-13.md) |
| FR-14 | 購読イベントを周期バッチでまとめて送出する | [functional/FR-14.md](functional/FR-14.md) |
| FR-15 | 動作パラメータをメインフラッシュへ不揮発保存する | [functional/FR-15.md](functional/FR-15.md) |
| FR-16 | 車輪ごとの駆動不感帯補償を wheel_servo へ適用する | [functional/FR-16.md](functional/FR-16.md) |
| FR-17 | パラメータ取得・設定と不感帯掃引同定をリンク経由で提供する | [functional/FR-17.md](functional/FR-17.md) |
| FR-18 | IMU・エンコーダの生データをプロトコルイベントとして送出する | [functional/FR-18.md](functional/FR-18.md) |
| FR-19 | IMU FIFO から加速度・角速度の全サンプルを取得する | [functional/FR-19.md](functional/FR-19.md) |
| FR-20 | IMU 全サンプルと制御コンテキストを 4 s キャプチャし UART ダンプする | [functional/FR-20.md](functional/FR-20.md) |

## 非機能要求

| ID | 要求 | 個別仕様 |
|---|---|---|
| NFR-01 | 制御周期を厳守する | [nonfunctional/NFR-01.md](nonfunctional/NFR-01.md) |
| NFR-02 | 静的メモリ管理と計算量を守る | [nonfunctional/NFR-02.md](nonfunctional/NFR-02.md) |
| NFR-03 | 言語・アーキテクチャ規約を守る | [nonfunctional/NFR-03.md](nonfunctional/NFR-03.md) |
| NFR-04 | 静的解析を常時クリーンに保つ | [nonfunctional/NFR-04.md](nonfunctional/NFR-04.md) |
| NFR-05 | ビルド・デバッグを AI が自動実行できる | [nonfunctional/NFR-05.md](nonfunctional/NFR-05.md) |
| NFR-06 | 環境振動下で姿勢推定精度と倒立を維持する | [nonfunctional/NFR-06.md](nonfunctional/NFR-06.md) |
