# 実機での確認手順

macOSでは確認済みです。残りは次の2つです。

- **[Ubuntu](#ubuntu):** コードはあるが、最近の変更後に実機で動かしていない。動くことを確かめる。
- **[Windows](#windows):** 波形の取り込みがまだない。生データが取れるかを調べ、対応方法を決める。

どちらも、センサーをUSBでつなぎ、壁など0.5〜5 m先の物に向けて行います。

## Ubuntu

### 準備

```bash
cd asdt1-viewer
git fetch && git switch feature/macos-capture && git pull
uv sync
groups | grep dialout      # 何も出なければ: sudo usermod -aG dialout $USER して再ログイン
mkdir -p ~/captures/test
```

ソニーのSDKは不要になりました。前に置いたものは残っていても影響しません。

### 必ずやること

- [ ] **1. 接続**

  ```bash
  uv run python viewer/asdt1_mode.py --show
  ```

  `mode: UVC Hist`、`range mode: 30mstd`、`cdc port: /dev/ttyACM*`、`uvc node: /dev/video*` と出る。
  `CDC` と出たら `uv run python viewer/asdt1_mode.py hist` で切り替える。

- [ ] **2. 録画と自動判定**（最重要）

  ```bash
  uv run python viewer/asdt1_waveform_viewer.py --record --record-seconds 10 --record-dir ~/captures/test
  uv run python tests/check_rec.py $(ls -t ~/captures/test/*.rec | head -1)
  ```

  約300フレームで `0 dropped`、判定は `all OK` になる。

- [ ] **3. 画面操作と録画中の欠落**

  ```bash
  uv run python viewer/asdt1_waveform_viewer.py --record-dir ~/captures/test
  ```

  左下に `30 fps` と出て、セルをクリックすると波形が変わる。`r` で録画を始め、ウィンドウを
  動かしたり大きさを変えたりしてから `r` で止め、`q` で閉じる。もう一度 `check_rec.py` にかける。
  Linuxでは取り込みと描画が同じスレッドなので、ここで `frames` がNGになる可能性がある。

- [ ] **4. 測定間隔**

  ```bash
  uv run python viewer/asdt1_waveform_viewer.py --interval -3    # 8 fps
  uv run python viewer/asdt1_waveform_viewer.py                  # 30 fpsに戻る
  ```

- [ ] **5. 自動変換**

  ```bash
  uv run python viewer/asdt1_waveform_viewer.py --record --record-seconds 5 --record-dir ~/captures/test --convert
  ```

  `verified ... removed ...` と出て、`.b2` だけが残る。

- [ ] **6. 以前の `.rec`**（残っていれば）

  ```bash
  uv run python tests/check_rec.py 古い.rec
  uv run python viewer/asdt1_replay.py 古い.rec
  ```

  `IMU` 以外がOKで、再生できる。古い録画にはIMUが入っていないことがあり、そのNGは問題ない。

### 使う予定があればやること

- [ ] **7. 点群モード**

  ```bash
  uv run python viewer/asdt1_mode.py cdc
  uv run python viewer/asdt1_simple_viewer.py      # ポートが違うときは --port /dev/ttyACM1 など
  uv run python viewer/asdt1_mode.py hist          # 必ず戻す
  ```

- [ ] **8. 20Mモード**

  ```bash
  uv run python -c "import serial,time; s=serial.Serial('/dev/ttyACM0',timeout=1); s.write(b'flmode 20m\r'); time.sleep(.5); print(s.read(200)); s.write(b'reboot\r'); time.sleep(.5)"
  sleep 10
  uv run python viewer/asdt1_waveform_viewer.py --record --record-seconds 10 --record-dir ~/captures/test
  uv run python tests/check_rec.py $(ls -t ~/captures/test/*.rec | head -1)
  ```

  起動時に `banks=24` と出て、判定が `all OK` になる。
  終わったら、同じ1行目の `20m` を `30mstd` に変えて実行し、**必ず戻す**。

- [ ] **9. 長時間の録画**（5分で約3.7 GB）

  ```bash
  uv run python viewer/asdt1_waveform_viewer.py --record --record-seconds 300 --record-dir ~/captures/test
  uv run python tests/check_rec.py $(ls -t ~/captures/test/*.rec | head -1)
  ```

### うまくいかないとき

| 症状 | 見るところ |
|---|---|
| `cdc port: -` | `dialout` グループ、`ls /dev/ttyACM*` |
| `uvc node: -` | `video` グループ、`udevadm info -n /dev/video0` に `054c` と `0fc4` があるか |
| `raw data` がNG | 映像が変換されている。OpenCVの版（`uv pip list`）を控える |
| `frames` がNG | 手順2でもNGか、手順3だけか。USBポートとハブの有無 |
| `first bin` か `histogram distance` がNG | 出力をそのまま控える。デコードの問題 |

終わったら `~/captures/test` は消してよい。

## Windows

波形のライブ表示と録画はまだ動きません。`asdt1_waveform_viewer.py` が
`No AS-DT1 UVC node` で止まるのは正常です。

### 準備

PowerShellで実行します。

```powershell
winget install --id Git.Git -e
winget install --id astral-sh.uv -e
# ここでPowerShellを開き直す
git clone -b feature/macos-capture https://github.com/Ofurosuki/asdt1-viewer.git
cd asdt1-viewer
uv sync
```

- 設定 > プライバシーとセキュリティ > カメラ で、デスクトップアプリのアクセスを許可する。
- カメラを使うほかのアプリ（Zoom、Teamsなど）を閉じる。
- UbuntuかMacで録った `.rec` を1つコピーしておく（手順4で使う）。

### やること

- [ ] **1. 接続**

  ```powershell
  uv run python viewer/asdt1_mode.py --show
  ```

  `mode: UVC Hist` と `cdc port: COM*` が出る。`uvc node: -` は今は正常。
  `CDC` と出たら `uv run python viewer/asdt1_mode.py hist` で切り替える。

- [ ] **2. 生データが取れるかの調査**（最重要）

  ```powershell
  uv run python tests/windows_probe.py
  ```

  全カメラを3通りの方法で開くので、1分ほどかかる。**出力を全部保存する。**

- [ ] **3. 取れたデータの判定**（手順2で `RAW` と出た方法すべて）

  ```powershell
  uv run python tests/check_rec.py probe_default.rec
  ```

  `IMU` の `-` は正常（この調査ではIMUを録らない）。

- [ ] **4. 再生と変換**

  ```powershell
  uv run python viewer/asdt1_replay.py コピーした.rec
  uv run python viewer/asdt1_replay.py コピーした.rec --b2nd out.b2
  ```

- [ ] **5. モード切替と点群**

  ```powershell
  uv run python viewer/asdt1_mode.py cdc
  uv run python viewer/asdt1_simple_viewer.py --port COM3    # 番号は手順1で出たもの
  uv run python viewer/asdt1_mode.py hist                    # 必ず戻す
  ```

### 結果から決まること

| 調査の結果 | 対応 |
|---|---|
| どれかが `RAW` で、判定もOK | その方法で取り込みを足す。小さな変更で済む |
| `RAW` だが約2 fps | 測定間隔の設定が効いていない。macOSと同じくシリアルの `fsync` で設定する |
| `RAW` だが `frames` がNG | 取り込みを専用スレッドに分ける |
| すべて `NOT RAW` | OpenCVは使えない。WindowsのAPIを直接使う必要があり、作業は大きくなる |
| `no AS-DT1 found` | カメラの許可、ほかのアプリ、HISTモードかどうかを確認してやり直す |
| `time.monotonic resolution` が約0.016 | 録画の時刻用に、細かい時計へ替える |

持ち帰るもの: 手順2の出力、手順3の判定、手順4と5で出たエラー。
