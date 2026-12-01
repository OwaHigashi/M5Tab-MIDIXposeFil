# M5Tab-MIDIXposeFil

M5Stack Tab5 (ESP32-P4) を母艦にした MIDI ライブパフォーマンス機。
従来の M5Core2 版 [M5Core2-MIDIXposeFilBT](../M5Core2-MIDIXposeFilBT/) を Tab5 の 1280×720 大画面とタッチ操作に合わせて作り直し、`SRC 音源切替` / `SMF プレーヤー` / `MP3 プレーヤー` を統合した 3 アプリ構成にしている。

起動時に "**OWAMIDICON-Tab**" のスプラッシュロゴを 3 秒表示してからアプリ画面に入る。

```
┌──────────┬──────────┬──────────┐
│  XPOSE   │   MSG    │   PLAY   │   ← 大メニュー (アプリ — ヘッダ右側)
├──────────┼──────────┼──────────┤
│  DIR.    │  FILTER  │   SRC    │
│  KEY     │  MAPPER  │   SMF    │
│  INST.   │  BYPASS/ │   MP3    │
│  SEQ.    │  ACTIVE  │          │
└──────────┴──────────┴──────────┘
```

ヘッダ左の本体タイトルは選択中のアプリ/モードに合わせて自動で変わる:

| 選択 | タイトル |
|---|---|
| XPOSE 全モード | `MIDI Transposer` |
| MSG / FILTER | `MIDI Filter` |
| MSG / MAPPER | `MIDI Mapper` |
| PLAY / SRC | `Sound Source` |
| PLAY / SMF | `SMF Player` |
| PLAY / MP3 | `MP3 Player` |

ヘッダ右側はアプリ切替タブ (`XPOSE` / `MSG` / `PLAY`) の右に、`BASE` (転調基準ピッカー) → `CONF` (`/config.json` エディタ) → `MIX` (入力ソース選択 USB/MIDIIN/MIX) の順でボタンが並び、最右端に状態表示 (`K +n` 転調値 / `PLAY MM:SS` 経過時間) が右寄せで載る。最も視線が集まる現在値が常に画面右端という配置にしている。`BASE` / `CONF` を開いている間は `XPOSE` 等のアプリタブのハイライトは解除され、現在のオーバーレイのボタンだけがアクティブ表示になる。ツールバー (2 段目) は各アプリのサブモードタブ + トランスポート/補助ボタン専用で、横幅を有効に使えるレイアウトにしてある。

画面最上端の中央〜右には **MIDI アクティビティ・インジケータ**として 2 本の細い縞 (青 = MIDI IN、赤 = MIDI OUT) が並んでいて、メッセージが流れたときにだけ 120 ms ほど明るく光る。`0xF8` (Clock) / `0xFE` (Active Sense) のハートビートは無視するので、演奏が止まれば縞も止まる。数値カウンタは画面には載せず、`STATUS` USB シリアル応答の `midi_in` / `midi_out` (生バイト数) と `midi_in_real` / `midi_out_real` (ハートビート除外) で照会できる。

メインスケッチは [`M5Tab-MIDIXposeFil.ino`](./M5Tab-MIDIXposeFil.ino)。

---

## 機能概要

### 1. XPOSE — 転調

入力された MIDI Note On / Note Off を半音単位でずらして出力する。4 つの操作モードを場面で使い分ける。

| サブモード | 用途 |
|---|---|
| **DIR.** (DIRECT)  | 12 ボタンの直接選択。-5..+6 / 0..+11 / -11..0 のレンジ切替 |
| **KEY**            | メジャー / マイナー鍵盤からキー指定で転調値を決定。ツールバーの方向ボタンで `NORM` (長調は下=to C、短調は上=to Am) → `UP` (両方上へ) → `DOWN` (両方下へ) を巡回 |
| **INST.** (INSTANT)| 0 / ±1 / ±2 / ±3 / ±5 をワンタップで呼び出す |
| **SEQ.** (SEQUENCE)| 16 パターン × 6 ステップの転調列を切替再生 (SD 保存) |

### 2. MSG — MIDI フィルタ / マッパ

転調処理の前段に「不要な MIDI を遮断する FILTER」「MIDI を別メッセージに書き換える MAPPER」を入れている。

```
MIDI IN → FILTER → MAPPER → Transpose → MIDI OUT
```

`FILTER` と `MAPPER` はそれぞれ独立に `BYPASS` ⇄ `ACTIVE` を切り替えられる。両方 BYPASS にすれば素通しの低遅延転調だけが残る。

#### FILTER

条件にマッチした MIDI メッセージを破棄する。1 ルールあたり次を指定する:

- `EN/DIS` (個別有効化)
- `Type` (NoteOff / NoteOn / KeyPrs / PrgChg / CtrlChg / ChPrs / Bend / SysEx / MTC / SongPos / SongSel / TuneReq / Clock / Start / Cont / Stop / ActSn / Reset / AnyMsg)
- `Ch` (`ALL` / `Ch1..Ch16`)

`Type = AnyMsg` は全チャンネルメッセージ (NoteOn/Off, CC, PrgChg, Bend, Pressure) にマッチする疑似 Type。`Ch` と組み合わせると「そのチャンネルを丸ごと遮断」できる。

#### MAPPER

リスト先頭から順に評価し、最初にマッチした 1 ルールだけが適用される。Tab5 版では **SOURCE と DESTINATION を左右並列で同時表示** していて、PG1/PG2 切替操作は不要。

| 項目 | 意味 |
|---|---|
| `Type`        | メッセージ種別 (SOURCE 側は `AnyMsg` = 全チャンネルメッセージも選択可) |
| `Ch`          | チャンネル (送信側は `KEEP` で「元のまま」) |
| `Data1`       | 1 バイト目の値 (`ANY`/`KEEP` で「条件不問」「元のまま」)。番号に対応する名前を自動表示: CtrlChg → 縮約 CC 名 (`64 Damper` / `66 Sost` / `67 Soft` / `7 Vol` など、cycler の 2 行目に表示)、NoteOn/NoteOff/KeyPrs → 音名 (`60` → `C4`)、PrgChg → GM 音色名を列キャプションにフル表示 (`Prg 24: Acoustic Guitar Nylon`、Ch が Ch10 固定ならドラムキット名)。キーパッド直接入力中も入力値に対応する名前がライブ表示される |
| `Min` / `Max` | 値レンジ。`Min/Max` を別レンジにすればスケーリング。**DESTINATION 側は `Min > Max` の逆転レンジも可** (値の反転) |

#### MAPPER の定番レシピ

- **ペダル極性の反転** — サスティン (ダンパー) ペダル等の Up/Down が逆になっているキーボード対策。
  `SOURCE: CtrlChg / Ch ALL / Data1 64 / Min 0 / Max 127` → `DESTINATION: CtrlChg / Ch KEEP / Data1 KEEP / Min 127 / Max 0`。
  DESTINATION の `Min > Max` 逆転レンジで値が `v → 127 − v` に反転される。Data1 を変えれば Soft (67) / Sostenuto (66) など他のペダル CC にも同様に使える。
- **チャンネル振り替え** — あるチャンネルに届く信号を丸ごと別チャンネルへ回す。
  `SOURCE: Type AnyMsg / Ch <元 Ch>` → `DESTINATION: Ch <先 Ch>`。
  `AnyMsg` を選ぶと DESTINATION は `Ch` 以外が `KEEP` 固定になり、メッセージ内容 (Note / CC / PrgChg / Bend …) はそのまま、チャンネルニブルだけが書き換わる。`SOURCE Ch = ALL` なら全チャンネルを 1 チャンネルへ集約。

### 3. PLAY — 再生 / 音源切替

| サブモード | 用途 |
|---|---|
| **SRC** (Sound Source) | M5 Unit MIDI (SAM2695) GM 音源のプログラム / Volume / Pitch Bend / Sustain をチャンネル別に設定。GM 128 音色 + Drum Kit 9 種から選択 |
| **SMF** | SD 上の `/smf/**/*.mid` を再生。PREV / PLAY / NEXT / LOOP ON/OFF |
| **MP3** | SD 上の `/mp3/**/*.mp3` を内蔵スピーカで再生。PREV / PLAY / NEXT / VOL± |

SMF / MP3 は転調回路を通らない (素のデータをそのまま再生)。再生中はヘッダ右に `PLAY MM:SS` で経過時間が出る (SMF は 200 ms 周期、MP3 は 500 ms 周期で更新)。

#### SMF / MP3 プレイリスト UI

両モード共通の曲選択リスト仕様:

- 各行は **FONT_SMALL × 44 px lineH** の大きめタッチターゲット。指で押し間違えにくい。
- リスト右上に **4 つのページング・ボタン** (右寄せ、高さ 64 px): `▲▲` (140 px、ページ上送り) / `▲` (90 px、1 行上) / `▼` (90 px、1 行下) / `▼▼` (140 px、ページ下送り)。`▲▲` / `▼▼` の中の二重三角は **横並び** で描画され、単発ボタンと一目で区別が付く。1 ページ送りは `visible − 1` 行。
- **自然順ソート (case-insensitive)**: `0_song.mid` → `1_song.mid` → `2_song.mid` → `10_song.mid` の順。ファイル名先頭の数字も数値として比較するので、桁数違いでも期待通りに並ぶ。
- **サブフォルダ対応**: `/smf` または `/mp3` の直下・配下にサブディレクトリがあれば `[フォルダ名]` 形式 (シアン色) でリストに混ざる。タップで降り、親に戻るときは先頭の `[..]` 行をタップ。並び順は `[..]` → サブフォルダ群 → ファイル群、それぞれ自然順。
- **1 フォルダあたり最大 1024 ファイル**。プレイリストバッファは PSRAM に動的確保 (初回スキャン時)。フォルダ移動のたびに **そのフォルダだけ** を再スキャンする方式で、サブツリー全体を舐めることはしない。内部 DRAM は消費しない。
- PREV / NEXT トランスポート (ヘッダ下のツールバー) は `[..]` やサブフォルダ entry を自動でスキップし、ファイルだけを循環。
- 隠しファイル / ドット始まり (`.DS_Store` 等) は無視。

#### SRC — 音源切替モード (PLAY のデフォルト)

転調パイプライン (FILTER → MAPPER → Transpose → 出力) と並行して動作し、M5 Unit MIDI の GM 音色を切替えるためのライブ操作画面。受信中の MIDI は通常通り転調されて出力される (鍵盤で演奏しながら音色を選べる)。

レイアウト:

```
┌── Toolbar ─────────────────────────────────────────────────────┐
│  [SRC] [SMF] [MP3]  ... [GMRST] [GSRST] [INIT] [AUTO]          │
├────────────────────────────────────────────────────────────────┤
│  [01][02][03][04][05][06][07][08][09][10][11][12]...[16]       │ ← Ch ストリップ
│                                                                 │
│  [PRG-]      PRG:001  Grand Piano 1            [PRG+]          │ ← タップで全画面ピッカー
│                                                                 │
│  ┌── ピアノロール (active ch のみ、3秒ウィンドウ、12色) ──┐    │
│  │       │                                                │     │
│  │   ╿╿  │   ╿                                            │     │
│  │   ││  │   │                                            │     │
│  └──────────────────────────────────────────────────────────┘   │
│  ╞══════ 88 鍵盤 (押下中の鍵が音名カラーで点灯) ═════════╡    │
├────────────────────────────────────────────────────────────────┤
│  [V-] VOL:100 [V+]  [PB-] PB:+0 [PB+]  [SUS ON/OFF]            │ ← navArea
└────────────────────────────────────────────────────────────────┘
```

| 操作 | 動作 |
|---|---|
| Ch セルタップ | アクティブチャンネル変更。同時に `AUTO OFF` (手動操作で自動追従を解除) |
| `AUTO` ボタン | 受信 MIDI の Ch でアクティブセルを自動移動するモード ON/OFF (色で状態表示) |
| Ch10 選択 | ピッカーが GM Drum Kit (Standard/Room/Power/Electronic/TR-808/Jazz/Brush/Orchestra/SoundFX) に切替 |
| **PRG 名バナーをタップ** | 全画面 Instrument Picker を開く (4×8 = 32 cell × 4 ページで全 128 音色) |
| `PRG-` / `PRG+` | 1 つずつカタログ送り (細かい調整用) |
| `V-` / `V+` | CC#7 (Channel Volume) を ±4 |
| `PB-` / `PB+` | Pitch Bend を ±512 (中心 8192) |
| `SUS ON/OFF` | CC#64 (Sustain Pedal) トグル |
| `GMRST` | `F0 7E 7F 09 01 F7` (Universal Non-Realtime GM System On) を送信し全 ch 状態を初期化 |
| `GSRST` | Roland GS Reset SysEx を送信し全 ch 状態を初期化 |
| `INIT` | All Notes Off + GS Reset + CC#121 (Reset All Controllers) で完全リセット (パニックボタン) |

**音名カラー (12 ピッチクラス)**: ピアノロールのバーと、点灯中の鍵盤キーは音名 (C/C#/D/.../B) ごとに HSV 色相 0°/30°/60°/.../330° の 12 色で塗り分ける。**オクターブ違いは同じ色** なので、和音の構成音が一目で分かる。

**ピアノロール**: アクティブ ch の Note On/Off を 3 秒ウィンドウで縦軸スクロール表示。下端 = 現在、上方向 = 過去。バーの x 座標は下の 88 鍵盤と完全にカラム整列するので、どの鍵がいつ押されたかが視覚的に判る。

**ヘッダ右** にはアクティブ Ch と現在の Program 番号 (`CH:nn` / `PRG:nnn` または `DRUM:nnn`) が小フォントで表示される。`AUTO ON` 中は緑、手動指定中はオレンジで色分け。

**永続化**: 選択値は CONFIG SAVE で `/config.json` に保存され、再起動時にアクティブ Ch / Program / Volume が復元される。

#### Instrument Picker (全画面オーバーレイ)

PRG 名バナーをタップで開く。レイアウト:

- ヘッダ: `GM Instruments — Ch01  (page 1/4)` (Ch10 では `Drum Kits — Ch10  (page 1/1)`)
- 4 列 × 8 行 = 32 cell/page、現在選択中の音色がハイライト
- 開いたとき自動的に現在のセルがあるページにジャンプ
- フッター: `< PAGE` / `PAGE >` / `CLOSE`(赤)
- セルタップ → 即 Program Change 送信 → 自動で閉じる

---

## ハードウェア

| 項目 | 値 |
|---|---|
| ボード | M5Stack Tab5 (ESP32-P4 + ESP32-C6) |
| 画面 | 1280 × 720 静電容量タッチ |
| MIDI I/O | PortA を UART に転用 (RX = G54, TX = G53, 31250 bps) |
| ストレージ | microSD (SPI: SCK=43, MOSI=44, MISO=39, CS=42) |

Tab5 単体では Bluetooth フットペダルに接続できない (無線は ESP32-C6 で **BLE 専用**、Classic HID のペダルとはペアリング不能。BLE HID 経路は安定性問題で削除済み)。転調の prev/next は画面下端の PREV / NEXT ボタン、下記の **Core2 経由ペダル中継**、または **USB ハブ経由の USB フットペダル** で操作する。

### Core2 ペダルブリッジ経由のフットペダル (2026-10-11)

専用スケッチ [`../M5Core2-PedalBridge`](../M5Core2-PedalBridge/) (M5Stack Core2 + necobit M5 MIDI Module2) が Bluetooth Classic ペダルを掴み、踏み込みを DIN MIDI OUT から Control Change として送る。Tab5 がそれを受けて転調値を PREV / NEXT と同じように 1 段動かす。ブリッジは MIDI IN → OUT のソフト THRU も持つので、DIN 鍵盤を直列に挟める。

```
[BT ペダル] ~~BT~~ [Core2 PedalBridge] --DIN--> [Tab5 Unit MIDI IN] → 音源
                      ↑ MIDI IN (任意)              ↑
               [DIN 鍵盤] ─ソフト THRU─┘   [USB 鍵盤] ─USB-MIDI─┘ (入力ソース MIX)
```

- 中継メッセージ: **Ch16 / CC#80 = PREV、CC#81 = NEXT** (値 127 = 踏み込み、0 = 離し)。Tab5 は FILTER / MAPPER より前でこの CC を消費し、音源へは流さない。踏み込み (値 ≥ 64) だけに反応する。
- Tab5 側設定 (`/config.json` / CONFIG エディタ 6 ページ目): `PedalRelay` (ON/OFF、default ON) / `PedalRelayChannel` (1..16、default 16) / `PedalPrevCC` (default 80) / `PedalNextCC` (default 81)。`STATUS` 応答に `pedal_relay= ch= prev_cc= next_cc=` が出る。
- Tab5 の入力ソースは `MIDIIN` または `MIX` にしておくこと (`USBIN` 単独だと DIN から来る中継 CC を読まない)。
- 踏み込みは MIDI タスクで検出し、転調の適用と画面更新は UI スレッドで行う。XPOSE 以外の画面 (MSG / PLAY) を表示中でも転調値は動く (画面は戻ったときに反映)。
- ペダル無しの疎通確認はブリッジの `C` ボタン (短押し NEXT / 長押し PREV) か USB シリアル `PEDAL NEXT|PREV`。Tab5 側では `STATUS` の `midi_in_real` が 1 押しあたり 6 (踏 3 + 離 3) 増える。
- `M5Core2-MIDIXposeFilBT` (転調機としての Core2) 側には変更を入れていない。

### USB ハブ経由の USB フットペダル (2026-10-14、2 台対応 2026-12-02)

Tab5 の USB-A にハブを挿すと、USB MIDI キーボードと USB フットペダル (HID キーボードとしてカーソルキーを送るもの) を同時に使える。ペダルは **2 台まで** (左ペダル L / 右ペダル R)。

```
[USB 鍵盤]   ──┐
[左ペダル L] ──┼─ [USB ハブ] ── [Tab5 USB-A]
[右ペダル R] ──┘
```

- **ハブを通すための仕掛け**: arduino-esp32 3.3.8 (IDF 5.5) のハブドライバには Transaction Translator が無く、High Speed でリンクしたハブ配下の FS/LS デバイスは拒否される。本機が扱うデバイス (MIDI 鍵盤・HID ペダル) はどれも FS/LS なので、ルートポートを Full Speed 固定 (`USB_ROOT_FORCE_FS`、DWC2 の `HCFG.FSLSSupp`) にして USB 2.0 ハブを FS で動かしている。`0` にすると従来どおり HS 対応に戻る (その場合ハブ配下は動かない)。
- 同時に掴むのは **MIDI デバイス 1 台 + HID キーボード 2 台**。HID はインターフェースプロトコルが「キーボード」のものだけを掴む (ブートサブクラスがあれば優先)。マウスやベンダー定義のインターフェースは無視する。
- 1 台のペダルにスイッチが 3 つあり、左から **L1 L2 L3** (左ペダル) / **R1 R2 R3** (右ペダル) と呼ぶ。スイッチ番号はペダルが送るキーで決まる: `←` / `PageUp` = 1、`→` / `PageDown` = 2、`↑` = 3。2 台とも同じ設定 (`←` `→` `↑`) にしておく。踏んだ瞬間 (key-down) に反応する (SEQ の R3 だけ例外、後述)。
- **L / R の決め方**: ペダルが 1 台だけなら、どのポートに挿しても **L**。2 台のときは、どちらのペダルから来たキーかを USB 機器単位で区別し、**ハブのポート番号が小さい方を L** とする。逆になっていたら CONFIG の `PedalSwapLR` を ON にする (またはケーブルを挿し替える)。確かめ方: DIR モードで左ペダルの一番左 (L1) を踏んで、値が下がれば正しい。
- 2026-10-14 に Kinesis の 3 連フットペダル (VID:PID `29EA:0100`、左 / 右 / 上) + USB MIDI 鍵盤 + ハブの組み合わせで 1 台構成の動作を確認。2026-12-02 に 2 台構成 (L + R) も実機で動作を確認。
- `STATUS` 応答に `usb_hid=` (接続状態) / `hid_pedals=` (接続台数) / `pedal_dual=` (2 台構成か) / `pedal_swap=` / `hid_l_port=` `hid_r_port=` (L / R のハブポート番号、無しは −1) / `pedal_last=` (最後に処理したスイッチ、例 `R2`) / `hid_keys=` (受信したキー押下数) / `hid_last=` (最後のキーの HID Usage) が出る。割り当て外のキーを送るペダルは `hid_last` で正体が分かる。

#### 予約 (赤枠) の考え方

1 段ずつ転調していては間に合わない場面のために、次の転調先を**赤枠**で予約しておき、一気に飛ぶ。今の転調値は**緑**。

- 赤枠の項目へ飛ぶと、そこが緑になり、**元の緑だった項目が赤枠になる**。もう一度飛べば元に戻る (2 つのキーの A/B 切替)。元の値が「項目」に無い (例: KEY 鍵盤で選んだ −9) ときは、赤枠は新しい緑の項目に重なる。
- 「項目」は DIRECT の 12 ボタン / SEQUENCE のステップ。KEY と INSTANT は −5..+6 の値で、KEY は対応する鍵盤に、INSTANT は該当する値のボタンがあるときだけ赤枠が出る (ヘッダの `>> +n` は常に出る)。
- 予約中はヘッダ右端の `K +n` の上に、予約先が赤字で `>> +n` と出る。
- L3 を **3 秒以上踏み続ける**と赤枠が消えて通常に戻る。L3 は**踏んだ瞬間**に転調する (離したときではない)。そのため長押しで抜けるとき、赤枠が緑と違う位置にあれば踏んだ瞬間にそこへ転調してから赤枠が消える。

#### ペダル 1 台 (L だけ)

| 状態 | L1 | L2 | L3 |
|---|---|---|---|
| 通常 | 1 段 PREV (下げる) | 1 段 NEXT (上げる) | 赤枠を出す (現在の項目に) |
| 赤枠あり | 赤枠を PREV へ (転調しない) | 赤枠を NEXT へ (転調しない) | 赤枠へ転調 (緑と赤が入れ替わる) |

SEQ でも同じ (項目 = ステップ)。

#### ペダル 2 台 (L + R) — DIR / KEY / INST

| スイッチ | 動作 |
|---|---|
| L1 | 1 段 PREV (下げる)。赤枠の有無に関係なく即転調、赤枠はそのまま |
| R1 | 1 段 NEXT (上げる)。同上 |
| L2 | 赤枠 (次の予約) を PREV へ。赤枠が無ければ出して、現在の 1 つ PREV に置く |
| R2 | 赤枠を NEXT へ。同上 |
| L3 | 赤枠へ転調 (緑と赤が入れ替わる)。赤枠が無ければ現在の項目に出す。3 秒長押しで赤枠解除 |
| R3 | モード切替 DIR → KEY → INST → SEQ → DIR |

#### ペダル 2 台 — SEQ

| スイッチ | 動作 |
|---|---|
| L1 / L2 | ステップを左 / 右へ (即転調) |
| R1 / R2 | 今のステップの値を上げる / 下げる (即転調) |
| L3 / R3 | パターンを左 / 右へ (ステップ 1 から) |
| R3 を 3 秒長押し | パターンは変えずに SEQ を抜けて DIR へ |

- SEQ では赤枠を使わない (赤枠があるまま SEQ に入ったり、SEQ 中に右ペダルを挿したりすると赤枠は消える)。
- R3 は長押しと区別するため、**離したとき**にパターンを送る。
- R1 / R2 で変えた値はタッチの ▲▼ と同じくメモリ上だけ。残すときは SAVE。

#### 共通

- R3 のモード切替は、タッチのタブ切替と違って All Notes Off を送らない (押さえている音は元の転調量で Note Off されるので、切れずに残る)。SEQ に入ると今のステップの値へ転調するのはタブ切替と同じ。
- モード切替やオーバーレイ (CONFIG / BASE) を挟むと、赤枠は現在の項目に戻る。オーバーレイ表示中は R3 は効かない。
- XPOSE 以外 (MSG / PLAY) を表示中もペダルは転調状態を動かす (画面は XPOSE に戻ったときに反映)。
- Core2 中継の PREV / NEXT は、1 台構成の L1 / L2 と同じ扱い (赤枠があれば赤枠の移動)。
- `STATUS` 応答の `presel=` / `presel_idx=` / `seq_pattern=` / `seq_step=` で状態を確認できる。ペダル無しでも USB シリアル `PEDAL L1|L2|L3|R1|R2|R3 [LONG]` で同じ操作ができ (`LONG` = 3 秒長押し)、`PEDAL DUAL ON|OFF` で接続台数に関係なく 2 台構成 / 1 台構成の割り当てに固定できる (`AUTO` で接続台数に従う状態に戻す)。旧コマンド `PEDAL PREV|NEXT|SELECT` も 1 台構成の意味のまま使える (`EXIT` は赤枠を消すだけ)。

---

## ライブラリ

`sketch.yaml`:

```yaml
default_fqbn: esp32:esp32:m5stack_tab5
libraries:
  - M5Unified (0.2.13)
  - M5GFX (0.2.20)
  - SdFat (2.2.2)
  - ESP8266Audio (1.9.9)
```

esp32-core 3.3.8 には `BOARD_SDMMC_POWER_CHANNEL` が未定義の問題があるので、コンパイルは付属の [`build.cmd`](./build.cmd) (Git Bash なら [`build.sh`](./build.sh)) を経由する (`-DBOARD_SDMMC_POWER_CHANNEL=4` を注入)。引数なしで実行するとコンパイル後に [`comports.ps1`](./comports.ps1) が今つながっている COM ポートの一覧 (推定デバイス / VID:PID / シリアル番号。Tab5 はシリアル番号 = MAC なので 2 台を見分けられる) を出すので、書き込み先の COM 番号はそこで確認できる。ポートは開かない (開くと Tab5 がリセットされる) ので、動作中の機体に影響しない。

```cmd
build.cmd
arduino-cli upload -p COM7 --fqbn esp32:esp32:m5stack_tab5 .
```

---

## ブート設定 `/config.json`

SD ルートに `/config.json` (ArduinoJson 形式) があると起動時に読まれて、デフォルトのアプリ / 転調値 / 入力ソース等が決まる。SD 未挿入・ファイル無し・パース失敗のいずれも組込のデフォルト動作にフォールバック。スキーマは M5Core2-MIDIXposeFilBTUM と完全に共通:

| キー | 値の例 / 意味 |
|---|---|
| `DefaultApp` | `Transpose` / `Play` / `SRC` / `SMF` / `MP3` / `Filter` / `Change` |
| `DefaultTransposeMode` | `DIRECT` / `KEY` / `INSTANT` / `SEQUENCE` |
| `InitialTranspose` | `TransposeBase` からのオフセット (整数) |
| `TransposeBase` | 転調基準 (整数, -12..+12) |
| `InitialAllNotesOff` / `InitialFilterBypass` / `InitialMapperBypass` | bool |
| `TransposeRange` | `0..11` / `-11..0` / `-5..6` |
| `MidiInputSource` | `USB` / `MIDIIN` / `MIX` (Tab5 で実際に切替) |
| `MajorUpperTranspose` / `ShowSplash` | bool |
| `StartupGSReset` | bool — 起動時に GS Reset SysEx を送るか (default `false`) |
| `SmfStartGSReset` | bool — SMF 再生開始時に GS Reset SysEx を送るか (default `true`) |
| `SrcInitChannel` | 1..16 — SRC 起動時のアクティブチャンネル (default `1`) |
| `SrcInitProgram` | 0..127 — SRC 起動時のプログラム番号 (default `0`) |
| `SrcInitVolume` | 0..127 — SRC 起動時の CC#7 Volume (default `100`) |
| `SrcAutoChannel` | bool — 受信 MIDI の Ch を自動追従 (default `true`) |
| `PedalRelay` | bool — Core2 からのペダル中継 CC を受け付ける (default `true`) |
| `PedalRelayChannel` | 1..16 — 中継 CC のチャンネル (default `16`) |
| `PedalPrevCC` / `PedalNextCC` | 0..127 — PREV / NEXT に割り当てる CC 番号 (default `80` / `81`) |
| `PedalSwapLR` | bool — USB ペダル 2 台の L / R を入れ替える (default `false` = ハブのポート番号が小さい方が L) |

設定は本体の **CONFIG エディタ** から編集 → SAVE / APPLY できる。

> **デフォルト挙動の変更 (2026-05-08)**: 起動時の GS Reset 送信は **デフォルトで OFF**。SAM2695 が前回の音色設定を保持しているとき、これを毎回ブートでクリアしないようにした。従来通り起動時にリセットしたい場合は CONFIG で `StartupGSRst: ON` に切替える。SMF 再生開始時のリセット (`SmfStartGSRst`) は従来通り ON のまま。

### 画面トリガ

- ヘッダ右の **CONF** ボタン (新, アプリタブの右隣 2 つめ) → `CONFIG_EDIT_MODE` を直接開く。フィールドをタップで巡回、**4 件 × 6 ページ** (合計 22 項目) + footer の SAVE / CANCEL / APPLY。`PAGE-` / `PAGE+` でページ間を往復。
- ヘッダ右の **BASE** ボタン (新, アプリタブの右隣 1 つめ) → `BASE_SET_MODE` (3 ページの転調基準ピッカー: -12..-1 / -5..+6 / +1..+12)。数字は `XPOSE/DIRECT` と同じ大きさ (FONT_HUGE) で **黄色**で表示し、選択中の値は緑バックの黒文字。`+6` → R / `-5` → L / `+1` → M / `-1` → M / `PAGE` で巡回 / `EXIT` で戻る。
- 旧来の長押しジェスチャ (BT ステータスラベル長押し → CONF、AOFF 長押し → BASE) も引き続き動作するフォールバック。
- いずれのオーバーレイ表示中も、ヘッダのアプリタブ / `MIX` / `AOFF` / `BASE` / `CONF` をタップすると一旦オーバーレイをキャンセルしてから当該操作を実行するので、ナビゲーションが詰まらない。

シリアルからは `MODE CONFIG` (`MODE CONFIG_EDIT`) / `MODE BASE` (`MODE BASE_SET`) でも入れる。

## USB シリアルコマンド

PC から本体を遠隔操作できる (115200 bps、改行 LF / CRLF)。

| コマンド | 動作 |
|---|---|
| `HELP` | コマンド一覧 |
| `STATUS` | アプリ / モード / 転調値 / `aoff=` (AOFF 状態) / FILTER・MAPPER 状態 / `midi_in`・`midi_out` (生バイト数) / `midi_in_real`・`midi_out_real` (ハートビート除外) / USB 診断カウンタ (`usb_drop` `usb_resub_fail` `usb_xfer_err` `usb_xfer_last` `usb_mounts`) / ペダル・HID 状態を 1 行で返す |
| `REDRAW` | 画面再描画 |
| `INFO SCREEN` | 画面サイズを返す |
| `BUTTON A\|B\|C [LONG]` | 物理ボタン疑似操作 (Tab5 はハードボタンが無いので疑似) |
| `TOUCH x y` | 画面の (x,y) をタップ (現状は座標エコーのみ) |
| `MODE DIRECT\|KEY\|INSTANT\|SEQUENCE\|FILTER\|MAPPER\|MIDI\|SRC\|SMF\|MP3\|CONFIG\|BASE` | 指定モードへジャンプ (`CONFIG`/`BASE` でオーバーレイ起動) |
| `GROUP TRANSPOSE\|MIDI` | アプリ切替 |
| `SET TRANSPOSE n` | 転調値を直接設定 (-12..12) |
| `SET FILTER BYPASS\|ACTIVE` | FILTER 全体の有効化 |
| `SET FILTER BYPASS 0\|1` | FILTER バイパス (0=ACTIVE, 1=BYPASS) |
| `SET FILTER ENABLED <n> 0\|1` | FILTER ルール n を個別 EN/DIS |
| `SET MAPPER BYPASS\|ACTIVE` | MAPPER 全体の有効化 |
| `SET MAPPER BYPASS 0\|1` | MAPPER バイパス (0=ACTIVE, 1=BYPASS) |
| `SET MAPPER ENABLED <n> 0\|1` | MAPPER ルール n を個別 EN/DIS |
| `LOAD TESTRULES` | リグレッション用ルール (PB/CC ブロック + Note Ch1→Ch2 / Ch3 vel スケール) を流し込む |
| `PEDAL L1\|L2\|L3\|R1\|R2\|R3 [LONG]` | USB フットペダルのスイッチ疑似操作 (1 台 / 2 台・SEQ の割り当てどおり。`LONG` = 3 秒長押し) |
| `PEDAL DUAL ON\|OFF\|AUTO` | 2 台構成 (`ON`) / 1 台構成 (`OFF`) の割り当てに固定、`AUTO` = 接続台数に従う (起動時) |
| `PEDAL PREV\|NEXT\|SELECT\|EXIT` | 旧来の疑似操作 (1 台構成の L1 / L2 / L3 の意味。`EXIT` は赤枠を消すだけ) |

## 自動リグレッションテスト

`scripts/test_sequence.py` は本機 USB-CDC + UM-ONE 0/1 を使った 6 フェーズの自動回帰テストオーケストレータです。`LOAD TESTRULES` で既知ルールを投入し、`midi_capture_in.py` で MIDI OUT を捕まえて、`STATUS` の MIDI in/out カウンタと `[mem]` (`-DM5TAB_DIAG` ビルド時) のヒープ推移を CSV に書き出します。リーク検出と FILTER/MAPPER のスループット確認を 1 コマンドで回せます。

短いケーブル疎通チェック用に `scripts/check_out_path.py` も同梱: UM-ONE 1 → 本機 MIDI IN → 本機 MIDI OUT → UM-ONE 0 の片道経路を 4 秒のバーストで検証し、`PASS: N bytes captured` か `FAIL: no bytes received on UM-ONE 0` を返します。Unit MIDI モジュールに **ハードウェア MIDI THRU スイッチ ON** が残っているとケーブル直結で false PASS になるので、本テストの前に THRU は OFF にしておくこと。

USB フットペダルの割り当ては `scripts/pedal_layout_check.py --port COMx` で確認できる: `PEDAL DUAL OFF|ON` で 1 台構成 / 2 台構成に固定し、`PEDAL L1..R3 [LONG]` の応答 (転調値・赤枠・SEQ のパターン / ステップ) を 37 項目照合する。ペダルを挿していなくても動く。ポートを開き直すと Tab5 はリセットされるので、1 セッションで完結させている。

### 動作確認済み (2026-05-07)

`-DM5TAB_DIAG` ビルドで `scripts/test_sequence.py` を 6 フェーズ × 60 秒 (passthrough / transpose +5 / filter PB / filter PB+CC / mapper Ch1→Ch2 / mapper Ch1→Ch2 + Ch3 vel halve) 通過、Tab5 (COM7, Unit MIDI on PortA) で全フェーズ PASS。`midi_out` カウンタとホスト側キャプチャは 99.98% 一致 (例: phase 1 で 48,633 vs 48,622)。`[mem] all_min` は phase 1 の暖機 21 KB ドロップと phase 3 の filter init 4.9 KB ドロップ後、**phase 4–6 は 31,735,484 で固定** (リーク無し)。`stack_hw_min=30,248`。

ベンチ用ハードウェア構成は memory ファイル参照 (Roland UM-ONE / `mido` ポート名 `UM-ONE 0` `UM-ONE 1` / `pyserial`)。

例:

```text
> MODE FILTER
OK MODE FILTER
> SET FILTER ACTIVE
OK SET FILTER ACTIVE
> STATUS
OK STATUS app=MIDI mode=DIRECT transpose=0 range=2 filter_bypass=0 mapper_bypass=1 ...
```

---

## ファイル構成

| パス | 用途 |
|---|---|
| [`M5Tab-MIDIXposeFil.ino`](./M5Tab-MIDIXposeFil.ino) | メインスケッチ |
| [`src/MD_MIDIFile.{h,cpp}`](./src/) | SMF パーサ |
| [`src/MD_MIDIHelper.{h,cpp}`](./src/) | SMF 補助 |
| [`src/MD_MIDITrack.cpp`](./src/) | SMF トラック |
| [`src/AudioOutputM5Speaker.h`](./src/) | M5.Speaker 用 ESP8266Audio 出力 |
| [`sketch.yaml`](./sketch.yaml) | Arduino-CLI プロファイル |
| [`build.cmd`](./build.cmd) | ビルドラッパー (PSRAM/POWER_CHANNEL workaround 入り。引数なしなら COM ポート一覧も表示) |
| [`build.sh`](./build.sh) | `build.cmd` の Git Bash 版 |
| [`comports.ps1`](./comports.ps1) | COM ポート一覧 (`build.cmd` / `build.sh` から呼ばれる。単体でも実行可) |
| [`src/gm_instruments.h`](./src/gm_instruments.h) | GM 128 音色名 + Drum Kit テーブル (SRC モード用) |
| [`scripts/chord_diag.py`](./scripts/chord_diag.py) | 和音 Note Off 落ち診断 (STATUS 差分で入出力カウンタを照合) |

---

## 設計メモ

- **MIDI 処理パイプライン** は `processMIDIByte` でバイトを溜めて `MidiMessage` 構造体を組み立て、`handleParsedMidiMessage` 経由で FILTER → MAPPER → Transpose → `Serial2` の順に流す。SysEx もペイロード単位で FILTER 対象。
- **Tab5 用の MAPPER 編集 UI** は M5Core2 と違って PG1/PG2 を切り替えず、**SOURCE 側と DESTINATION 側を左右並列**で同時表示する。1280 px 幅を生かしている。
- **大メニュー / サブメニュー** は 2 段構成: 大メニュー (XPOSE/MSG/PLAY) はヘッダ右側に常駐、サブモードタブ + 機能ボタンはその下のツールバーに展開する。アプリを切り替えるとツールバーの内容が DIR./KEY/INST./SEQ. (XPOSE) → FILTER/MAPPER/BYPASS (MSG) → SMF/MP3 + トランスポート (PLAY) と差し替わる。
- 転調実行中の Note On / Note Off は `currentNoteStates[]` (全 128 ノート × 16 ch) でペアリング保持している。Note On を送った時点の転調量をノート単位で覚え、Note Off はその量で戻すので、鍵を押さえたままペダルで転調しても「同じ鍵が止まらない」現象が出ない。2026-10-17 までは 88 鍵 (21..108) の範囲しか追跡しておらず、範囲外のノート (オクターブシフトした鍵盤、MAPPER のノート書換) は Note Off が新しい転調量で出てスタックし得た。追跡エントリには入力元 (USB / DIN) も記録し、USB 鍵盤が演奏中に消えた (抜けた / ハブの瞬断で再列挙された) ときは、その鍵盤由来の鳴っているノートだけを元の転調量で Note Off する。同じ鍵の Note On が別の転調量で重なって来た場合 (上流で Note Off が落ちた等) は、先に旧ピッチの Note Off を補って送る。
- **SRC モードの MIDI 経路**: SRC は転調パイプラインの上にかぶせる UI レイヤであり、入力 MIDI は通常通り FILTER → MAPPER → Transpose → Serial2 を流れる。Program Change / CC / Pitch Bend は SRC の操作に応じて UI 側から `Serial2.write()` で直接 Unit MIDI へ送出する。チャンネル別に GM Program / Volume / PB / Sustain をキャッシュしているので、Ch を切替えるたびに状態が再送される。
- **専用 MIDI I/O タスク (2026-05-08)**: 旧構成は `processMidiInput()` をメインループから呼ぶ作りで、SRC モードのピアノロール再描画や `drawInterface()` の重い `fillRect` が走るたびに MIDI 入力ドレインが数 ms 〜 数十 ms 止まり、演奏中の和音バイトが Serial2 RX 内で詰まっていた。専用タスク `midi_io_task` (FreeRTOS, **core 1**, priority 10) に切り出し、UI 側の重い処理に関係なく MIDI 入出力を維持。タスクは UI と同じ core 1 で動くが優先度が高いので必要時に loopTask をプリエンプトする。
- **2 コア分担 (2026-10-11)**: ESP32-P4 の 2 コアを「core 0 = ストリーミング / リアルタイム」「core 1 = UI」に分けた。
  - core 0: `usbh` (USB ホスト, prio 5) / `smf_seq` (SMF シーケンサ, prio 6) / `mp3_dec` (libmad デコーダ, prio 4)
  - core 1: `loopTask` (タッチ・描画・シリアルコマンド, prio 1) / `midi_io` (MIDI ドレイン, prio 10)
  - 従来は SMF の `getNextEvent()` と MP3 の `AudioGeneratorMP3::loop()` を `loop()` から回していたため、全画面再描画 (数十 ms) のたびに SMF のタイミングが揺れ、MP3 のスピーカキューが空になってクリックノイズが出る余地があった。それぞれ専用タスクに移し、UI スレッドとは再帰ミューテックス (`g_smfMux` / `g_mp3Mux`) で `smf` オブジェクト / デコーダへのアクセスを直列化している。ロック順は常に `g_smfMux` → `g_serial2TxMux` (SMF のイベントハンドラは smfMux を持ったまま MIDI を書く)。EOF / デコード終了はフラグ (`g_smfEofPending` / `g_mp3EndedPending`) で `loop()` に戻し、SD の再オープンや All Notes Off、再描画は UI スレッド側で行う。
  - `AudioOutputM5Speaker::ConsumeSample()` はスピーカの 2 スロットが埋まっているとき `playRaw()` でブロックせずに `false` を返すようにした (デコーダタスクがミューテックスを握ったまま寝ない)。
  - `midi_io` タスクは 1 ms ポーリングではなく **タスク通知** で起きる: `Serial2.onReceive()` (UART イベントタスク) と USB IN 転送完了コールバックの両方が `xTaskNotifyGive` を投げ、1 ms タイムアウトはフォールバックとして残している。31.25 kbaud では arduino-esp32 が RX FIFO 閾値を 1 バイトにしているので、1 バイト到着ごとに即ドレインされる。
  - `loop()` 末尾に `vTaskDelay(1)` を入れ、UI スレッドがビジースピンしないようにした (UI tick は従来通り 20 ms)。
- **MIDI 送信のまとめ書き (2026-10-11)**: `Serial2.write()` 1 バイトずつだった送信を、メッセージ単位の `Serial2.write(buf, n)` 1 回にした (Note On/Off 3 バイト、All Notes Off 96 バイト、GS/GM リセット SysEx、SRC の PC/CC/PB、SMF イベント)。IDF UART ドライバ呼び出し回数が 1/3 になり、ミューテックス競合時にもメッセージが TX リング内で連続する。
- **ピアノロールの差分描画 (2026-10-11)**: Tab5 の M5GFX は **PSRAM 上の単一フレームバッファを MIPI-DSI が常時スキャンアウト**する方式 (`Panel_DSI`, `num_fbs = 1`)。旧ピアノロールは 50 Hz で約 1240×190 px の内側を毎回 `fillRect` で全消去→全バー再描画していたため、CPU 側の PSRAM 書き込み (約 0.5 MB/tick) が DSI の DMA 読み出しと帯域を取り合い、**ロール部分だけでなく画面全体がちらつく**症状が出ていた。バーは一定速度で上に流れるだけなので、前フレーム時刻と現在時刻で同じ純関数 (`srcRollBarRows`) から各バーの矩形を求め、**上端に増えた数 px と下端で消えた数 px だけ**を描き、消去した帯に重なっていた隣接バー (黒鍵列は隣の白鍵列にまたがる) を描き直す方式に置き換えた。1 フレームあたりの書き込み量は数 KB に落ちる。全消去は初回 / チャンネル切替 / All Notes Off / 履歴リングの上書き検出時 / ロールが空になった瞬間だけ。履歴リングは 96 → 256 イベント。MIDI タスクが書くリングカウンタと保持中ノートのスタンプはクリティカルセクションで同時スナップショットする (同一 core 1 上の高優先度タスクに割り込まれても一貫した組を読む)。
- **部分再描画 (2026-10-11)**: ほぼ全てのタップが `needFullRedraw` (全画面: ヘッダ + ツールバー + ナビ + コンテンツで数十 ms) になっていたのを、`needToolbarRedraw` / `needContentRedraw` / `needPartialUpdate` (ヘッダ右の状態テキスト) の 3 段階に分け、さらに DIRECT / INSTANT / SEQ のボタン、SRC の VOL / PB / SUS / PRG バナー / AUTO、AOFF、RANGE は **変化したウィジェットだけ**を即描きする。`drawInterface()` 冒頭の `fillScreen` も撤去した (4 帯域がそれぞれ自分の背景を塗るので 1.8 MB の無駄書きだった)。副次的に直したバグ: MP3 画面で AOFF / MIX などを押して全画面再描画が走るとプレイリストと Cassette パネルが真っ黒になる (`drawMp3()` が dirty フラグ駆動なのに全画面再描画でフラグを立てていなかった)、SMF 再生中に全画面再描画が走るとチャンネルモニタの鍵盤グリッドが消える (ベース描画の無効化漏れ)。MSG (FILTER/MAPPER) 画面でもヘッダ右に `K +n` を出すようにした。
- **Serial2 TX ミューテックス**: 専用 MIDI タスクと UI 側からの送信 (`sendGSReset` / `sendGMReset` / `sendUnitProgramChange` / `sendAllNotesOff` / SMF 再生時の `smfMidiEventHandler`) が同じ Serial2 TX FIFO を共有するため、再帰ミューテックス `g_serial2TxMux` で各メッセージ送信を直列化している。バイト列のインターリーブで Note Off が破損して音がスタックする問題を防ぐ。
- **USB ホストの並列 IN 転送 (2026-05-08)**: 旧構成は USB MIDI IN 転送を 1 つだけ `usb_host_transfer_submit` していた。完了コールバック処理中は次の転送がキューにないので、その隙にキーボードが送ったバイトが USB ホストドライバ層で取りこぼされていた (我々のリングカウンタ `usb_drop` には乗らないので不可視のドロップ)。**16 並列**で常時 in-flight にし、コールバックは個別の転送だけ再投入する設計に変更。再投入失敗にも 3 回までリトライを入れて、キュー深度が永続的に下がらないようにしている。USB MIDI 入力リングは 1 KB → 8 KB に拡大。
- **STATUS の診断カウンタ**: `midi_in` / `midi_in_real` / `midi_out` / `midi_out_real` (heartbeat 除外) に加えて、`usb_drop` (USB MIDI リング溢れバイト数) と `usb_resub_fail` (USB IN 再投入失敗回数) を追加。`scripts/chord_diag.py` で chord on+off の前後に STATUS を撮って差分を見れば、入力で落ちているか出力で落ちているかが切り分けられる。2026-10-17 に `usb_xfer_err` (COMPLETED 以外で返った、または 4 の倍数でないバイト数の USB IN 転送の回数 — その回のペイロードは失われている) / `usb_xfer_last` (最後のステータス値、`0x7F` = 端数バイト) / `usb_mounts` (起動後に USB MIDI を掴んだ回数。演奏後に 2 以上なら途中で再列挙が起きている) / `aoff` (AOFF の ON/OFF) を追加。**Note Off 落ちが起きたら、まず `STATUS` を撮ってこの 4 つを見る。**
- **ペダル転調時のちらつき対策 (2026-10-17)**: AOFF が ON だと転調のたびに `sendAllNotesOff()` が走り、以前はそこで SRC ピアノロールの保持中ノートのスタンプを消して**ロール全面の再描画** (約 0.45 MB の PSRAM 書き込み) を強制していた。この一撃が DSI スキャンアウトと帯域を取り合って画面全体が一瞬消えていた (差分描画化で消したはずの症状がこの経路だけに残っていた)。保持中ノートは「今 Note Off した」として履歴リングへ送り、差分レンダラに普通に流させる方式に変更 (`srcReleaseHeldVisualNotes()`)。全面クリアはしない。
- **MIDI パーサを入力元ごとに分離 (2026-10-17)**: `processMIDIByte()` の状態 (ステータス / ランニングステータス / 途中バイト / SysEx) が DIN と USB で 1 組だったため、MIX モードで両方にトラフィックがあると、3 ms 予算で途中打ち切りになった USB の Note Off の前 2 バイトが、次のパスで先に処理される DIN のステータスバイトに潰されて消える経路があった。`MidiParser` 構造体を DIN / USB に 1 つずつ持たせた。
- **細かな競合修正 (2026-10-17)**: Core2 中継ペダルの歩数カウンタ `g_pedalStepPending` は MIDI タスク (加算) と UI スレッド (減算) の read-modify-write が同一コアで割り込まれると 1 歩消えたので `__atomic_fetch_add` / `__atomic_exchange_n` に変更。AOFF ON の転調では All Notes Off 送出と転調値の切替を Serial2 ミューテックスの中で一括して行い、送出直後に MIDI タスクが旧転調量で Note On を出す窓を閉じた。

## 関連プロジェクト

- [`M5Core2-MIDIXposeFilBT`](../M5Core2-MIDIXposeFilBT/) — 元の M5Core2 + 古典 BT HID 版。同じ FILTER/MAPPER/SEQUENCE 機能のオリジナル。
