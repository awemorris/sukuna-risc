# Sukuna-RISC アーキテクチャ詳細設計書 (design.md)

本ドキュメントは、Sukuna-RISC の基本コンセプト（RV64G, multi-core（1 core に 1 hart）, 共有 FPU, 非対称デュアルイシュー, L1/L2キャッシュ, Sv39 MMU）に基づき、RTL実装に必要となる詳細ブロック、制御シグナル、データパス結線、パイプライン制御アルゴリズム、ストール・バブル挙動、およびシステム全体の統合ブロック図を定義します。

---

## 1. 全体アーキテクチャ概要

Sukuna-RISC は、3-core（1 core に 1 hart、mp1 の実装は 2 core）、共有 FPU のインオーダープロセッサです。パイプライン、レジスタ、CSR、整数の演算器、AGU、L1I・L1D、L1 の TLB は hart ごとに持ち、FPU、L2 TLB、Page Table Walker、L2 キャッシュを全 hart で共有します。

### 主要パラメータ
- **ISA**: RISC-V RV64G (RV64I, M, A, F, D, Zicsr, Zifencei, 32-bit fixed-length)
  - **命令長は 32 bit 固定**: 圧縮命令（C 拡張）には、設計上の判断として対応しません。
    - 圧縮命令は命令キャッシュへの圧力を緩める技術であり、その効果は主に高性能なプロセッサで活きると捉えています。インオーダー 2 命令発行の本設計では、命令キャッシュへの圧力は比較的小さいと考えました。
    - 対応するにはフェッチ段またはデコード段に可変長の命令の切り出しと展開が必要で、段数の増加や動作周波数の低下を招く可能性があります。
    - 以上から、消費電力と規模を抑えることを重視する本設計には、固定長の命令の方が合うと判断しました。
- **Cores / Harts**: 3 cores（1 core に 1 hart、計 3 Harts）
  - **Hart 0 (Kernel)**: OSカーネル、ドライバ、外部割り込み処理
  - **Hart 1 (Foreground)**: アプリケーションメインスレッド
  - **Hart 2 (Background)**: バックグラウンドサービス、ワーカースレッド
  - ※mp1 の実装は 2 hart（L1D は 16 KB × 2）。
- **パイプライン段数**: 7段インオーダー（各 core 独立のフロントエンド〜EX）
  - `IF1` $\to$ `IF2` $\to$ `ID1` $\to$ `ID2` $\to$ `ID3` $\to$ `EX` $\to$ `WB`
  - ※`IF1b` の `IF2` への統合は未実装。
- **イシュー方式**: レーン固定型 非対称デュアルイシュー (In-order Dual-Lane with EX Enable Control)
  - **Lane 0**: 常にプログラム順序の先行命令 (`inst0`, Older)
  - **Lane 1**: 常にプログラム順序の後続命令 (`inst1`, Younger)
  - **EX内部イネーブル制御**: EXユニット（INT-EU, MA-EU）は両レーンから配線を受け、1-bit イネーブル信号で駆動（データパスのスワップ MUX を完全排除）
  - 同時発行ペア: `INT + MA` または `MA + INT`（依存関係・ハザードなし、MA-EU非ストール時）
  - ※`MA` $\to$ `INT` の同時発行は未実装。
- **キャッシュ階層**:
  - パラメータ化 N-way セットアソシアティブ ($2 \le N \le 32$)
  - L1I: 48KB (各 core 専用 16KB × 3, デフォルト 4-way)
  - L1D: 48KB (各 core 専用 16KB × 3, デフォルト 4-way, 8-bit バイトイネーブル対応)
  - L2: 256KB (共有, デフォルト 8-way)
  - 物理アドレス幅 (`PADDR_WIDTH`): `sukuna_defines.vh` で 32〜40 bit を設定可能。タグ幅は動的計算 ($\text{TAG\_WIDTH} = \text{PADDR\_WIDTH} - \text{INDEX\_BITS} - 6$)
  - モジュール間アドレス配線: 下位2ビット削り（`[PADDR_WIDTH-1:2]` ワードアドレス）の全面採用
- **MMU**:
  - L1-ITLB: 8エントリ (各 core 専用, 1-cycle, ワードアドレス変換)
  - L1-DTLB: 8エントリ (各 core 専用, 1-cycle, ワードアドレス変換)
  - Shared L2-TLB: 256エントリ (共有)
  - Shared PTW: ハードウェアページテーブルウォーカー (共有)

---

## 2. core のパイプライン詳細設計 (Pipeline Stages & Dual-Lane Control)

高周波動作（FPGA 500MHz / ASIC 1.5GHz）を達成するため、パイプラインは `IF1 -> IF2 -> ID1 -> ID2 -> ID3 -> EX -> WB` の7段構成とし、各段の責務を厳密に分離します。

```
+-----+     +-----+     +-----+     +-----+     +-----+     +----+     +----+
| IF1 | --> | IF2 | --> | ID1 | --> | ID2 | --> | ID3 | --> | EX | --> | WB |
+-----+     +-----+     +-----+     +-----+     +-----+     +----+     +----+
   ^           ^           ^           ^           ^           |
   |           |           |           |           |           |
   +-----------+-----------+-----------+-----------+-----------+
                     EX Stall Backpressure
```

### 2.1 レーン固定アーキテクチャ (In-Order Dual Lanes) と EX イネーブル制御

#### データパス MUX の完全排除
従来の「Slot 0=INT, Slot 1=MA」に物理データを流すアーキテクチャでは、`[MA, INT]` ペア実行時にオペランド・即値・レジスタ番号などの数百ビットを MUX で入れ替える（スワップする）必要があり、クリティカルパスの悪化を招いていました。

本設計では、**パイプライン自体を「Lane 0 (先行命令)」「Lane 1 (後続命令)」として直進固定**します：
- **Lane 0 (Older)**: プログラム順序の先行命令（`inst0`）のオペランド・制御信号を WB まで保持。
- **Lane 1 (Younger)**: プログラム順序の後続命令（`inst1`）のオペランド・制御信号を WB まで保持。
- **EX段のイネーブル制御**:
  - **INT-EU**: Lane 0 と Lane 1 の両方から入力を受領。`int_en_l0` または `int_en_l1` で駆動。
  - **MA-EU**: Lane 0 と Lane 1 の両方から入力を受領。`ma_en_l0` または `ma_en_l1` で駆動。
  - **`[INT, MA]` 発行時**: `int_en_l0 = 1`, `ma_en_l1 = 1`
  - **`[MA, INT]` 発行時**: `ma_en_l0 = 1`, `int_en_l1 = 1`
    - ※`MA` $\to$ `INT` の同時発行は未実装。

#### コミットと例外処理（Precise Exception）の自然な成立
Lane 0 が常に先行（Older）、Lane 1 が常に後続（Younger）に固定されているため：
- 先行する Lane 0（MA命令）がページフォルト等の例外を起こした場合、**単に「Lane 0 が例外なら Lane 1 のコミットを無効化する (`if (l0_exc) l1_commit = 0`)」という自明な論理**だけで正確な例外（Precise Exception）が成立します。スワップ追跡タグ等の引き回しは一切不要です。

---

### 2.2 各パイプライン段の責務

#### ① IF1 (Instruction Fetch 1)
- **PC Generation**: 分岐予測、例外/トラップリダイレクト、または通常インクリメント (+4 / +8) によるフェッチPC決定。
  - ※動的な分岐予測（BPU）は未実装。
- **L1-ITLB & L1I Access**: L1-ITLB での仮想アドレス変換（1サイクル）と L1I キャッシュタグ/データアレイのアクセス開始。
  - ※`IF1b` の `IF2` への統合は未実装。

#### ② IF2 (Instruction Fetch 2)
- **Fetch Buffer**:
  - L1I から返された命令データ（64bitまたは32bit）を受信。
  - プログラム順序における先行命令 `inst0` と後続命令 `inst1` を抽出。

#### ③ ID1 (Instruction Decode 1) — 高速レジスタ要求 & 基本デコード
- **固定フィールドによる無条件レジスタフェッチ要求 (Zero-Mux RF Address)**:
  - RISC-V は命令フォーマットによらずレジスタ指定ビットが固定（`rs1`: `inst[19:15]`, `rs2`: `inst[24:20]`）。
  - **デコード完了を待たず、命令ビットをそのまま RegFile の読み出しポートへ直結**。
    - RegFile Port A/B: Lane 0 (`inst0`) のオペランドアドレス (`inst0[19:15]`, `inst0[24:20]`)
    - RegFile Port C/D: Lane 1 (`inst1`) のオペランドアドレス (`inst1[19:15]`, `inst1[24:20]`)
  - これにより、アドレス線にマルチプレクサを一切挟まず、RAMマクロのセットアップ時間を極小化。
- **基本デコード**:
  - `inst0`, `inst1` の命令種別（INT, MA, FP, SIMD）を判定。
  - 即値展開（Imm Gen）。

#### ④ ID2 (Instruction Decode 2) — 並列ハザード判定 & EUイネーブル決定
- **RegFile アレイアクセス**:
  - RegFileによるデータ読み出し中。
- **裏並列でのハザード & イネーブル判定**:
  - アレイアクセスと完全に並列して、2命令間のデータ依存関係（RAW/WAW）を判定：
    - `inst0 = INT, inst1 = MA`: `inst1.rs1 != inst0.rd` かつ `inst1.rs2 != inst0.rd`（RAWなし）
    - `inst0 = MA, inst1 = INT`: `inst1.rs1 != inst0.rd` かつ `inst1.rs2 != inst0.rd`（RAWなし）かつ `inst0.rd != inst1.rd`（WAWなし）
  - **MEM -> INT 依存時の同時発行抑止（EXストール配線排除アーキテクチャ）**:
    - MA (Load) はメモリアクセスレイテンシが 4 サイクル（ADDR $\to$ MA1 $\to$ MA2 $\to$ ALN）を要します。
    - もし後続の INT が先行 MEM のロード結果レジスタ（`rd0`）を使用する場合、これらを同時発行してしまうと、EX段において先行 MEM のデータが返るまでの間、INT側のみを局所的にストールさせる必要があります。
    - しかし、EX段内部に INT-EU のみを選択的に停止させるストール制御パスや、L1Dキャッシュ出力から ALU 入力へ直接引き回す専用クロスフォワーディング MUX 配線を設けると、配線混雑度が極度に悪化し、ASIC 1.5GHz（$T_{\text{clk}} = 667\,\text{ps}$）のタイミング収束の重大なボトルネックとなります。
    - そこで本設計では、**「後続 INT が先行 MEM の結果を使用する場合、ID2段で同時発行を完全に不許可とし、先行 MEM のみを単独発行する」** 設計を採用します。
    - 後続 INT にはハーフ幅バブル（`valid1 = 0`）が挿入され、次サイクル以降に Lane 0 で通常発行されます。これにより、EX段のユニット間ストール線や不必要なバイパス配線を完全に排除し、配線量の大幅削減と超高周波動作を確実に両立します。
  - デュアルイシュー可否を判定し、`int_en_l0/1`, `ma_en_l0/1` を確定。

#### ⑤ ID3 (Instruction Decode 3) — バイパス解決 & EX直結
- **フォワーディング (Bypass) 注入**:
  - EX段およびWB段から戻る最新バイパスデータを適用。
  - ロード結果は、ALN 段で整列・符号拡張して ALN/WB レジスタに入れたデータを、次のサイクルにここで注入する。L1D 出力から ALU 入力への直接のバイパスは設けない。
- **EX段への直結供給**:
  - Lane 0 のオペランド群は INT-EU と MA-EU の Lane 0 入力ポートへ直結。
  - Lane 1 のオペランド群は INT-EU と MA-EU の Lane 1 入力ポートへ直結。
  - 確定したイネーブルビット（`int_en_l0/1`, `ma_en_l0/1`）を EX 段へ供給。

#### ⑥ EX (Execution)
- **INT-EU**: `int_en_l0` が有効なら Lane 0 を、`int_en_l1` が有効なら Lane 1 を演算（1-cycle）。
  - ※今の実装では単サイクル ALU 1-cycle、整数乗算 `MUL_LAT=5` サイクル。
- **MA-EU**: `ma_en_l0` が有効なら Lane 0 を、`ma_en_l1` が有効なら Lane 1 を実行（ADDR → MA1 → MA2 → ALN → WB）。各段は 1 サイクルで、ストールの時を除き、1 命令は 1 段に 1 サイクルだけ留まる。ヒットが続く時は毎サイクル 1 命令を受け付ける。
  - **ADDR (Cycle 1)**: 64bit 実効アドレス加算 (`base + offset`)、バイトイネーブル生成、ストアデータ整列、アラインメント検査。
  - **MA1 (Cycle 2)**: L1-DTLB アドレス変換と、L1D のタグ・データ RAM への要求を並行して行う。L1D のインデックスはページ内オフセットに収まるため、変換を待たない。DTLB の結果は MA2 の入力レジスタで受ける。
  - **MA2 (Cycle 3)**: タグ比較とウェイ選択。DTLB の結果から例外・非キャッシュ・ミスを判定する。ロードデータは L1D 出力レジスタ（MA2/ALN レジスタ）で受ける。ストアはここでストアバッファへ入れる。
  - **ALN (Cycle 4)**: L1D 出力レジスタのデータにバイトアライメント（シフト）・符号拡張を行い、ALN/WB レジスタで受ける。
  - **WB (Cycle 5)**: ALN/WB レジスタから RegFile へ書き込み、同時にバイパスへ出す。例外もここで確定する。
  - **LR / SC / AMO / CBO**: 先行する MA 命令とストアバッファが空になってから 1 命令ずつ実行する。AMO は読み出し、演算、書き込みを順に行い、その間は後続の MA 命令を受け付けない。
  - **非キャッシュアクセス**: MA2 で例外が無いと確定した後に、1 回だけ要求を出す。
- **Shared EX**: 共有 FP/SIMD ユニット実行。
  - ※RVV / SIMD は未実装。

#### ⑦ WB (Writeback / Commit)
- **In-Order Commit**:
  - Lane 0 の結果は Lane 0 コミットポートへ（プログラム先行命令）。
  - Lane 1 の結果は Lane 1 コミットポートへ（プログラム後続命令）。
- **Precise Exception 保証**:
  - 先行する Lane 0 が例外を起こした場合は、Lane 1 のコミットを強制無効化（スクワッシュ）。

---

### 2.3 ASIC 1.5GHz タイミングバジェットと論理配分

ASIC 1.5GHz 動作（クロック周期 $T_{\text{clk}} = 667\,\text{ps}$）におけるタイミング収束のため、FF間（ステージ間）の組合せ回路論理段数を最大 **2〜3論理段（複雑ゲート基準、インバータ/NAND換算で6〜8段）** に抑制する論理配分を採用しています。

#### ① タイミングバジェット内訳 ($T_{\text{clk}} = 667\,\text{ps}$)
- **FF・クロック起因オーバヘッド**: $T_{\text{cq}} + T_{\text{setup}} + \text{Clock Skew/Jitter} + \text{OCV Margin} \approx 200\,\text{ps}$
- **配線遅延マージン (Wire Delay)**: チップ内グローバル配線およびセル間配線 $\approx 200\,\text{ps}$
- **正味の組合せ論理遅延許容量**: $\approx 250\,\text{ps}$（各ステージ 2〜3 ゲート段数以内）

#### ② ID1 / ID2 / ID3 の精密バランシング
| ステージ | 主な処理内容 | ゲート遅延段数 | 設計上の最適化 |
| :--- | :--- | :--- | :--- |
| **ID1** | 固定ビット RegFile アドレス送出 + 命令種別判定 + 即値展開 | 1〜2段 | デコード結果を待たずに命令ビットを直接 RAM の `raddr` に直結 (Zero-Mux) |
| **ID2** | 5-bit 等価比較器による RAW/WAW 検出 + デュアルイシュー可否判定 + EX イネーブル決定 | 2〜3段 | RegFile RAM の内部アクセス時間と完全並列に依存関係チェックを実施 |
| **ID3** | 5-bit 等価比較器によるバイパス判定 + 3:1 オペランドバイパス MUX | 2段 | EX段の入力直前にバイパスを完了させ、EX段の演算器直結を実現 |
| **EX** | 演算器（ALU, AGU）による計算 | ユニット内パイプライン分割 | 入力前置 MUX なしで演算器アレイに直接データが到達 |

#### ③ アドレス下位2ビット削り (`[PADDR_WIDTH-1:2]`) とバイトイネーブル (`byte_en[7:0]`)
- **配線混雑度の低減**: 命令フェッチ（32/64-bit）およびデータアクセス（32/64-bit）は常にワード境界を基準とするため、モジュール間（IF1, IF2, ITLB, DTLB, L1I, L1D, L2, BIU）のアドレスバスから常に下位2ビット（`addr[1:0]`）を削減した `[PADDR_WIDTH-1:2]`（ワードアドレス）を採用。
- **バイト単位アクセスの抽象化**: L1D ではアドレス下位3ビットの代わりに `byte_en[7:0]` を AGU で生成し、BRAM マクロ（`am_bram_sdp_be`）のバイト書き込みストローブ `wstrb_i[7:0]` に直結。これにより、アドレス計算とバイト選択の論理を完全に分離し、クリティカルパスを大幅に短縮。

---

### 2.4 ゼロMUXフェッチ＆非シフト発行アーキテクチャ (Zero-MUX Even-Aligned Fetch & Non-Shifting Issue) と FMA Dual-Slot 制御

ASIC 1.5GHz（$T_{\text{clk}} = 667\,\text{ps}$）の超高周波動作を確実に達成するため、フロントエンド（L1I $\to$ IF1 $\to$ IF2 $\to$ ID1）およびデコード段において、**「データパス上の MUX を完全排除し、レジスタのライトイネーブル（WEN）制御のみで命令フローを統制する」** 独自のマイクロアーキテクチャを採用します。

```
【Cycle 1: AAA が単独発行 / BBB が保留】
  L1I Cache  ──(偶数8B固定リード: アライメントMUXなし)──> [ AAA, BBB ]
  ID1 Stage  : Slot 0 = AAA (発行),  Slot 1 = BBB (NOP発行 & レジスタ凍結)
  ※ wen_slot1 = 0 により、BBB を Slot 0 へシフトせず Slot 1 にそのまま静止保持！

【Cycle 2: 次の偶数8B [CCC, DDD] をフェッチし、クロスMUXなしで直結受領】
  L1I Cache  ──(次の偶数8B固定リード)─────────────────> [ CCC, DDD ]
  ID1 Stage  : Slot 0 = CCC (新規取込: wen0=1), Slot 1 = BBB (保持: wen1=0)
  ※ CCC を Slot 1 に回すクロス配線 MUX が不要！物理スロット直結のまま [CCC / BBB] を形成！
```

#### 2.4.1 背景と課題：1.5GHz における MUX 遅延の脅威
32-bit のデータ線上に 2:1 MUX を 1 段挟むだけで、セル遅延と配線寄生容量により約 $30 \sim 50\,\text{ps}$（クロック周期の $5 \sim 8\%$）を消費します。
従来のデュアルイシュープロセッサでは：
1. **L1I キャッシュの非整列アライメント回転シフタ**
2. **片肺発行時に後続命令を Slot 1 から Slot 0 へ移す「クロスレーン MUX」**
がフロントエンド〜デコード間の最大のクリティカルパスとなっていました。本設計ではこれらを徹底的に排除します。

#### 2.4.2 偶数 8 バイト固定 L1I キャッシュアクセス (Even 8-Byte Aligned Cache Fetch)
- IF1 / IF2 は、L1I キャッシュに対して常に「偶数 8 バイト自然境界（`Addr % 8 == 0`）」のアドレスのみを要求します。
- L1I キャッシュ側のバンク跨ぎ回転シフタやアライメント結合 MUX を完全に排除し、キャッシュデータアレイの出力を IF2 の命令レジスタへ 1 対 1 直結します。

#### 2.4.3 非シフト発行とライトイネーブル凍結（Non-Shifting Issue & WEN Freeze）
先行命令ペア `[AAA, BBB]` において、`AAA` が単独発行必須、または `BBB` が同時発行不可（ハザード等）の場合：
- **Cycle 1**:
  - `AAA` を Slot 0 からパイプラインへ通常発行。
  - Slot 1 は `NOP`（バブル）として発行。
  - **重要**: `BBB` を Slot 0 にシフトせず、**Slot 1 のラッチにそのまま保持**します。
  - **WEN（ライトイネーブル）による凍結**: データパスに保持用 MUX を置かず、`wen_slot1 = 1'b0`（クロックゲーティング / DFF-CE）とすることで、32-bit データパスの遅延を**真のゼロ段（直結）**に保ち、動的消費電力も削減します。
- **Cycle 2**:
  - IF1 / IF2 は次の偶数 8 バイト境界から `[CCC, DDD]` をフェッチ。
  - Slot 0 は IF2 から直接 `CCC` を受領（`wen_slot0 = 1'b1`）。
  - Slot 1 は前サイクルから静止保持された `BBB`（`wen_slot1 = 1'b0`）。
  - これにより、**クロスレーン MUX を一切通さずに `[CCC, BBB]` の命令ペアが ID1 段に揃います**。

#### 2.4.4 論理順序判定（Age Detection）と条件付き逆転発行
物理的な配置は `Slot 0 = CCC`（後続）、`Slot 1 = BBB`（先行）と論理順序が逆転します。これに対し、ID2 段で以下の判定を行います：
- **前サイクルでのデコード事前確定**:
  - `BBB` は前サイクル（Cycle 1）の時点で ID1 においてデコードが完了しているため、「BBB がペアリング可能か（分岐命令ではないか、単独発行必須ではないか等）」は事前に確定しています。
- **`slot1_is_older` フラグによるハザード判定逆転**:
  - `slot1_is_older = 1` の場合、依存性検査の方向を `Slot 0 (CCC) の rs が Slot 1 (BBB) の rd を参照するか？`（逆方向 RAW 判定）に切り替えます。
- **条件付き発行**:
  1. **ペアリング可能（依存関係なし・分岐なし）**: `[CCC, BBB]` をそのまま同時発行。物理レーン間のスワップ MUX なしで並列実行。
  2. **ペアリング不可（依存あり、または BBB が分岐命令等）**: IF1 / IF2 を 1 サイクルストールさせ、ID1 から `NOP / BBB`（または BBB 単独）を発行。次サイクルに CCC が正規に発行されます。

```
【論理順序と物理スロットの対応】
  通常発行時 : Slot 0 = 先行命令 (Older),  Slot 1 = 後続命令 (Younger)  [slot1_is_older = 0]
  逆転発行時 : Slot 0 = 後続命令 (Younger), Slot 1 = 先行命令 (Older)    [slot1_is_older = 1]
```
- ※`slot1_is_older` による逆転発行は未実装。

#### 2.4.5 FMA (積和演算) の Dual-Slot 占有アーキテクチャ
FMA 命令（$rs1 \times rs2 \pm rs3$）は 3 つのソースオペランドを必要とします。本プロセッサでは、浮動小数点レジスタファイル（FPR）に 3 リードポート目（3R1W）を増設することを厳禁とし、**既存のデュアルスロット（Slot 0: 2R + Slot 1: 2R）を 1 命令でフル占有する Dual-Slot 発行**を採用します。

```
【FMA 命令実行時のリソース占有】
  Slot 0 (Lane 0):  FMA 命令本体 ──> rs1_0, rs2_0 を読み出し (FMA の rs1, rs2 に供給)
  Slot 1 (Lane 1): (FMA連動占有)──> rs1_1 を読み出し (FMA の rs3 に供給！)
  ※ Slot 1 のデータパス (l1_src1) とバイパス回路をそのまま rs3 の搬送路として流用！
```

- **FMA は常に `FMA / NOP` の単一パターンのみ**:
  1. **`INT / FMA` のペア**:
     Slot 1 単独では 3 つのオペランドを読み出せないため同時発行不可。$\to$ `INT / NOP` として INT のみ発行し、FMA は次サイクルへ保留。
  2. **`FMA / xxx` のペア**:
     次サイクルで FMA が Slot 0 に立ったとき、FMA は $rs3$ 読み出しのために Slot 1 のレジスタポート（`raddr_s1_rs1`）および Lane 1 パイプラインデータパスをハイジャックします。
     後続の命令 `xxx` はポートも実行レーンも奪われるため、**自動的に発行不可（NOP / バブル化）**となります。
- **アーキテクチャ上の利点**:
  - **FPR のポート増設ゼロ**: 整数レジスタ（GPR）と全く同じ 2 バンク複製（Slot 0 用 2R ＋ Slot 1 用 2R = 計 4R）を維持。
  - ※FPR の 2 バンク複製は未実装。
  - **配線混雑の完全防止**: パイプライン（ID1 $\to$ ID2 $\to$ ID3 $\to$ EX）に「3本目の64-bitデータパス」や「3本目のフォワーディング比較器」を新設せず、既存の Lane 1 配線（`l1_src1`）を $rs3$ の受け渡しにそのまま流用。
  - **制御論理の極小化**: FMA は常に `FMA / NOP` の 1 パターンしか存在しないため、他命令との並列実行に伴う複雑なハザード検出回路や例外調停回路が一切不要。

---

## 3. ストール・バブル挙動の全パターン分類

インオーダー・デュアルレーンパイプラインにおけるデータ整合性と正確な例外を保証するため、ストール（Hold / 時間停止）とバブル（Bubble / 無効化注入）の挙動を以下の6パターンに厳密分類・制御します。

### 3.1 ストールとバブルの基本動作
- **ストール (Freeze / Hold)**: パイプラインレジスタのクロックイネーブルを無効（`clk_en = 0`）にし、**現在の段のデータをそのまま保持**する。PC インクリメントも停止する。
- **バブル (Bubble / Invalidate)**: パイプライン段に `valid = 0`（無効フラグ / NOP）を注入し、**後続段を安全に空転**させる。

### 3.2 発生パターン詳細

```
                                [ ストール / バブル 発生パターン ]
                                               │
   ┌───────────────────┬───────────────────────┼───────────────────────┬───────────────────┐
   ▼                   ▼                       ▼                       ▼                   ▼
[ パターン 1 ]      [ パターン 2 ]          [ パターン 3 ]          [ パターン 4 ]      [ パターン 5 / 6 ]
EX メモリストール   Load-Use ハザード       単一イシュー片肺        [MA, INT] コミット  共有EUビジー /
(L1Dミス/バス待ち)  (3-bubble 挿入)         (Lane 1 バブル)         待機バブル          分岐ミス フラッシュ
```

#### パターン 1：メモリストール (L1D ミス / TLB ミス / L1D が要求を受け付けない時 / バスウェイト)
- **原因**: MA2 で、命令がそのサイクルに完了できないと判明した時。
- **制御挙動**:
  - 段間レジスタ（ADDR/MA1、MA1/MA2）は停止させない。クロックイネーブルも持たない。
  - 停止要求はレジスタで受け、次のサイクルに **`EX, ID3, ID2, ID1, IF2, IF1` をホールド**する。
  - その間に MA1・MA2 を通過する後続の MA 命令は無効とし、完了できなかった命令と合わせて最大 3 エントリの待機バッファにプログラム順で保持する。
  - 原因が解消したら、待機バッファの命令を古い順に ADDR/MA1 レジスタの入力へ戻し、MA1 から再実行する。L1D ミスを起こした命令自身は、リフィルの応答で完了する。
  - 待機中の命令より若いストアは、ストアバッファへ入れない。
  - **WB段**: すでに完了済みの先行命令は排出する。
  - ※他の core の独立パイプラインには一切波及しない。

#### パターン 2：ロード直後のデータ依存 (Load-Use Hazard)
- **原因**: MA（Load命令）の後続の命令が、ロードされたレジスタ `rd` を参照し、データがまだ得られていない場合。
- **制御挙動**:
  - ロードデータは Cycle 4（ALN）で整列され、Cycle 5（WB）でバイパスへ出る。
  - 直後の命令が参照する場合、キャッシュヒット時は **3 サイクルのバブル**となる（ロードの ADDR から参照する命令の EX まで 4 サイクル）。間に独立な命令が入れば、その分だけ短くなる。
  - 待つのは、対象のロードが MA1 か MA2 に在る間とする。ロードが ALN に在る時は待たず、次のサイクルに WB のバイパスを選ぶ。
  - ミスの時はパターン 1 に従い、応答が WB に出るまで待つ。

#### パターン 3：非互換ペア・依存競合による「Lane 1 片肺バブル」(Half-Width Bubble)
- **原因**:
  - `INT + INT`, `MA + MA` など非対称構成で並列実行できないペアの場合。
  - 同一フェッチペア内の2命令間に RAW / WAW 競合がある場合。
  - **MEM -> INT 依存（Load-to-Use）競合**:
    - 先行命令が MEM (Load) で、後続の INT がそのロード結果（`rd0`）を使用する場合。
    - MEM はメモリアクセスに 4 サイクル（ADDR・MA1・MA2・ALN）要するため、これを同時発行すると EX 段内で INT 側をストールさせ、かつ L1D キャッシュから ALU 入力への EX 間専用フォワーディング配線が必要となります。
    - このような EX 段内部の局所ストール制御パスおよび専用バイパス配線はチップ面積とクリティカルパス（1.5GHz）を著しく圧迫するため、**「同時発行を行わず ID2 で発行抑止する」** アプローチを採用します。
- **制御挙動**:
  - 先行命令 `inst0` のみ **Lane 0 で単独イシュー**。
  - **Lane 1 には「バブル（`valid = 0`）」を流す**。
  - フェッチ側は 1 命令分のみ PC を進め（`pc = pc + 4`）、後続命令 `inst1` は次サイクルの `inst0`（Lane 0）として持ち越す。
  - これにより、EX 段には余分なストール線やバイパス配線を一切作らず、大幅な配線削減とタイミングマージン確保を実現。

#### パターン 4：先行 MA と後続 INT のコミット順序調整 (Commit Wait)
- **原因**: 先行する MA の例外の有無は MA2（Cycle 3）まで確定しないが、後続の独立な INT は 1サイクルで演算を終える。
  - ※`MA` → `INT` の同時発行は未実装。
- **制御挙動**:
  - **Precise Exception 保証**: INT の演算結果は、先行する MA の例外の有無が確定するまで保持し、WB コミットを待機させる。
  - ヒットの時は MA2 で確定し、MA は ALN を経て WB へ進む。ミスと非キャッシュアクセスの時は、バスエラーの有無を含む応答まで待つ。
  - 先行 MA が例外を起こした場合、後続の命令はすべて無効化（スクワッシュ）する。

#### パターン 5：共有 EX (FP / SIMD) のビジーストール
- **原因**: 結果がまだ出ていない FP の命令の結果を使う命令、GPR に書く FP の演算、FP の待ち場所の空き待ち。
  - ※RVV / SIMD は未実装。
- **制御挙動**:
  - FPR に書く FP の演算は待ち場所に入って EX を出る。後ろの命令は、その結果を使わなければ先に進む（§9.1）。
  - GPR に書く FP の演算は、EX で FPU の応答を待つ。

#### パターン 6：分岐予測ミス / トラップによる「全段フラッシュ (Pipeline Clear)」
- **原因**: 分岐命令の予測失敗、または ECALL / 外部割り込みの発生。
- **制御挙動**:
  - 誤ってフェッチ・デコード中の後続命令をすべて破棄。
  - **`IF1, IF2, ID1, ID2, ID3, EX` の全パイプラインレジスタにバブル（`valid = 0` / 同期クリア）を一括注入**。
  - 正しい分岐先 PC またはトラップベクタ（`mtvec`）からフェッチを再開。

---

### 3.3 非対称デュアルイシュー & レーン制御マトリクス

| 先行命令 (inst0) | 後続命令 (inst1) | 成立条件 | Lane 0 (先行) | Lane 1 (後続) | INT-EU 駆動 | MA-EU 駆動 | 消費命令数 |
| :--- | :--- | :--- | :--- | :--- | :---: | :---: | :---: |
| **INT** | **MA** | `inst1.rs != inst0.rd`<br>MA-EU 非ストール | `inst0` (INT) | `inst1` (MA) | `int_en_l0 = 1` | `ma_en_l1 = 1` | 2命令 |
| **MA** | **INT** | `inst1.rs != inst0.rd` (※RAWなし：MEM結果を使うINTはEXストール配線排除のため同時発行禁止)<br>`inst1.rd != inst0.rd` (WAWなし)<br>MA-EU 非ストール | `inst0` (MA) | `inst1` (INT) | `int_en_l1 = 1` | `ma_en_l0 = 1` | 2命令 |
| **INT** | **INT** | - (単独イシュー) | `inst0` (INT) | バブル (`valid=0`) | `int_en_l0 = 1` | 0 | 1命令 |
| **MA** | **MA** | - (単独イシュー) | `inst0` (MA) | バブル (`valid=0`) | 0 | `ma_en_l0 = 1` | 1命令 |
| **INT / MA** | **FP / SIMD** | 共有ユニット利用可能時 | `inst0` | `inst1` (FP/SIMD) | `int/ma_en_l0` | 共有イネーブル | 2命令 |
| 依存あり | 依存あり | RAW / WAW 競合発生時（特に MEM$\to$INT） | `inst0` | バブル (`valid=0`) | - | - | 1命令 |

- ※`MA` $\to$ `INT` の同時発行は未実装。

---

## 4. 全体ブロック図 (Comprehensive Block Diagram)

以下はプロセッサ全体の結線と制御・データフローを示すブロック図です。

```mermaid
flowchart TB
    subgraph Interrupt_Subsystem ["割り込み・システム制御 (Interrupts & Platform)"]
        EXT_IRQ["外部割り込みピン"] --> PLIC["PLIC (外部割り込み調停)"]
        CLINT["CLINT (Timer / IPI)"]
        PLIC -->|"MEIP / SEIP (Hart 0 Kernel優先)"| CSR0
        PLIC -.->|"MEIP / SEIP"| CSR1
        PLIC -.->|"MEIP / SEIP"| CSR2
        CLINT -->|"MTIP / MSIP (Hart 0/1/2)"| CSR_ALL["CSR Units (0/1/2)"]
    end

    subgraph Core_Pipes ["各 core 専用パイプライン (Hart 0 / 1 / 2)"]
        subgraph FrontEnd ["Front-End (各 core 独立)"]
            PC_BPU["PC Gen & BPU<br/>(BTB/BHT/RAS)"] --> IF1_IF2["IF1 / IF2<br/>(L1I Fetch)"]
        end

        subgraph Decode_RF ["Decode & Operand Preparation (ID1, ID2, ID3)"]
            IF1_IF2 --> ID1["ID1段<br/>・固定フィールド無条件RegFile要求<br/>・基本デコード"]
            ID1 --> ID2["ID2段<br/>・RegFileアレイアクセス<br/>・並列RAW/WAW判定 & イネーブル決定"]
            ID2 --> ID3["ID3段<br/>・Bypass/Forwarding注入<br/>・Lane 0 / Lane 1 オペランド確定"]
            
            HAZ["Hazard / Stall Unit<br/>(Load-use / Mispredict / EX-Stall)"] <--> ID1
            HAZ <--> ID2
            HAZ <--> ID3
        end

        subgraph Private_EX ["専用実行ユニット (Dedicated)"]
            ID3 -->|"Lane 0 バス (inst0)"| INT_EU["INT-EU (ALU)<br/>[1-cycle]<br/>int_en_l0 / int_en_l1"]
            ID3 -->|"Lane 1 バス (inst1)"| INT_EU
            ID3 -->|"Lane 0 バス (inst0)"| MA_EU["MA-EU (AGU)<br/>[ADDR -> MA1 -> MA2 -> ALN]<br/>ma_en_l0 / ma_en_l1"]
            ID3 -->|"Lane 1 バス (inst1)"| MA_EU
        end

        subgraph Core_WB ["Writeback & Commit"]
            INT_EU --> WB["WB段 (Commit / GPR更新)<br/>Lane 0(先行) 例外時に Lane 1(後続) をスクワッシュ"]
            MA_EU --> WB
        end

        %% EXからのストールフィードバック
        MA_EU -.->|"EX Stall (L1D Miss等)"| HAZ
        HAZ -.->|"Freeze (Hold)"| ID3
        HAZ -.->|"Freeze (Hold)"| ID2
        HAZ -.->|"Freeze (Hold)"| ID1
        HAZ -.->|"Freeze (Hold)"| FrontEnd
    end

    subgraph Shared_EX_Units ["共有実行ユニット (Shared EX Blocks)"]
        ARBITER_FP["FP/SIMD Request Arbiter<br/>(調停 & スケジューラ)"]
        ID3 -.->|"Lane 1: FP要求 (Hart 0/1/2)"| ARBITER_FP
        ID3 -.->|"Lane 1: SIMD要求 (Hart 0/1/2)"| ARBITER_FP

        ARBITER_FP --> FP_EU1["FP-EU1 (単精度/倍精度 FADD/FMUL)<br/>[固定レイテンシ]"]
        ARBITER_FP --> FMA_EU1["FMA-EU1 (積和演算 FMA)<br/>[固定レイテンシ]"]
        ARBITER_FP --> CFP_EU1["CFP-EU1 (FDIV/FSQRT)<br/>[可変レイテンシ]"]
        ARBITER_FP --> SIMD_EU1["SIMD-EU1 (RVV Vector ALUs)<br/>+ 専用 Vector RegFile"]

        FP_EU1 -.->|"完了データ / Tag"| WB
        FMA_EU1 -.->|"完了データ / Tag"| WB
        CFP_EU1 -.->|"完了データ / Tag"| WB
        SIMD_EU1 -.->|"完了データ / Tag"| WB
    end

    subgraph MMU_Subsystem ["MMU & アドレス変換 (MMU Subsystem)"]
        IF1_IF2 -->|"VADDR (Fetch)"| L1_ITLB["L1-ITLB (8 ent × 3)"]
        MA_EU -->|"VADDR (Load/Store)"| L1_DTLB["L1-DTLB (8 ent × 3)"]

        L1_ITLB -->|"ITLB Miss"| TLB_ARB["TLB Miss Arbiter"]
        L1_DTLB -->|"DTLB Miss"| TLB_ARB
        TLB_ARB --> L2_TLB["Shared L2-TLB (256 ent)"]
        L2_TLB -->|"L2-TLB Miss"| PTW["Hardware Page Table Walker (PTW)"]
    end

    subgraph Memory_Hierarchy ["メモリ階層 (Memory & Cache Subsystem)"]
        L1_ITLB -->|"PADDR"| L1I["L1I Cache (16KB × 3)"]
        L1I --> IF1_IF2

        L1_DTLB -->|"PADDR"| L1D["L1D Cache (16KB × 3)"]
        MA_EU <-->|"Load Data / Store"| L1D

        COH["L1D Coherence / Snoop Controller"] <--> L1D

        L1I -->|"L1I Refill"| L2_ARB["L2 Cache Arbiter / Crossbar"]
        L1D -->|"L1D Miss / Evict"| L2_ARB
        PTW -->|"PTE Fetch"| L2_ARB

        L2_ARB <--> L2_CACHE["Shared L2 Cache (256KB)"]
        L2_CACHE <--> BIU["Bus Interface Unit (AXI4 64/128-bit)"]
    end

    BIU <--> EXT_MEM["外部メインメモリ / システムバス"]

    %% 制御信号・バイパス
    WB -.->|"Forwarding / Bypass"| ID3
    CSR0 <-->|"特権制御 / トラップ / PCリダイレクト"| FrontEnd
```


---

## 5. 主要インタフェース & 制御バス仕様

| 送信元ユニット | 受信先ユニット | バス・信号群 | 種別 | 説明 |
| :--- | :--- | :--- | :--- | :--- |
| **PLIC / CLINT** | **CSR Unit (Hart 0..2)** | `irq_m_ext`, `irq_s_ext`, `irq_timer`, `irq_sw` | 制御 | 各Hartへの非同期割り込み要求線 |
| **CSR Unit** | **PC Gen / Hazard** | `trap_valid`, `trap_target_pc`, `mret_sret_pc` | 制御 | トラップ発生・復帰時のフェッチPC切り替え & パイプラインフラッシュ |
| **MA段 (EX)** | **Hazard Unit** | `ex_stall` (L1D miss, bus busy) | 制御 | **EX段からのストール通知。上流（ID3, ID2, ID1, IF2, IF1）をホールド** |
| **Hazard Unit** | **IF / ID1 / ID2 / ID3** | `stall_fetch`, `stall_id1`, `stall_id2`, `stall_id3` | 制御 | パイプラインレジスタのイネーブル停止（クロックホールド） |
| **Hazard Unit** | **ID3 / EX** | `bubble_lane1`, `insert_load_use_bubble` | 制御 | 単一イシュー時やロードユース時のバブル（valid=0）注入線 |
| **ID2段** | **EX段 (INT/MA)** | `int_en_l0/l1`, `ma_en_l0/l1` | 制御 | **EXユニットのレーン選択駆動イネーブル信号** |
| **ID1段** | **RegFile** | `raddr_inst0_rs1/rs2`, `raddr_inst1_rs1/rs2` | アドレス | **命令固定ビット直結（MUXなし）の読み出しアドレス** |
| **ID1段** | **Shared FP/SIMD Arbiter** | `req_valid`, `hart_id[1:0]`, `op_type`, `operands` | データ/制御 | FP/SIMDユニット利用要求とオペランド |
| **Shared FP/SIMD** | **Hazard Unit** | `unit_busy`, `stall_thread[2:0]` | 制御 | ユニットビジー通知による該当 core のイシューストール |
| **Shared FP/SIMD** | **WB段 (Commit)** | `resp_valid`, `hart_id[1:0]`, `dest_reg`, `res_data` | データ/制御 | 演算完了結果の各 core の Writeback段への返却 |
| **MA段 (AGU)** | **L1-DTLB / L1D** | `req_valid`, `vaddr[63:0]`, `wdata[63:0]`, `mem_op` | データ/制御 | ロード・ストア要求 |
| **L1D Cache** | **Coherence Unit** | `snoop_req`, `snoop_resp`, `invalidate_line` | 制御 | core 間キャッシュ一貫性維持信号 |
| **TLB / PTW** | **L2 Cache Arbiter** | `ptw_req_addr`, `ptw_data_resp` | データ/制御 | ページテーブルエントリ（PTE）フェッチ要求 |
| **L1I / L1D** | **L2 Cache Arbiter** | `l2_req_valid`, `l2_req_type`, `line_addr`, `wline` | データ/制御 | キャッシュライン（64Byte）のリフィルおよびライトバック |

---

## 6. 実装フェーズとロードマップ

1. **フロントエンド & ID多段化 (Phase 1)**:
   - `ID1 -> ID2 -> ID3` 段レジスタの配備。
   - ID1での固定ビット RegFile 要求、ID2での並列ハザード検査と `int_en_l0/1`, `ma_en_l0/1` 生成、ID3でのフォワーディング結合。
2. **EXストールバックプレッシャー & バブル制御配線 (Phase 2)**:
   - パターン1〜6に基づく、MA-EU (L1Dミス) $\to$ Hazard Unit $\to$ ID3/ID2/ID1/IF2/IF1 のホールド制御線およびバブル注入線の完全結線。
3. **コミット & 例外順序調停 (Phase 3)**:
   - Lane 0 (先行 MA) 例外発生時の Lane 1 (後続 INT) 即座スクワッシュ機構の検証。
4. **共有ユニット調停 & MMU統合 (Phase 4)**:
   - FP/SIMD 調停器、L1/L2 TLB、およびハードウェアPTWの接続。
5. **コヒーレンシ & L2キャッシュ統合 (Phase 5)**:
   - 3 core 間の一貫性制御と共有L2キャッシュの統合検証。

---

## 7. 特権アーキテクチャ & CSR詳細仕様 (Privileged Architecture & CSRs)

Sukuna-RISC は、UNIX系OS（Linux, FreeBSD）およびリアルタイムOSの実行を可能とするため、RISC-V Privileged Architecture v1.12 に準拠した Machine (M), Supervisor (S), User (U) の3つの特権モード、トラップ委譲機構、および仮想記憶制御レジスタを実装しています。

### 7.1 サポート特権モード & 状態遷移
- **Machine Mode (`priv_mode = 2'b11`)**: 最上位特権。リセット時の初期状態。全CSRへのフルアクセス権限。
- **Supervisor Mode (`priv_mode = 2'b01`)**: OSカーネル実行モード。仮想記憶（Sv39）管理、S-mode例外処理。
- **User Mode (`priv_mode = 2'b00`)**: ユーザアプリケーション実行モード。特権CSRアクセス禁止。

```
       +---------------------------------------------+
       |                  M-Mode                     |
       |  (mtvec, mepc, mcause, mtval, mstatus)      |
       +---------------------------------------------+
             | MRET                  ^ Traps / ECALL
             v (Restore MPP/MPIE)    | (M-delegated=0)
       +---------------------------------------------+
       |                  S-Mode                     |
       |  (stvec, sepc, scause, stval, sstatus, satp)|
       +---------------------------------------------+
             | SRET                  ^ Traps / ECALL
             v (Restore SPP/SPIE)    | (M-delegated=1)
       +---------------------------------------------+
       |                  U-Mode                     |
       |             (User Programs)                 |
       +---------------------------------------------+
```

### 7.2 CSR (Control and Status Register) レジスタマップ

各Hart（core）は独立した `sukuna_csr_unit` を保持します。

| アドレス | レジスタ名 | 権限 | 説明 |
| :--- | :--- | :--- | :--- |
| `0x300` | `mstatus` | M (RW) | マシンステータス (MIE, MPIE, MPP, FS, SUM, MXR, TVM, TW, TSR) |
| `0x301` | `misa` | M (RO) | アーキテクチャ構成 (`RV64IMAFDSU`, 64'h80000000_00141129) |
| `0x302` | `medeleg` | M (RW) | 例外委譲レジスタ (16-bit, S-modeへ委譲する例外ビット) |
| `0x303` | `mideleg` | M (RW) | 割り込み委譲レジスタ (16-bit, S-modeへ委譲する割り込みビット) |
| `0x304` | `mie` | M (RW) | マシン割り込みイネーブル (MEIE, MTIE, MSIE) |
| `0x305` | `mtvec` | M (RW) | マシントラップベクタ基底アドレス (Direct / Vectored) |
| `0x306` | `mcounteren` | M (RW) | S/U モードカウンタ (`cycle`/`time`/`instret`) 許可マスク |
| `0x30A` | `menvcfg` | M (RW) | 環境設定 CSR (`CBCFE[6]`, `CBIE[5:4]`, WARL: `CBIE=2'b10`→`2'b00`) |
| `0x340` | `mscratch`| M (RW) | マシン作業用スクラッチレジスタ (64-bit) |
| `0x341` | `mepc` | M (RW) | マシン例外発生PC (トラップ時保存先) |
| `0x342` | `mcause` | M (RW) | マシントラップ原因コード (MSB=割り込みフラグ, [4:0]=Cause) |
| `0x343` | `mtval` | M (RW) | マシントラップ付加情報 (不正アドレス / 不正命令コード) |
| `0x344` | `mip` | M (RO/W) | マシン割り込み保留 (外部PLIC/CLINT入力およびソフトウェア割り込み) |
| `0xF14` | `mhartid` | M (RO) | ハードウェア hart ID (`0`, `1`, `2`) |
| `0x100` | `sstatus` | S (RW) | `mstatus` のS-mode射影マスクビュー (`SIE, SPIE, SPP, FS, SUM, MXR`) |
| `0x104` | `sie` | S (RW) | `mideleg` で委譲されたS-mode割り込みイネーブル (`SEIE, STIE, SSIE`) |
| `0x105` | `stvec` | S (RW) | スーパーバイザトラップベクタ基底アドレス |
| `0x106` | `scounteren` | S (RW) | U モードカウンタ許可マスク |
| `0x10A` | `senvcfg` | S (RW) | スーパーバイザ環境設定 CSR (U-mode 用 `CBCFE[6]`, `CBIE[5:4]`) |
| `0x140` | `sscratch`| S (RW) | スーパーバイザ作業用スクラッチレジスタ (64-bit) |
| `0x141` | `sepc` | S (RW) | スーパーバイザ例外発生PC |
| `0x142` | `scause` | S (RW) | スーパーバイザトラップ原因コード |
| `0x143` | `stval` | S (RW) | スーパーバイザトラップ付加情報 |
| `0x144` | `sip` | S (RW) | スーパーバイザ割り込み保留 (`SEIP, STIP, SSIP`) |
| `0x180` | `satp` | S (RW) | ページテーブルルートアドレス & MMUモード (`MODE[63:60], ASID[59:44], PPN[43:0]`) |

### 7.3 レーン固定デュアルイシューにおける特権命令不変条件 (Single-Issue Invariant)

パイプライン内の特権状態の整合性を保証するため、特権命令およびCSR操作命令には厳格な単一発行規則を適用します：
1. **Lane 0 固定単一イシュー**:
   - `opcode == 7'b1110011` (SYSTEM) を検出した場合、ID1段において `id1_type0_o <= TYPE_NONE` を強制。
   - ID2段において `can_dual` 判定を抑制し、後続命令（Lane 1）にハーフ幅バブル (`id2_valid1_o = 0`) を注入。
   - フェッチ消費ステップを 1 (`consume_step = 1`) に制限し、次サイクルに後続命令を Lane 0 で再フェッチ。
2. **投機的CSR汚染の完全防止 (WB Commit Separation)**:
   - **EX段**: CSRレジスタのゼロ遅延組み合わせ読み出し（`csr_raddr_o` $\to$ `csr_rdata_i`）およびアクセス権限チェック（`csr_illegal_i`）。
     - ※今の実装では周波数のために段を分けており、EX 段の CSR 読み出しは 2 サイクル（1 サイクル目で `u_csr` の組み合わせ出力を `csr_rdata_q` / `csr_illegal_q` FF に登録して 1 サイクルストールし、2 サイクル目で RMW 演算と WB 送出を行う）。
    - `minstret`・`instret` の命令は、先行命令がすべて EX と MA を出た後、さらに 2 サイクル待ってから読みます。最後の先行命令がコミットして数えられるまでの時間で、読み出し値は先行命令をすべて含みます。
   - **WB段**: 命令が先行例外なしで確定コミットした瞬間にのみ、CSRレジスタアレイへの書き込みコミット（`csr_commit_wen_o`）を実行。
   - これにより、EX段以前のストールや先行命令例外によるCSR破壊を完全に防止。

### 7.4 トラップ・リターン・仮想記憶切り替えフロー
- **例外発生 (`ECALL`, `EBREAK`, `PAGE_FAULT`, `ILLEGAL_INST`)**:
  - WB段でコミット時に `trap_valid_o = 1` を発行。
  - レジスタファイルへのコミット（Port 0/1/2）を即座に抑止。
  - `u_csr` が `mideleg`/`medeleg` に基づき M-Mode / S-Mode トラップ先を自動判定し、`mepc`/`sepc` と `mcause`/`scause` を保存。
  - `trap_flush_o = 1` を出力し、上流パイプライン段（`IF1`〜`EX`）をすべてフラッシュ。
  - `trap_target_pc_o` (`mtvec`/`stvec`) を IF1 段へ直結し、次サイクルからトラップハンドラを実行。
- **特権復帰 (`MRET`, `SRET`)**:
  - WB段で `mret_valid_o` / `sret_valid_o` を発行。
  - 特権レベルを `MPP` / `SPP` から復帰、割り込みイネーブルを `MPIE` / `SPIE` から復帰。
  - パイプラインをフラッシュし、フェッチPCを `mepc` / `sepc` にリダイレクト。
- **仮想記憶切り替え (`satp` 書換 / `SFENCE.VMA`)**:
  - WB段で `satp` の更新がコミットされた瞬間に `trap_flush_o` をアサートし、IF1のPCを `PC + 4` にリダイレクト。
  - MMUおよびTLBの古いアドレスマッピングによるパイプライン内の先行フェッチ命令を完全にパージ。

---

## 8. 標準 RISC-V `Zicbom`（キャッシュブロック管理拡張）

DMA（GPU / Ethernet / SDXC 等、AXI4 経由で DDR4 に直接アクセスしハードウェア I/O コヒーレンシ非搭載のデバイス）とのソフトウェアキャッシュ整合を RISC-V 標準命令で完結させるため、**`Zicbom` 拡張（キャッシュブロック長 = 64B）** を完全実装しています。

### 8.1 サポート命令とエンコーディング
`MISC-MEM`（`opcode = 7'b0001111`, `funct3 = 3'b010`, `rd = 5'b00000`, `rs1` = 仮想アドレス）の 3 命令をサポートします（`cbo.zero` (`imm12 = 12'h004`, `Zicboz`) および不正な `imm12` / `rd != 0` は Illegal Instruction 例外 cause 2、`mtval = inst32` を送出）：

| 命令 | エンコーディング (`rs1=0`) | `imm12` | 作用対象 |
| :--- | :---: | :---: | :--- |
| **`cbo.inval`** | `0x0000200F` | `12'h000` | 全 Hart L1D + 共有 L2 の対象 64B ラインを破棄（M-mode または `CBIE=2'b11` 時は**書き戻しなし真の破棄**、`CBIE=2'b01` 時は `cbo.flush` 実行） |
| **`cbo.clean`** | `0x0010200F` | `12'h001` | 共有 L2 でヒットかつ Dirty なら 64B ラインを DDR4 へ AXI4 書き戻しし Dirty クリア（Valid 維持）。Miss / Clean は無動作 |
| **`cbo.flush`** | `0x0020200F` | `12'h002` | 全 Hart L1D を無効化し、共有 L2 でヒットかつ Dirty なら 64B ラインを DDR4 へ AXI4 書き戻しして Valid/Dirty クリア（Clean ヒットは Valid クリアのみ、Miss は L1D 無効化のみ） |

### 8.2 `menvcfg` (`0x30A`) / `senvcfg` (`0x10A`) CSR 仕様と特権制御
- 実装ビット（他ビットは RO 0 / WARL）：
  - **`CBCFE` (`bit [6]`)**: `1` で下位特権モードの `cbo.clean` / `cbo.flush` を許可、`0` で Illegal Instruction（cause 2）。
  - **`CBIE` (`bits [5:4]`)**:
    - `2'b00`: 下位特権モードの `cbo.inval` で Illegal Instruction（cause 2）。
    - `2'b01`: 下位特権モードの `cbo.inval` を **flush (`cbo.flush`) として実行**（Dirty データを書き戻してから無効化）。
    - `2'b10`: 予約値（WARL により書込時は `2'b00` に正規化）。
    - `2'b11`: 下位特権モードの `cbo.inval` を **真の破棄（書き戻しなし）として実行**（RX DMA バッファに古い Dirty L2 ラインが上書きされる事故を防止）。
- リセット値は `0`。`menvcfg` / `senvcfg` への書込コミット時はパイプラインフラッシュを発行し、直後の `cbo.*` 命令から即座に新設定を反映します。
- 特権モード別挙動（RISC-V Zicbom §2.1 準拠）：
  - **M-mode (`2'b11`)**: `menvcfg`/`senvcfg` によらず 3 命令すべて許可（`cbo.inval` は常に真の破棄）。
  - **S-mode (`2'b01`)**: `menvcfg.CBCFE` / `menvcfg.CBIE` で制御。
  - **U-mode (`2'b00`)**: `menvcfg` と `senvcfg` の階層制御（いずれかが `0`/`00` ならトラップ、非トラップ時にいずれかが `CBIE=01` なら flush、双方 `11` のとき真の破棄）。

### 8.3 アドレス変換・例外・PMA 規則（RISC-V Zicbom §2.3 準拠）
- **アドレス**: `rs1` を仮想アドレス（VA）として使用し、64B 境界アラインされたキャッシュブロック `{PA[39:6], 6'b0}` に作用します。アドレス非整列例外（cause 4/6）は発生しません。
- **Sv39 変換 & `MPRV`**: DTLB 経由で Sv39 変換を実行し、M-mode バイパスおよび `mstatus.MPRV=1` 時の `MPP` 変換を通常ロード/ストアと同一に尊重します。
- **ページ権限検査**:
  - `cbo.clean` / `cbo.flush` / `cbo.inval`（全モード共通）: RISC-V CMO 仕様 §2.3 に準拠し、読出または書込権限（`A=1`, `U/SUM`, `R || (MXR && X)`）を検査し、**Dirty ビット（`D`）は検査・更新しません**（読出専用ページや `D=0` ページでも `cbo.inval` が成功します）。
  - いずれの権限違反・未マップ・非正規 VA でも **Store/AMO Page Fault（cause 15）** を送出し、`mtval`/`stval` には `rs1` の元仮想アドレスを格納します。
- **非キャッシュ／非 DDR 物理アドレス (PMA)**: 変換後 PA が DDR4 ウィンドウ外（`PA < 0x8000_0000` または `PA >= 0xC000_0000`：BootROM/OCM/CLINT/PLIC/MMIO 等）の場合、L2 要求・AXI トラフィックを一切発行せず安全な no-op として即座にリタイアします。

### 8.4 キャッシュ階層動作と同期完了保証
1. **ローカルストアバッファ排出**: EX 段で CBO 発行前に、当該 Hart 自身の L1D ストアバッファが空になり、当該 Hart の L2 への書込（ストアと CBO）が終わるまで待機し（`l1d_sbuf_empty_i`）、先行ストアが L2 に反映済みであることを保証します。他の Hart の書込は待ちません（§10 の「ストアの排出の待ちと L2 の調停」）。
2. **全 Hart L1D 無効化ブロードキャスト**: `cbo.inval` および `cbo.flush` 実行時、共有 `sukuna_l2_cache` が `back_inv_valid_o` を発行し、`sukuna_l1d_coherence` 経由で**全 Hart の L1D キャッシュ**および LR/SC 予約から対象 64B ラインを無効化します。
3. **共有 L2 キャッシュ作用と同期完了**:
   - `cbo.clean`: Hit & Dirty 時のみ 4-beat 128-bit AXI4 書き戻しを実行し、`B` 応答完了＋L2 Dirty ビットクリア後に完了応答を返却。
   - `cbo.flush`: 全 Hart L1D 無効化＋Hit & Dirty 時は AXI4 書き戻し `B` 応答完了＋L2 Valid/Dirty クリア（Clean Hit / Miss 時は L1D スヌープ同期 2 サイクル待機）後に完了応答を返却。
   - `cbo.inval`（真の破棄）: 全 Hart L1D 無効化＋L2 Hit 時は**AXI4 書き戻しなしで** Valid/Dirty クリア＋L1D スヌープ同期完了後に完了応答を返却。
4. パイプラインは `cbo.*` の完了応答を受信するまで後続命令の MA-EU 投入を抑止（`ma_busy`）するため、`cbo.*` リタイア直後のロードや MMIO ドアベル書込は常にキャッシュ操作完了後として観測されます。

---

## 9. RV64FD 完全 IEEE-754 準拠共有 FPU

UltraScale+ 版の全 hart 共有の FPU（`sukuna_fp_pipe.v`）および FPR（`sukuna_fregfile.v`, 1W3R `am_ram_dist` LUTRAM）は、**全 RV64FD 命令**について IEEE-754-2008 / RISC-V RV64FD 仕様に完全準拠しています（全 5 丸めモード `RNE/RTZ/RDN/RUP/RMM` + 動的 `rm=3'b111`→`fcsr.frm`、不正 `rm >= 5` トラップ、`.S` 厳格 NaN-boxing、正規 qNaN、非正規化数入出力、after-rounding tininess 判定、および 5 種 `fflags` [`NV/DZ/OF/UF/NX`] の `fcsr` 累積）：

FPU は 1 サイクルに 1 命令を hart の順番（round robin）で受けるパイプラインです。止まりも取り消しも無く、受けた命令は決まったサイクル数の後に応答を返します（受けたサイクルを 0 とする長さは `sukuna_fp_len.v`）。

| 命令 | 長さ（サイクル） |
| :--- | :---: |
| `FMV.X.W/D`, `FMV.W/D.X`, `FSGNJ/N/X`, `FCLASS` | 2 |
| `FEQ`, `FLT`, `FLE` | 3 |
| `FMIN`, `FMAX`, `FCVT.D.S` | 5 |
| `FCVT.S.D` | 6 |
| `FCVT.W/WU/L/LU.S/D` | 6 |
| `FCVT.S/D.W/WU/L/LU` | 7 |
| `FADD`, `FSUB`, `FMUL`, `FMADD`, `FMSUB`, `FNMSUB`, `FNMADD` | 17 |
| `FDIV`（`.S` / `.D`） | 34 / 63 |
| `FSQRT`（`.S` / `.D`） | 33 / 62 |

- `FADD`/`FSUB`（`a * 1.0 ± b`）と `FMUL`（`a * b + (sign(a)^sign(b))*0.0`）は、53×53 の乗算（106 bit の積を保持）を使う単一丸めの FMA のデータパスを通ります。
- 丸めをする命令は、出口の 3 段の丸め器を共有します。除算と平方根はパイプラインの脇で 1 つずつ進み、残り 17 サイクルで FMA の出口の枠を取ります。
- `FMIN`/`FMAX` は `-0.0 < +0.0`、双方 NaN の時は正規 qNaN、sNaN の時だけ `NV`。`FEQ` は sNaN の時だけ `NV`、`FLT`/`FLE` は全ての NaN で `NV`。`FMV.X.W` を除く全ての `.S` の命令で厳格な NaN-boxing の確認をします。
- **特権・状態連動**: `mstatus.FS == 2'b00` では全 FP 命令が Illegal Instruction（cause 2）トラップします。`mstatus.FS = 2'b11`（Dirty, `SD=1`）にするのは、FPR に書く演算を数えた時、FP のロードが FPR に書く時、GPR に書く FP の演算がフラグを立てて commit する時、`fflags`/`frm`/`fcsr` への CSR の書き込みの時です。`fcsr.fflags` は結果を受けたサイクルに足します。CSR の命令は先行する FP の命令を待つので、直後の `csrr` でも新しい値が読めます。

### 9.1 FP の演算の追い越し

- **FPR に書く演算**（FMV.W/D.X、FSGNJ、FMIN/MAX、FCVT の FPR 行き、四則、積和、平方根）は、EX を出て hart ごとの 2 個の待ち場所に入ります。先行するメモリアクセスが例外を起こさないと分かった時に確定し、確定した物だけを FPU に出します。FPU への要求は確定の FF から作るので、先行するアクセスを待った物は、確定の次のサイクルに出ます。確定していない物は trap で捨てます。確定した時に `minstret` に数えます。trap は確定した物を取り消しません。
- **pending の印**: 待ち場所か FPU に書き手の居る FP レジスタには印が付きます。後ろの命令が印の付いたレジスタを源か書き先にする時は、ID で調べて EX の入口の FF で待ちます。応答のサイクルの次のサイクルには、値は結果のレジスタ（R）から直接使えます。印に当たらない命令は、FP の演算を追い越して進みます。rd の待ちと FP のロードの判定は、ID の解読を待たないように古い側の命令の opcode だけで決めます。ID で例外になる命令は書き先が無いので、その rd の待ちは EX に入った次のサイクルに落とします。
- **結果の書き込み**: 応答は R に受け、次のサイクルに FPR に書きます。
- **FPR の書き込み口は 1 つ**（R と lane 1 の FP のロード）。重なる時はロードが譲ります。
  - EX の FP のロードは、4 サイクル先に FPU が書くと分かっていれば待ちます。
  - MA で応答が来た FP のロードは、FPU の書き込みと重なる間は保持します（非キャッシュのロードの要求は繰り返しません）。
  - 再実行する FP のロードは、重なる時は L1D への要求を 1 回見送ります。
  - 長さ 2 の演算は、FP のロードが S1 に居る間は出しません。要求は出したまま FPU が受けない形（`req_block_i`）なので、その cycle は順番が後ろの hart の要求も受けません。出せなかった次は FP のロードを 1 サイクル待たせ、演算が負け続けないようにします。
- **GPR に書く演算**（FMV.X、FCVT の整数行き、比較、FCLASS）は EX で応答を待ち、今までどおり WB で commit します。
- **CSR**: `fflags`・`fcsr` の命令は、pending の印が無くなり、フラグを足し終わるまで待ちます。全ての CSR の命令は、数えていない FP の演算が無くなるまで待ちます。
- 待ちは EX の停止の条件を増やさず、ロードの待ちと同じ FF（`lu_wait_any_q`）にまとめます。

---

## 10. 割り込み・PMA・バスエラー・特権動作の詳細仕様

Sukuna-RISC（UltraScale+ 版）における精密割り込み、キャッシュ整合、PMA、バスエラー伝播、および特権・CSR・MMU の動作仕様は以下のとおりです：

- **精密割り込み & キャッシュ整合**:
  - EX 段 `int_pc_q` を `!int_busy` でゲートし、複数サイクル整数命令（`sll`/`srl`/`sra`/`mul*`/`div*`/`rem*`）の WB 到達サイクルに割り込みが発生しても結果破棄時の `mepc`/`sepc` が常に当該命令を指すことを保証。
  - L1I `refill_start` 時に victim way の `valid_q[miss_idx]` を即座にクリアし、書き込みの途中や `fence.i` による中断での新タグ＋旧データ混在ヒットを防止。
  - EX 割り込みプリエンプト時に委譲判定（`l0_force_irq_deleg_q`）を `l0_force_irq_cause_q` と同期ラッチし、S 委譲割り込みと M 割り込みの競合を防止。
  - AXI4 BIU の 512-bit キャッシュライン応答を常に 4 本のラッチ済みビートバッファ `{rdata_buf3_q..rdata_buf0_q}` から出力（`RVALID=0` 後の `m_axi_rdata` 非依存）。
  - PLIC の Claim 読出しで `pending_q && !claimed_q` を原子的に再検証し、Claim 成立時に同一 ID を保持する全コンテキスト候補と進行中スキャンを無効化（および Complete 時の対象コンテキスト enable 検証）。
- **ストアの排出の待ちと L2 の調停**:
  - システム命令（CSR 命令、`ecall`、`ebreak`、`mret`、`sret`、`wfi`、`fence`、`fence.i`、`sfence.vma`）、ID で例外が決まった命令、例外になる FP／CBO 命令、非整列ターゲットの分岐、`LR`／`SC`／AMO／CBO は、EX 段で自 hart の先行ストアが L2 に反映されるまで待ちます。
  - 待つ物は、自 hart の L1D ストアバッファ、L2 arbiter の段レジスタにある自 hart の書込と CBO、L2 の中にある自 hart の書込と CBO だけです（L2 が処理中の要求の source ID で hart を分ける）。他の hart の書込は待ちません。
  - 割り込みの受け付けはストアの排出を待ちません（先行する MA 命令と WB の完了を待つ）。
  - L2 arbiter は PTW を最優先とし、次に L1D、CBO、L1I の順です。ただし L1D を受け付けた時に CBO か L1I の要求が待っていたら、次の回（PTW を除く）は CBO／L1I の番になります（CBO が L1I より先）。ストアを止めずに続ける hart があっても、他の hart の命令の refill と CBO は待たされ続けません。AMO のロックで隠れた CBO は番を取りません。同じ種類の中の hart は round robin で選びます。
- **フル物理アドレス PMA & バスエラー伝播**:
  - `sukuna_defines.vh` に `SUKUNA_DDR_BASE = 40'h00_8000_0000` / `SUKUNA_DDR_END = 40'h00_C000_0000` を定義し、AGU の `is_uncached` と Zicbom `cbo_line_is_ddr` をフル PA 範囲比較化。オンチップ CLINT/PLIC デコードも `sel_addr[63:32] == 0` を要求し、4 GiB 超 PCIe 64-bit MMIO とのエイリアシング・誤キャッシュを防止。
  - BIU → L2 → L2 Arbiter → L1D/L1I/PTW → AGU/IF2/MMU へキャッシュラインリフィル時の AXI4 `rresp` エラーを完全伝播し、DECERR/SLVERR 時にエラーラインを L2/L1D/L1I/TLB へ未登録としたうえで精密アクセスフォルトを送出：
    - ロード / LR: Load Access Fault（cause 5、`mtval` = 仮想アドレス）
    - ALU AMO（`amoadd.d` 等）: Store/AMO Access Fault（cause 7、`mtval` = 仮想アドレス、AMO ロック即解放）
    - 命令フェッチ: Instruction Access Fault（cause 1、`mtval` = フェッチ PC）
    - Sv39 PTW ページテーブル読出し: 要求種別に応じた Access Fault（I-fetch: cause 1、Load: cause 5、Store/AMO/CBO: cause 7、`mtval` = 仮想アドレス）
  - **非同期ライト系バスエラー方針（RISC-V Unprivileged §1.6 / Privileged §3.6・§3.6.1 準拠）**:
    - **(a) ストア・ライトミス時のリフィル（write-allocate）バスエラー**: **例外なし（精密／不精密とも非発行）・エラーログ CSR なし**。L2 はライン登録を抑止（`is_refill_wr` 無効化・`victim_ptr_q` 非更新）し、汚染ラインがキャッシュへ登録されることを防止します。L1D は 4 エントリ・ライトスルーストアバッファを持つためストア命令は L2 リフィル前にリタイア済みであり、RISC-V Unprivileged §1.6（精密例外境界）および Privileged §3.6 / §3.6.1（PMA 領域契約）上、リタイア後の非同期ストアエラーを精密トラップとして送出せず、有効 DDR4 PMA 領域 `[SUKUNA_DDR_BASE, SUKUNA_DDR_END)` の範囲外へのキャッシュ可能アクセス自体を PMA で禁止しています。
    - **(b) Dirty キャッシュライン書き戻し（eviction / `cbo.clean` / `cbo.flush`）バスエラー**: **例外なし・エラーログ CSR なし**。BIU は AXI4 `B` チャネル応答（`m_axi_bresp`）を受理してハンドシェイクを完了し L2 を `S_IDLE` へ戻します。Dirty ラインの生成は有効な DDR4 UMA PMA 領域 `[SUKUNA_DDR_BASE, SUKUNA_DDR_END)`（`0x0_8000_0000..0x0_BFFF_FFFF`）に厳密限定され（Privileged §3.6.1）、eviction 書き戻しはラインを汚した元ストア命令とは非同期に発生するためです（Unprivileged §1.6）。
  - **非キャッシュ領域（OCM・BootROM 含む）の AMO / LR / SC 非対応仕様（PMA: AMONone / RsrvNone）**:
    - キャッシュ可能 DDR4 領域 `[SUKUNA_DDR_BASE, SUKUNA_DDR_END)`（`0x0_8000_0000..0x0_BFFF_FFFF`）以外のすべての非キャッシュ領域（CLINT、PLIC、外部 MMIO デバイス、OCM `0x0002_0000..0x0002_7FFF`、BootROM `0x0001_0000..0x0001_7FFF` 等）では AMO および LR/SC をサポートしません。
    - 非キャッシュ領域に対する `lr.{w,d}` は **Load Access Fault（cause 5）**、`sc.{w,d}`（予約の有無を問わず）および全 `amo*.{w,d}` は **Store/AMO Access Fault（cause 7）** を、**外部 AXI4 バス要求を一切発行せず**に精密送出します（`mtval`/`stval` = 元の仮想/物理アドレス、`rd` およびメモリは非更新）。
    - 例外優先順位は RISC-V 仕様どおり **Address Misaligned（cause 4/6）→ Page Fault（cause 13/15）→ Access Fault（cause 5/7）** を厳守します。
  - CLINT `mtimecmp`/`mtime`/`msip` 書込で `req_wstrb_i` バイトストローブを厳密適用。
- **RISC-V 特権・CSR・MMU 準拠**:
  - `sys_ma_stall` に `sys_csr_wen_q` を追加し、連続 CSR 書込→読出しで WB コミット後の最新値を保証。
  - `satp` の非対応 MODE（`0`/`8` 以外）書込を WARL により全体無視、`mstatus.MPP=2` 無視、`medeleg`/`mideleg`/`mie`/`mtvec`/`stvec` の予約ビットを WARL マスク、`mepc`/`sepc` 下位 2 ビットを 0 固定（IALIGN=32）。
  - 分岐/JALR の非整列ターゲット（`target[1]==1`）で Instruction Address Misaligned（cause 0）送出、U-mode `sfence.vma`・S-mode `TSR=1 sret`・予約 `SYSTEM`/`FP funct3` エンコーディングで Illegal Instruction（cause 2）送出、M-mode `TSR=1 sret` 正常実行、非委譲 S 割り込みの M トラップ cause 正確化、Vectored `mtvec`/`stvec` フル幅加算。
  - MMU 調停キャプチャ時の `satp` フルラッチ（`MODE`/`ASID`/`PPN` を一貫してウォークと応答に伝播）、L1-TLB の要求 ID 照合と `sfence.vma` 同時調停抑止によるクロス ASID / フラッシュ境界汚染防止、PTW の `PADDR_WIDTH` 超過 PPN フォルト検出。
  - L1-TLB は、応答の `MODE` が現在の `satp.MODE` と一致する変換を、ウォーク後に `satp.ASID` が変わっていても登録します。エントリはウォーク時の `ASID` を持ち、グローバルか現在の `ASID` と一致する場合だけ一致フラグを立てます。フォルトは `MODE` と `ASID` の両方が一致する場合だけ保持します。
  - **Bare モード（M-mode または `satp.MODE == 0`）の上位アドレスビット仕様**: 物理アドレス幅は `PADDR_WIDTH = 40` bit であり、アドレス変換無効時（Bare モード）は仮想アドレスの下位 40 bit（`VA[39:0]`）をそのまま物理アドレスとして使用し、上位ビット `VA[63:40]` は無視されます（Access Fault は発生しません）。Sv39 有効時は `VA[63:38]` の符号拡張（正規アドレス検証）を厳密に検査し、非正規アドレスに対して Page Fault を送出します。



