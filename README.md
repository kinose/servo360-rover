# Servo360 Rover

M5Stack AtomS3R カメラキットと ATOMIC Motion ベースに、360° サーボを 2 個付けた、2 輪の小さなローバーです。
PC から ESP-NOW で動かして、カメラの映像を PC の画面で見られます。

![完成品](images/rover_front_angle.jpg)

| 前から | 後ろから |
|---|---|
| ![前](images/rover_front.jpg) | ![後ろ](images/rover_back_cables.jpg) |

PC とローバーの間は、AtomS3U を USB の ESP-NOW アダプタにして使います: https://github.com/kinose/atoms3u-espnow-bridge

## 用意するもの

- M5Stack AtomS3R カメラキット(8MB PSRAM)
  - 販売: [スイッチサイエンス](https://www.switch-science.com/products/9916)
  - ドキュメント: [M5Stack 公式](https://docs.m5stack.com/ja/core/AtomS3R%20Cam)
- M5Stack ATOMIC Motion ベース v1.2(電力モニター付き)。電池は付属のものを使います
  - 販売: [スイッチサイエンス](https://www.switch-science.com/products/10489)
  - ドキュメント: [M5Stack 公式](https://docs.m5stack.com/en/products/sku/A090-V12)
- M5Stack Servo Kit 360° × 2。タイヤはキットに付いているものを使います
  - 販売: [スイッチサイエンス](https://www.switch-science.com/products/6479)
- 印刷のブラケット 1 個(`3MF/` か `STL/` を 3D プリント)
- PC から動かすとき: M5Stack AtomS3U(ESP-NOW アダプタ)
- PC から動かすとき: Python 3(手元は 3.12)と pyserial(手元は 3.5)、Pillow(手元は 12.3)

![部品一式](images/parts.jpg)

## 印刷

| ファイル | 中身 |
|---|---|
| `3MF/Servo360Rover_v38_rear_insert.3mf` | Bambu Studio のプロジェクト(横に寝かせた向きと、手元の設定入り) |
| `STL/Servo360Rover_v38_rear_insert.stl` | ほかのスライサー用(3MF と同じ形で、同じく横に寝かせた向き。76.5 × 58.8 × 45.0 mm) |

- 手元では横に寝かせて、Bambu Lab A1 mini で、PETG、ノズル 0.4 mm、積層 0.2 mm、壁 5 周、インフィル 15% で印刷しました
- サポートはツリー(自動)、角だけのブリム(ブリムイヤー)を付けました

## 組み立て

1. ブラケットの 2 本のピンを、AtomMotion の背面の 2 つの穴に押し込みます

![ブラケットを付けたところ](images/step1_bracket.jpg)

2. タイヤを、サーボの軸に付けます。サーボに付いているネジで留めますが、無くても付きます
3. サーボを後ろから奥まで差し込むと、上下のツメに掛かって止まります。外すときは、上下のブラケットを広げれば取り外せます

| 1 個目 | 2 個とも(下から見たところ) |
|---|---|
| ![サーボ 1 個](images/step2_servo.jpg) | ![サーボ 2 個](images/step3_servos_bottom.jpg) |

4. サーボのケーブルを、後ろから見て左を S2、右を S4 に挿します。余ったケーブルは、背面の上と下のフックに巻きます。手元では上下とも 2 回ずつ巻きました

![ケーブルの巻き方](images/step4_cables.jpg)

| 左から | 右から |
|---|---|
| ![左](images/side_left.jpg) | ![右](images/side_right.jpg) |

5. AtomS3R カメラキットを、カメラを前に向けて AtomMotion の上に挿します

![挿す前](images/step5_atoms3r.jpg)

### 電源スイッチ

AtomMotion の電源スイッチは上の面にあります。どちらが ON か分かりにくいので、ブラケットの上の面に I / O を刻んであります。スイッチを I の側に動かすと ON です。

![電源スイッチと I / O の刻印](images/top_power_switch.jpg)

### 充電

公式ドキュメントによると、AtomMotion の電池は、電源スイッチを ON(I の側)にしたまま、上の AtomS3R カメラキットの USB-C にケーブルをつなぐと充電されます(Grove の端子から 5V を入れても充電できるそうです)。
電池は 18350 形の 900mAh で、取り外せます。

参考: [ATOMIC Motion ベース v1.2(M5Stack 公式)](https://docs.m5stack.com/ja/products/sku/A090-V12)

## 書き込み

1. VS Code と、拡張機能の PlatformIO IDE を入れます
2. このページの「Code」→「Download ZIP」でダウンロードして、展開します
3. PlatformIO のホームの「Open Project」で、展開したフォルダを開きます
4. AtomS3R カメラキットを USB で PC につなぎます
5. 画面の下のバーの「→」(Upload)を押します

ライブラリやツールの版は `platformio.ini` で固定してあります。ほかの版では試していません。

## PC から動かす

PC とローバーの間は、AtomS3U を ESP-NOW アダプタにして使います。

1. AtomS3U に、[ESP-NOW アダプタ](https://github.com/kinose/atoms3u-espnow-bridge)のファームを書き込んで、PC に挿しておきます
2. VS Code のメニューの「ファイル」→「フォルダーを開く」で、このリポジトリの `pc` フォルダを開きます
3. メニューの「ターミナル」→「新しいターミナル」を押して、下に開いた欄で、次の 1 行を打って Enter を押します。AtomS3U とやりとりする部品(pyserial)と、映像を出す部品(Pillow)が入ります

```
pip install pyserial pillow
```

4. AtomS3U の COM ポートの番号を、Windows の「デバイス マネージャー」の「ポート (COM と LPT)」で調べます(手元では COM9 でした)
5. 同じターミナルで、次の 1 行を打ちます。`COM9` は、4 で調べた番号に読み替えてください

```
python rover_ui.py COM9
```

6. ローバーの電源を入れます。操作用のプログラムが、ローバーが流している合図を拾って、自動でつながります。つながると、カメラの映像が出ます

![PC の画面](images/pc_window.jpg)

下の行には、ローバーの MAC、つながっているか(`online`)、電池の電圧、映像の速さ(1 秒のコマ数)、今送っている前後と回る速さ(%)が出ます。つながらないときは `OFFLINE` が赤で出ます。

| キー | 動き |
|---|---|
| ↑ / W、↓ / S | 前、後ろ |
| ← / A、→ / D | その場で回る(↑ と一緒に押すと曲がる) |
| Shift | 押している間は遅く |
| Space | 止まる |
| V | 映像の入・切 |
| Esc | 終わる |

映像は、最後に話しかけてきた相手にだけ届きます。ほかのリモコンと同時に使うと、映像を取り合います。

## 調整(USB シリアル、115200 bps)

サーボは個体ごとに、止まる点や回る向きが少しずつ違います。止めたはずなのに回り続けるときは、PlatformIO のシリアルモニタから合わせてください。設定はローバーの中に残ります。

| コマンド | 内容 |
|---|---|
| `info` | 今の設定と状態 |
| `center L\|R <µs>` | 止まる点(回り続けるときに合わせる) |
| `dir L\|R <1\|-1>` | 回る向き |
| `span <µs>` | 速さ 100% のパルスの幅(初めは 500) |
| `ch <左 1-4> <右 1-4>` | サーボのポート(初めは 2 と 4) |
| `m <左 %> <右 %>` | 1 秒だけ回す(確かめる用) |
| `reset` | 初めの設定に戻す |

## ライセンス

- プログラム(`src/`、`pc/`、`platformio.ini`): MIT License(`LICENSE`)
- ブラケットの 3MF と STL、写真(`3MF/`、`STL/`、`images/`): CC BY-NC 4.0(作者を表示すれば、営利目的以外で自由に使えます)
