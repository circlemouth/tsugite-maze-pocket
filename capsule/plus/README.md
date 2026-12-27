# Pocket Tsugite Plus ｜ 18種類の組み替えキット

> これは組立式の旧版です。新しい小型規格は [PIP18｜組立不要版](../pip/README.md) を参照してください。

最初に [Starter6.3mf](plates/Starter6.3mf) を開くと、1個のつまみで往復と揺動を同時に動かす部品が揃います。直線と中継は順番を入れ替え、回る向きの変化を試せます。台座を両手で支え、噛み合う歯から指を離して操作します。

![小型機構12例、入力0度](view1.jpg)

左から順に、上段は始端・中継・分岐・1/2、中段は2/5・17/30・欠歯1区間・欠歯2区間、下段はゼネバ・往復・揺動・遊星。橙・白・紺は動きの説明用。3MFは単色で印刷可能です。[同じ12例を入力112度で見る](view2.jpg)

**成人による機構試験用です。** 露出歯、指や髪の巻き込み、押さえや破片の誤飲リスクがあります。小型の押さえは圧入だけで保持します。子どもへの配布、無人販売には使用しないでください。カバー、抜け止め、耐久試験が必要です。

## 連結して試す

| プレート | 接続順と見どころ |
|---|---|
| [Starter6](plates/Starter6.3mf) | Start → Straight → Relay → Split。上下に Slide と Rock を1個ずつ。1回転で両方が1往復 |
| [Ratio5](plates/Ratio5.3mf) | Start → Half → Straight → TwoFifths → Relay。入力5回転で末端1回転 |
| [Ratio60](plates/Ratio60.3mf) | Start → Half → Straight → Ratio17 → Relay。入力60回転で末端17回転 |
| [Motion4](plates/Motion4.3mf) | Geneva、Pulse、TwinPulse、Orbit の比較用。1個ずつ Straight の先に交換して使う。始端と直線は Starter6 から流用 |

見かけの回転方向を正面から統一して観察します。外歯車の接続1か所ごとに符号が反転します。上の回転数は絶対値です。増速側を下流に置くと必要な力が増します。止まったときは押し切らず、切り離して原因を調べてください。

## 単体3MFと部品表

左側が凹入力、右側が凸出力。表の比は台内の最初の軸に対する最後の軸の回転数で、直後の接続による反転を含みません。各行のリンクに必要な部品が個数分入っています。[部品名と数量](bom.json) · [追加STL](stl/) · [共通STL](../out/) · [接続寸法](../README.md)

| キット | 役割 | 動き |
|---|---|---|
| [Start](plates/Start.3mf) | 偏心つまみ付き始端 | 右へ送る |
| [Relay](plates/Relay.3mf) | 1軸中継 | +1、1ピッチ延長 |
| [Straight](plates/Straight.3mf) | 2軸直線 | −1 |
| [Left](plates/Left.3mf) / [Right](plates/Right.3mf) | 左折 / 右折 | −1、出口は上 / 下 |
| [Split](plates/Split.3mf) | 上下2分岐 | どちらも−1、同じ軸から駆動 |
| [Half](plates/Half.3mf) / [Double](plates/Double.3mf) | 12歯と24歯 | −1/2、−2 |
| [TwoFifths](plates/TwoFifths.3mf) / [FiveHalves](plates/FiveHalves.3mf) | 12歯と30歯 | −2/5、−5/2 |
| [Ratio17](plates/Ratio17.3mf) / [Ratio30](plates/Ratio30.3mf) | 17歯と30歯 | −17/30、−30/17 |
| [Pulse](plates/Pulse.3mf) | 欠歯1区間 | 公称180°送って休む |
| [TwinPulse](plates/TwinPulse.3mf) | 欠歯2区間 | 公称90°送りを2回 |
| [Geneva](plates/Geneva.3mf) | 外接ゼネバ | 1回転につき90°逆送り、円弧で休止位置を制限 |
| [Slide](plates/Slide.3mf) | スコッチヨーク終端 | ストローク7.10 mm |
| [Rock](plates/Rock.3mf) | 溝付き揺動レバー終端 | 約±14.7° |
| [Orbit](plates/Orbit.3mf) | 内歯固定の遊星終端 | 太陽12歯・遊星14歯×2・内歯40歯。キャリアは入力の+3/13で公転 |

## 原版との対応

[原版6作例](../../models/examples/) は元の規格のまま保存しています。原版と小型版を直接つなぐことはできません。

| 元のモデル | 小型版での対応 |
|---|---|
| [始端](../../models/examples/start/)・[直線](../../models/examples/straight/) | Start、Straight。水平軸から正面向きの軸に変更 |
| [曲がり歯傘歯車](../../models/examples/bevel/)・[ホブソン継手](../../models/examples/hobson/) | Left、Right で経路を曲げる。立体的な交差軸や屈曲ロッドの動きは原版にのみ収録 |
| [ウォーム](../../models/examples/worm/) | Ratio5 が減速比を再現。平歯車なので逆駆動可能。ウォーム固有の逆駆動制限は再現しない |
| [遊星](../../models/examples/planetary/) | Ratio60 が比を再現。実際に遊星が公転する Orbit は別比の観察用終端 |

## 組み立て

P2S・0.4 mm・PLA・積層0.20 mm、外周3、単色を想定。汎用3MFに機種設定はありません。位置と向きを保持し、各部品を別オブジェクトとして読み込みます。サポートなしを起点に、特に pin の中心穴上の橋渡し、軸、薄い歯先、初層をスライサーで確認します。

1. **連結**　最初に空の台座で凹側を凸の上から落とし、裏面を揃えます。大径部品を載せる前に台をつなぎます。2段機構同士や Orbit の手前には Straight を挟み、上段の円板が隣と重ならないようにします。分岐直後は背の低いユニットに限定します。閉路と両側からの同時駆動は避けます。
2. **始端・中継・分岐**　Start は handle、Relay は sun を置いて cap で固定。2軸台は丸穴の sun と長穴の fan を交互に噛ませ、bridge を両軸へ均等に押します。
3. **減速と増速**　tall の左右に high を差し、上段の歯車を平らな二面のある軸に合わせます。上段は左が入力で、表の順に合わせます。例えば Half は左 p12、右 p24、Double は左右逆。2/5組は末尾 b、17/30組は p17 と p30。上段の歯を谷に合わせてから lid を2個かぶせます。下段の左右の歯車は互いに届かない設計です。
4. **欠歯**　tall に high を2個載せ、左に once または twice、右に full。残った歯の中央で噛み合わせ、lid で押さえます。区間の端の歯先を1.05 mm短くして、理想停止位置との干渉を避けました。休止中の出力は自由です。外力や惰性でずれると再進入時に歯先が衝突するため、軽負荷の観察に限ります。
5. **ゼネバ**　index の短軸に high、長軸に higher。左の driver のピンを右に向け、上から cross の溝にピンを通して右軸に合わせ、両方を lid で固定します。ピンが抜けた状態では十字のくぼみに円弧が沿います。切り替わり前後の引っ掛かりを低速で確認します。
6. **往復・揺動**　end の中央に pin を突起が上になるように載せます。slide の横長穴または rock の中央縦穴に突起を通し、上下のガイドに合わせ、button 2個で押さえます。rock は下が丸い支点、上が円弧です。
7. **遊星**　orbitbase に axis を置き、両脇の突起に ring をはめます。core を中央の二面軸に合わせ、対向する位置に planet を2枚置きます。太陽と内歯の両方に噛むよう太陽を少し回し、carrier のピンを下にして両惑星に差し、中央に lid を押します。キャリアは印刷時と上下が逆です。ring の浮きと遊星の傾きを確認します。

押さえの穴径は公称同寸です。緩ければ中止し、きつければ plus.scad の fit を +0.10 mm にして押さえだけ試します。ガタや摩擦は実測前です。逆転・片押し・裏返しで抜けず、正逆各10周で引っ掛からないことを1個ごとに確認してから連結します。

## 65 mm級への収納

内球54 mm・通過口52 mm・片側余裕0.75 mmを仮定。袋と台紙は含みません。直線、曲がり、分岐、始端、中継、往復、揺動、遊星は組み立て姿勢の計算値が範囲内です。Slide は端まで動くと開口49.30 mmを使います。

**2段式9種は上段を外して収納**します。high または higher と lid は台に残し、外した2枚を台の裏で中心を揃えて重ねます。台中心より右に1.32 mm寄せ、板間の余裕は0.35 mm。Geneva は driver を台に近い側、cross をその外に置きます。固定できた場合の計算値は内球径50.15 mm、開口49.33 mmです。袋内でのずれ、個体差、カプセルの爪を含めた開閉は要実測です。

## 再生成と検証範囲

このフォルダで Python 3、NumPy、Matplotlib、VTK、OpenSCAD を使用します。既存の ../out と ../profile.scad が必要です。

```sh
bash build.sh
python pack.py
python audit.py
python packing.py
python test.py
python motion.py
blender -b -P preview.py
```

[検証記録](results.txt) にメッシュ、配置、収納、噛み合いと可動断面の検査をまとめています。入力の理想角度を与えた幾何検査です。欠歯の自動再係合、ゼネバの受け渡し、負荷時の接触・摩擦、全連結パターン、G-code、実物の耐久性と安全性は未検証です。

原作 [繋がる継手迷路](https://omoshironics.com/tsugite/)（しぶちょー、[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/deed.ja)）を手持ち式の平面連結に改変。配布時はこの表示を添付してください。形状・文書は CC BY 4.0、追加コードは MIT（Copyright 2026 Pocket Tsugite contributors、[条文](../../LICENSE.md)）。
