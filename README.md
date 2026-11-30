![Banner](./.github/banner.svg)

# AM_M5_SEN0628_x3_0pm50_CorridorAvoid

M5StickC Plus + Arduino Mega + SEN0628(8x8 ToF)x3 + BMA400 構成の、通路追従・障害物回避スキッドステアロボット。

## 概要

- 前方/左右(0°, +50°, -50°)に取り付けた3基のSEN0628(8x8マトリクスToF)で周囲を計測し、
  M5StickC Plus側で回避・通路中央維持・コーナー旋回を判断する。
- 駆動はArduino Megaが担当し、M5からUART経由で受け取った左右デューティ指令を
  L298N経由でモーターに出力する(500HzソフトウェアPWM、キック/ランプ制御付き)。
- M5側はWi-Fi SoftAPで点群・姿勢・加速度をUDP配信し、PC側の`tools/point_cloud_viewer.py`で
  リアルタイムに可視化(点群マップ・推定軌跡・ステータス表示)できる。

## 📖 詳細ドキュメント / Full documentation

この README は要約版です。詳細仕様・履歴・実験記録などの全文は [docs/README-full.md](docs/README-full.md) に移動しました。

- [概要](docs/README-full.md#概要)
- [ハードウェア構成](docs/README-full.md#ハードウェア構成)
- [ソフトウェア構成](docs/README-full.md#ソフトウェア構成)
- [セットアップ](docs/README-full.md#セットアップ)
- [操作方法](docs/README-full.md#操作方法)
- [既知の課題・未検証事項](docs/README-full.md#既知の課題未検証事項)
- [詳細パラメータ](docs/README-full.md#詳細パラメータ)

---

**Sponsor:** If this project is useful to you, consider [sponsoring @eightman999](https://github.com/sponsors/eightman999).
