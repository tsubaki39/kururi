<div align="center">

<img src="assets/logo.png" alt="Kururi" width="88" />

# Kururi

**Rust で書かれた MMD モーション・カメラサイジングツール。**

[![License](https://img.shields.io/badge/License-GPLv3-1e293b?style=flat-square)](LICENSE)
[![Platform](https://img.shields.io/badge/Platform-Windows%20%7C%20macOS%20%7C%20Linux-2563eb?style=flat-square)](https://github.com/tsubaki39/kururi/releases)
[![Languages](https://img.shields.io/badge/UI-中文%20%7C%20日本語%20%7C%20English-0284c7?style=flat-square)](#)

[English](README.md) · [简体中文](README.zh-CN.md) · 日本語

<br />

<img src="assets/preview.png" alt="Kururi" width="94%" />

</div>

<br />

Kururi は、体格や身長の異なる PMX モデル間で `.vmd` / `.vpd` モーションやカメラを変換（サイジング）するためのツールです。デスクトップ GUI とコマンドラインツール（CLI）の両方を提供しています。

## 主な機能

- 移動縮尺の自動調整、全身スタンス補正、`腕捩` / `手捩` の捩り分散
- 頭および指定した静的剛体への接触回避と、手首・指先・床・複数人の位置合わせ
- 単体・複数モデル対応のカメラサイジング（アスペクト比や距離制限に対応）
- 不足モーフの自動検出を含むモーフ置換、日英ボーン名の自動認識とカスタム別名設定
- 3D 骨格・剛体プレビュー、一括処理キュー、TOML/JSON プリセット、VMD ↔ CSV 変換

## ダウンロード

[GitHub Releases](https://github.com/tsubaki39/kururi/releases) からお使いの OS（Windows / macOS / Linux）向けのアーカイブをダウンロードして展開してください。アーカイブには `kururi-gui` と `kururi` の両方が含まれています。

## 使い方

- **GUI** — `kururi-gui` を起動し、`.vmd` / `.vpd` と `.pmx` ファイルをウィンドウにドラッグ＆ドロップします。
- **CLI** — すべてのコマンドとオプションは `kururi --help` を参照してください：

```bash
kururi size -m dance.vmd -s source.pmx -t target.pmx -o out.vmd
kururi size -c kururi.toml
```

## 謝辞

MMD コミュニティにおける先駆的なツールである [miu200521358](https://github.com/miu200521358) 氏の [vmd_sizing](https://github.com/miu200521358/vmd_sizing) に深く影響を受けています。

## ライセンス

[GNU General Public License v3.0](LICENSE)
