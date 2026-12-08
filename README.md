<div align="center">

<img src="assets/logo.png" alt="Kururi" width="88" />

# Kururi

**MMD motion & camera sizing tool written in Rust.**

[![License](https://img.shields.io/badge/License-GPLv3-1e293b?style=flat-square)](LICENSE)
[![Platform](https://img.shields.io/badge/Platform-Windows%20%7C%20macOS%20%7C%20Linux-2563eb?style=flat-square)](https://github.com/tsubaki39/kururi/releases)
[![Languages](https://img.shields.io/badge/UI-中文%20%7C%20日本語%20%7C%20English-0284c7?style=flat-square)](#)

English · [简体中文](README.zh-CN.md) · [日本語](README.ja-JP.md)

<br />

<img src="assets/preview.png" alt="Kururi" width="94%" />

</div>

<br />

Kururi adapts `.vmd` / `.vpd` motions and cameras between PMX models of different heights and proportions, available as both a desktop app and a CLI.

## Features

- Movement scaling, full-body stance correction, and `腕捩` / `手捩` twist dispersion
- Head & static rigid-body avoidance, plus wrist, fingertip, floor, and multi-character alignment
- Single- and multi-model camera sizing with custom aspect ratios and distance limits
- Morph remapping with missing-morph detection, plus Japanese/English and custom bone aliases
- Built-in 3D skeleton & rigid-body preview, batch queue, TOML/JSON presets, and VMD ↔ CSV tools

## Download

Grab the prebuilt archive for Windows, macOS, or Linux from [GitHub Releases](https://github.com/tsubaki39/kururi/releases). Each archive includes both `kururi-gui` and `kururi`.

## Usage

- **GUI** — Open `kururi-gui` and drag `.vmd` / `.vpd` and `.pmx` files onto the window.
- **CLI** — See `kururi --help` for all commands and options:

```bash
kururi size -m dance.vmd -s source.pmx -t target.pmx -o out.vmd
kururi size -c kururi.toml
```

## Credits

Inspired by [vmd_sizing](https://github.com/miu200521358/vmd_sizing) by [miu200521358](https://github.com/miu200521358) and its pioneering contributions to the MMD community.

## License

[GNU General Public License v3.0](LICENSE)
