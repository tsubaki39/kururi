<p align="center">
  <img src="assets/logo.png" alt="Kururi" width="108" />
</p>

<h1 align="center">Kururi</h1>

<p align="center">
  MMD motion and camera sizing tool written in Rust.
</p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPLv3-blue.svg" alt="License: GPLv3" /></a>
  <img src="https://img.shields.io/badge/Rust-Edition%202024-orange.svg" alt="Rust Edition 2024" />
  <img src="https://img.shields.io/badge/Platform-Windows%20%7C%20macOS%20%7C%20Linux-lightgrey.svg" alt="Platform" />
</p>

<p align="center">
  <b>English</b> | <a href="README.zh-CN.md">简体中文</a>
</p>

Kururi adapts MikuMikuDance motions (`.vmd` / `.vpd`) and cameras between PMX models of different heights and proportions. It comes as both a desktop app and a command-line tool, with built-in Chinese, Japanese, and English interfaces.

<p align="center">
  <img src="assets/screenshot_main.jpg" alt="Kururi Main UI" width="49%" />
  <img src="assets/screenshot_preview.jpg" alt="Kururi 3D Preview" width="49%" />
</p>

## Features

- **Body & Stance Sizing**: Scales movement and leg proportions across models, with optional stance correction (center, upper/lower body, legs, toes, shoulders, arms) and arm/wrist twist dispersion (`腕捩` / `手捩`).
- **Avoidance & Alignment**: Pushes arms clear of the head and selected static rigid bodies, and aligns wrist, fingertip, floor, and multi-character hand contacts.
- **Camera Sizing**: Adapts single- and multi-character camera motions with custom aspect ratios, optional distance clamping, and a camera-only mode.
- **Morphs & Bone Aliases**: Remaps or scales facial morphs (with missing-morph detection), recognizes standard Japanese and English bone names, and supports custom aliases.
- **3D Preview & Utilities**: Preview the retargeted skeleton and rigid bodies directly in the GUI, share TOML/JSON presets with the CLI, run batch queues, and convert between VMD and CSV.

## Usage

- **GUI**: Run `kururi-gui` and drag `.vmd` / `.vpd` and `.pmx` files onto the window.
- **CLI**: Run `kururi --help` for all subcommands and options, e.g.:

```bash
kururi size -m dance.vmd -s source.pmx -t target.pmx -o out.vmd
kururi size -c kururi.toml
```

## Performance

Measured with `cargo bench -p kururi-core --bench sizing_bench` (release build):

| Task | Median Time |
| :--- | ---: |
| Full-body sizing + twist dispersion (5,000 frames) | ~23.8 ms |
| Rigid-body arm avoidance (5,000 frames) | ~10.8 ms |
| Wrist / floor contact alignment (5,000 frames) | ~3.6 ms |
| Camera sizing (1,000 keyframes) | ~1.2 ms |

## Credits

Inspired by [vmd_sizing](https://github.com/miu200521358/vmd_sizing) by [miu200521358](https://github.com/miu200521358) and its pioneering contributions to the MMD community.

## License

Kururi is licensed under the [GNU General Public License v3.0](LICENSE).
