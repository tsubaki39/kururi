<p align="center">
  <img src="assets/logo.png" alt="Kururi" width="108" />
</p>

<h1 align="center">Kururi</h1>

<p align="center">
  使用 Rust 编写的 MMD 动作与镜头体型适配工具。
</p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPLv3-blue.svg" alt="License: GPLv3" /></a>
  <img src="https://img.shields.io/badge/Rust-Edition%202024-orange.svg" alt="Rust Edition 2024" />
  <img src="https://img.shields.io/badge/Platform-Windows%20%7C%20macOS%20%7C%20Linux-lightgrey.svg" alt="Platform" />
</p>

<p align="center">
  <a href="README.md">English</a> | <b>简体中文</b>
</p>

Kururi 用于将 MikuMikuDance 的人物动作（`.vmd` / `.vpd`）与镜头在不同身高、体型的 PMX 模型之间进行适配。项目同时提供桌面图形界面与命令行工具，内置简体中文、日本語与 English 界面。

<p align="center">
  <img src="assets/screenshot_main.jpg" alt="Kururi 主界面" width="49%" />
  <img src="assets/screenshot_preview.jpg" alt="Kururi 3D 预览" width="49%" />
</p>

## 功能介绍

- **移动与姿态校正**：按模型腿长与比例缩放位移，支持中心、上半身、下半身、足 IK、脚尖、肩部、手臂等姿态校正，以及手臂/手腕扭转分散（`腕捩` / `手捩`）。
- **防穿模与位置对齐**：支持头部及选定静态刚体的接触回避，以及手腕、指尖、贴地与多人牵手等位置对齐。
- **镜头适配**：支持单人及多人镜头重定位、常见画幅比例、可选距离上限以及纯镜头模式。
- **表情与骨骼别名**：支持表情重映射与权重缩放（含缺失表情自动检测），内置常见日/英标准骨骼名识别并支持自定义别名。
- **3D 预览与辅助工具**：可在 GUI 中直接预览骨架与刚体效果，支持与 CLI 互通的 TOML/JSON 预设、批量任务队列以及 VMD ↔ CSV 互转。

## 使用方法

- **图形界面**：打开 `kururi-gui`，将 `.vmd` / `.vpd` 和 `.pmx` 文件拖入窗口即可使用。
- **命令行**：完整子命令与参数见 `kururi --help`，例如：

```bash
kururi size -m dance.vmd -s source.pmx -t target.pmx -o out.vmd
kururi size -c kururi.toml
```

## 性能参考

基于 `cargo bench -p kururi-core --bench sizing_bench`（Release 构建）实测中位耗时：

| 任务 | 中位耗时 |
| :--- | ---: |
| 全身姿态适配 + 腕捩/手捩分散（5,000 帧） | ~23.8 ms |
| 刚体接触回避（5,000 帧） | ~10.8 ms |
| 手腕 / 贴地位置对齐（5,000 帧） | ~3.6 ms |
| 镜头适配（1,000 关键帧） | ~1.2 ms |

## 致谢

感谢 [miu200521358](https://github.com/miu200521358) 的 [vmd_sizing](https://github.com/miu200521358/vmd_sizing) 以及其为 MMD 社区所做的开创性贡献，Kururi 的设计与流程深受其启发。

## 开源许可

本项目遵循 [GNU General Public License v3.0](LICENSE) 开源许可发布。
