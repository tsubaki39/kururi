<div align="center">

<img src="assets/logo.png" alt="Kururi" width="88" />

# Kururi

**使用 Rust 编写的 MMD 动作与镜头体型适配工具。**

[![License](https://img.shields.io/badge/License-GPLv3-1e293b?style=flat-square)](LICENSE)
[![Platform](https://img.shields.io/badge/Platform-Windows%20%7C%20macOS%20%7C%20Linux-2563eb?style=flat-square)](https://github.com/tsubaki39/kururi/releases)
[![Languages](https://img.shields.io/badge/UI-中文%20%7C%20日本語%20%7C%20English-0284c7?style=flat-square)](#)

[English](README.md) · 简体中文 · [日本語](README.ja-JP.md)

<br />

<img src="assets/preview.png" alt="Kururi 主界面" width="94%" />

</div>

<br />

Kururi 用于将 `.vmd` / `.vpd` 动作与镜头在不同身高、体型的 PMX 模型之间进行适配，同时提供桌面图形界面与命令行工具。

## 主要功能

- 位移比例缩放、全身姿态校正与 `腕捩` / `手捩` 扭转分散
- 头部与指定静态刚体防穿模，以及手腕、指尖、贴地与多人位置对齐
- 单人及多人镜头构图适配，支持常见画幅与距离上限控制
- 表情替换缩放（含缺失表情自动检测），内置日/英标准骨骼识别与自定义别名
- 内置 3D 骨架与刚体预览、批量任务队列、TOML/JSON 预设及 VMD ↔ CSV 互转

## 下载

前往 [GitHub Releases](https://github.com/tsubaki39/kururi/releases) 下载对应系统（Windows / macOS / Linux）的预编译压缩包，解压即可使用，内含 `kururi-gui` 与 `kururi`。

## 使用方法

- **图形界面** — 打开 `kururi-gui`，将 `.vmd` / `.vpd` 和 `.pmx` 文件拖入窗口即可使用。
- **命令行** — 完整子命令与参数见 `kururi --help`：

```bash
kururi size -m dance.vmd -s source.pmx -t target.pmx -o out.vmd
kururi size -c kururi.toml
```

## 致谢

感谢 [miu200521358](https://github.com/miu200521358) 的 [vmd_sizing](https://github.com/miu200521358/vmd_sizing) 以及其为 MMD 社区所做的开创性贡献，Kururi 的设计与流程深受其启发。

## 开源许可

[GNU General Public License v3.0](LICENSE)
