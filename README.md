# Kururi

**Kururi** is a high-performance, modern Rust replacement for MMD `vmd_sizing` — retargeting Vocaloid Motion Data (`.vmd` / `.vpd`) between PMX 2.0/2.1 models with SIMD double-precision kinematics, multi-threaded execution, and multilingual CLI/config support.

## Workspace Layout

- `crates/kururi-mmd`: Pure, immutable MMD format IO (PMX 2.0/2.1, VMD 0002, VPD, VMD↔CSV).
- `crates/kururi-core`: Double-precision MMD math, analytical Bezier & keyframe fitting, quaternion smoothing, `SizingRig` with bone alias mapping & mesh anchors, $O(N)$ FK / analytical 2-bone IK / damped CCD-IK, and full sizing services (`Move`, `Stance` incl. Twist Dispersion, `ArmAvoidance`, `ArmAlignment`, `Camera`, `Morph`).
- `crates/kururi-cli`: Modern CLI (`kururi`) supporting `size`, `camera`, `batch`, `vmd2csv`, `csv2vmd`, `inspect`, and `init-config` in Chinese, Japanese, and English.
- `crates/kururi-gui`: Native cross-platform desktop GUI (`kururi-gui`) powered by `eframe`/`egui 0.38`, featuring system CJK font rendering, unified multi-character workflow, smart rigid-body/morph pickers, interactive 3D skeleton & rigid-body preview, and TOML/JSON preset interoperability.

## Quick Start

```bash
# Build both CLI and native desktop GUI in release mode
cargo build --release --workspace

# Launch the native desktop GUI
./target/release/kururi-gui

# Inspect a PMX model or VMD motion via CLI
./target/release/kururi inspect model.pmx

# Retarget a motion + camera between two PMX models
./target/release/kururi size --motion dance.vmd --source org.pmx --target rep.pmx -o out.vmd --stance all --twist --avoid-head --align-wrist --camera cam.vmd

# Generate a documented TOML config template
./target/release/kururi init-config -o kururi.toml
```
