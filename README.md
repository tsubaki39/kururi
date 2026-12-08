# Kururi

**Kururi** is a high-performance, modern Rust replacement for MMD `vmd_sizing` — retargeting Vocaloid Motion Data (`.vmd` / `.vpd`) between PMX 2.0/2.1 models with SIMD double-precision kinematics, multi-threaded execution, and multilingual CLI/config support.

## Workspace Layout

- `crates/kururi-mmd`: Pure, immutable MMD format IO (PMX 2.0/2.1, VMD 0002, VPD, VMD↔CSV).
- `crates/kururi-core`: Double-precision MMD math, analytical Bezier & keyframe fitting, quaternion smoothing, `SizingRig` with bone alias mapping & mesh anchors, $O(N)$ FK / analytical 2-bone IK / damped CCD-IK, and sizing services (`Move`, `Stance` incl. Twist Dispersion, `Morph`).
- `crates/kururi-cli`: Modern CLI (`kururi`) supporting `size`, `batch`, `vmd2csv`, `csv2vmd`, `inspect`, and `init-config` in Chinese, Japanese, and English.

## Quick Start

```bash
cargo build --release --bin kururi

# Inspect a PMX model or VMD motion
kururi inspect model.pmx

# Retarget a motion between two PMX models
kururi size --motion dance.vmd --source org.pmx --target rep.pmx -o out.vmd --stance all --twist

# Generate a documented TOML config template
kururi init-config -o kururi.toml
```
