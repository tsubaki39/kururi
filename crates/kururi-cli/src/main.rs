use std::path::PathBuf;

use anyhow::{Context, Result, bail};
use clap::{Parser, Subcommand, ValueEnum};
use indicatif::{ProgressBar, ProgressStyle};
use kururi_core::{
    ArmAlignmentOptions, ArmAvoidanceOptions, BatchConfig, CameraOptions, CancellationToken,
    DatasetConfig, LegOptions, Locale, ProgressReporter, QualityOptions, SizingJobConfig,
    SizingPipeline, StanceOptions, inspect_motion, inspect_pmx, load_motion_file,
};
use kururi_mmd::VmdMotion;
use kururi_mmd::csv_io::{
    CsvEncoding, read_bones_csv, read_cameras_csv, read_morphs_csv, write_bones_csv,
    write_cameras_csv, write_morphs_csv,
};
use tracing_subscriber::EnvFilter;

#[derive(Parser, Debug)]
#[command(
    name = "kururi",
    version,
    about = "Kururi — High-performance Rust MMD motion retargeting (sizing) tool"
)]
struct Cli {
    /// UI / log language
    #[arg(long, default_value = "zh-cn", global = true)]
    lang: String,

    /// Enable verbose tracing output
    #[arg(short, long, global = true)]
    verbose: bool,

    #[command(subcommand)]
    command: Commands,
}

#[derive(Subcommand, Debug)]
enum Commands {
    /// Retarget a VMD/VPD motion between PMX models (via flags or TOML/JSON config)
    Size {
        /// Optional TOML/JSON job config file (supports multi-character & morph rules)
        #[arg(short, long)]
        config: Option<PathBuf>,

        /// Input motion file (.vmd or .vpd)
        #[arg(short, long)]
        motion: Option<PathBuf>,

        /// Source PMX model the motion was created for
        #[arg(short, long)]
        source: Option<PathBuf>,

        /// Target PMX model to retarget the motion onto
        #[arg(short, long)]
        target: Option<PathBuf>,

        /// Output VMD path (defaults to `<motion>_sized.vmd`)
        #[arg(short, long)]
        output: Option<PathBuf>,

        /// Stance correction mode: all | minimal | none
        #[arg(long, default_value = "all")]
        stance: StancePreset,

        /// Enable arm/wrist twist dispersion (腕捩/手捩)
        #[arg(long)]
        twist: bool,

        /// Enable automatic head rigid-body arm collision avoidance
        #[arg(long)]
        avoid_head: bool,

        /// Additional static PMX rigid body names for arm collision avoidance (repeatable)
        #[arg(long = "avoid-rb")]
        avoid_rb: Vec<String>,

        /// Enable wrist-to-wrist & multi-character contact alignment
        #[arg(long)]
        align_wrist: bool,

        /// Enable finger-to-finger contact alignment
        #[arg(long)]
        align_finger: bool,

        /// Enable hand-to-floor contact alignment
        #[arg(long)]
        align_floor: bool,

        /// Optional input camera .vmd to retarget alongside the character motion
        #[arg(long)]
        camera: Option<PathBuf>,

        /// Output path for retargeted camera .vmd (defaults to `<camera>_sized.vmd`)
        #[arg(long)]
        camera_out: Option<PathBuf>,

        /// Optional distance ratio limit for camera retargeting (e.g. 2.0; omit for unlimited)
        #[arg(long)]
        camera_limit: Option<f64>,

        /// Global horizontal movement multiplier (default 1.0)
        #[arg(long)]
        move_ratio: Option<f64>,

        /// Outward leg IK X offset adjustment (default 0.0)
        #[arg(long)]
        leg_offset: Option<f64>,

        /// Worker thread count (defaults to CPU core count)
        #[arg(long)]
        threads: Option<usize>,
    },

    /// Retarget a camera .vmd directly using an existing source/target motion pair
    Camera {
        /// Input camera .vmd file
        #[arg(long)]
        camera: PathBuf,

        /// Source PMX model the camera was authored for
        #[arg(long)]
        source_model: PathBuf,

        /// Target PMX model to frame
        #[arg(long)]
        target_model: PathBuf,

        /// Source character motion (.vmd or .vpd)
        #[arg(long)]
        source_motion: PathBuf,

        /// Already-sized target character motion (.vmd or .vpd)
        #[arg(long)]
        target_motion: PathBuf,

        /// Output camera .vmd path
        #[arg(short, long)]
        output: PathBuf,

        /// Optional distance ratio limit (e.g. 2.0; omit for unlimited)
        #[arg(long)]
        limit: Option<f64>,

        /// Viewport aspect ratio (e.g. 16:9, 9:16, or float like 1.7778)
        #[arg(long, default_value = "16:9")]
        aspect: String,

        /// Vertical Y offset adjustment
        #[arg(long, default_value_t = 0.0)]
        offset_y: f64,

        /// Worker thread count
        #[arg(long)]
        threads: Option<usize>,
    },

    /// Execute a batch TOML/JSON configuration containing multiple sizing jobs
    Batch {
        /// Path to batch TOML or JSON config
        config: PathBuf,

        /// Override worker thread count
        #[arg(long)]
        threads: Option<usize>,
    },

    /// Export a VMD motion file into UTF-8 (or Shift_JIS) CSV tables
    #[command(name = "vmd2csv")]
    Vmd2Csv {
        /// Input VMD file
        input: PathBuf,

        /// Output directory (defaults to input file directory)
        #[arg(short, long)]
        out_dir: Option<PathBuf>,

        /// Output CSV encoding
        #[arg(long, default_value = "utf8")]
        encoding: CsvEncodingArg,
    },

    /// Compile bone/morph/camera CSV tables back into a VMD file
    #[command(name = "csv2vmd")]
    Csv2Vmd {
        /// Bone CSV path
        #[arg(long)]
        bone: Option<PathBuf>,

        /// Morph CSV path
        #[arg(long)]
        morph: Option<PathBuf>,

        /// Camera CSV path
        #[arg(long)]
        camera: Option<PathBuf>,

        /// Model name header stored in VMD
        #[arg(long, default_value = "Kururi Model")]
        model_name: String,

        /// Output VMD file path
        #[arg(short, long)]
        output: PathBuf,
    },

    /// Inspect a PMX model or VMD/VPD motion file
    Inspect {
        /// Path to .pmx, .vmd, or .vpd file
        path: PathBuf,
    },

    /// Generate an annotated TOML configuration template
    InitConfig {
        /// Output config path
        #[arg(short, long, default_value = "kururi.toml")]
        output: PathBuf,

        /// Generate a multi-job batch config instead of a single job config
        #[arg(long)]
        batch: bool,
    },
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum StancePreset {
    All,
    Minimal,
    None,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CsvEncodingArg {
    Utf8,
    Sjis,
}

struct CliProgress {
    bar: ProgressBar,
}

impl CliProgress {
    fn new() -> Self {
        let bar = ProgressBar::new(6);
        let style = ProgressStyle::with_template(
            "{spinner:.cyan} [{elapsed_precise}] [{bar:30.cyan/blue}] {pos}/{len} {msg}",
        )
        .unwrap_or_else(|_| ProgressStyle::default_bar())
        .progress_chars("=>-");
        bar.set_style(style);
        Self { bar }
    }

    fn finish(&self) {
        self.bar.finish();
    }
}

impl ProgressReporter for CliProgress {
    fn on_stage(&self, message: &str, completed: usize, total: usize) {
        self.bar.set_length(total as u64);
        self.bar.set_position(completed as u64);
        self.bar.set_message(message.to_string());
    }

    fn on_warning(&self, message: &str) {
        self.bar.println(format!("[WARN] {message}"));
    }
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let locale = Locale::parse(&cli.lang).unwrap_or(Locale::ZhCn);

    let filter = if cli.verbose {
        EnvFilter::new("info,kururi_core=debug,kururi_mmd=debug")
    } else {
        EnvFilter::new("warn")
    };
    tracing_subscriber::fmt().with_env_filter(filter).init();

    match cli.command {
        Commands::Size {
            config,
            motion,
            source,
            target,
            output,
            stance,
            twist,
            avoid_head,
            avoid_rb,
            align_wrist,
            align_finger,
            align_floor,
            camera,
            camera_out,
            camera_limit,
            move_ratio,
            leg_offset,
            threads,
        } => {
            let mut job = if let Some(cfg_path) = config {
                SizingJobConfig::from_file(&cfg_path)
                    .with_context(|| format!("failed to load config {}", cfg_path.display()))?
            } else {
                let motion_path =
                    motion.context("--motion is required when --config is not provided")?;
                let source_path =
                    source.context("--source is required when --config is not provided")?;
                let target_path =
                    target.context("--target is required when --config is not provided")?;
                let out_path = output.unwrap_or_else(|| {
                    let stem = motion_path
                        .file_stem()
                        .and_then(|s| s.to_str())
                        .unwrap_or("motion");
                    motion_path.with_file_name(format!("{stem}_sized.vmd"))
                });

                let mut stance_opts = match stance {
                    StancePreset::All => StanceOptions::default(),
                    StancePreset::Minimal => StanceOptions::minimal(),
                    StancePreset::None => StanceOptions {
                        arm_stance: false,
                        ..StanceOptions::minimal()
                    },
                };
                stance_opts.twist_dispersion = twist;

                let avoidance = ArmAvoidanceOptions {
                    enabled: avoid_head || !avoid_rb.is_empty(),
                    auto_head: avoid_head,
                    target_rigidbodies: avoid_rb,
                    ..Default::default()
                };

                let arm_alignment = ArmAlignmentOptions {
                    enabled: align_wrist || align_finger || align_floor,
                    wrist: align_wrist,
                    finger: align_finger,
                    floor: align_floor,
                    ..Default::default()
                };

                let cam_opts = camera.map(|cam_path| {
                    let out = camera_out.unwrap_or_else(|| {
                        let stem = cam_path
                            .file_stem()
                            .and_then(|s| s.to_str())
                            .unwrap_or("camera");
                        cam_path.with_file_name(format!("{stem}_sized.vmd"))
                    });
                    CameraOptions {
                        motion: cam_path,
                        output: out,
                        camera_only: false,
                        distance_limit: camera_limit,
                        ..Default::default()
                    }
                });

                SizingJobConfig {
                    locale,
                    threads,
                    leg: LegOptions {
                        move_correction_ratio: move_ratio.unwrap_or(1.0),
                        leg_offsets: leg_offset.map(|v| vec![v]).unwrap_or_default(),
                    },
                    arm_alignment,
                    camera: cam_opts,
                    quality: QualityOptions::default(),
                    datasets: vec![DatasetConfig {
                        motion: motion_path,
                        target_motion: None,
                        source_model: source_path,
                        target_model: target_path,
                        output: out_path,
                        stance: stance_opts,
                        avoidance,
                        morphs: Vec::new(),
                        source_bone_aliases: Default::default(),
                        target_bone_aliases: Default::default(),
                        camera_source_model: None,
                        camera_offset_y: 0.0,
                    }],
                }
            };

            job.locale = locale;
            if let Some(t) = threads {
                job.threads = Some(t);
            }
            if let Some(mr) = move_ratio {
                job.leg.move_correction_ratio = mr;
            }
            if let Some(lo) = leg_offset {
                job.leg.leg_offsets = vec![lo];
            }

            let progress = CliProgress::new();
            let pipeline = SizingPipeline::new(&job, &progress, CancellationToken::new());
            let report = pipeline.run()?;
            progress.finish();

            println!(
                "Done in {:.3}s ({} dataset(s)):",
                report.elapsed.as_secs_f64(),
                report.datasets.len()
            );
            for ds in &report.datasets {
                println!(
                    "  [#{no}] -> {out} | ratios=(xz:{xz:.4}, y:{y:.4}) | bones={bf} morphs={mf} | avoid={av} | passes=[{passes}]",
                    no = ds.index + 1,
                    out = ds.output_path.display(),
                    xz = ds.ratios.xz_ratio,
                    y = ds.ratios.y_ratio,
                    bf = ds.bone_frames_out,
                    mf = ds.morph_frames_out,
                    av = ds.avoidance.frames_adjusted,
                    passes = ds.executed_stance_passes.join(", "),
                );
            }
            if report.alignment.frames_adjusted > 0 {
                println!(
                    "  Alignment: {} frames (wrist={}, finger={}, floor={})",
                    report.alignment.frames_adjusted,
                    report.alignment.wrist_contacts,
                    report.alignment.finger_contacts,
                    report.alignment.floor_contacts
                );
            }
            if let Some(cam) = &report.camera {
                println!(
                    "  Camera: {} keyframes processed ({} static copied, {} refined)",
                    cam.keyframes_processed,
                    cam.copied_static_frames,
                    cam.refined_framing_frames
                );
            }
        }

        Commands::Camera {
            camera,
            source_model,
            target_model,
            source_motion,
            target_motion,
            output,
            limit,
            aspect,
            offset_y,
            threads,
        } => {
            let aspect_ratio = parse_aspect_ratio(&aspect)?;
            let job = SizingJobConfig {
                locale,
                threads,
                leg: LegOptions::default(),
                arm_alignment: ArmAlignmentOptions::default(),
                camera: Some(CameraOptions {
                    motion: camera,
                    output: output.clone(),
                    camera_only: true,
                    distance_limit: limit,
                    aspect_ratio,
                    refine_vertical_framing: true,
                }),
                quality: QualityOptions::default(),
                datasets: vec![DatasetConfig {
                    motion: source_motion,
                    target_motion: Some(target_motion),
                    source_model,
                    target_model,
                    output: PathBuf::new(),
                    stance: StanceOptions::minimal(),
                    avoidance: ArmAvoidanceOptions::default(),
                    morphs: Vec::new(),
                    source_bone_aliases: Default::default(),
                    target_bone_aliases: Default::default(),
                    camera_source_model: None,
                    camera_offset_y: offset_y,
                }],
            };

            let progress = CliProgress::new();
            let pipeline = SizingPipeline::new(&job, &progress, CancellationToken::new());
            let report = pipeline.run()?;
            progress.finish();
            if let Some(cam) = &report.camera {
                println!(
                    "Camera done in {:.3}s -> {} ({} keyframes, {} static copied, {} refined)",
                    report.elapsed.as_secs_f64(),
                    output.display(),
                    cam.keyframes_processed,
                    cam.copied_static_frames,
                    cam.refined_framing_frames
                );
            }
        }

        Commands::Batch { config, threads } => {
            let batch = BatchConfig::from_file(&config)
                .with_context(|| format!("failed to load batch config {}", config.display()))?;
            let total = batch.jobs.len();
            println!("Running {total} batch job(s)...");
            for (idx, mut job) in batch.jobs.into_iter().enumerate() {
                job.locale = locale;
                if let Some(t) = threads.or(batch.threads) {
                    job.threads = Some(t);
                }
                let progress = CliProgress::new();
                let pipeline = SizingPipeline::new(&job, &progress, CancellationToken::new());
                let report = pipeline.run()?;
                progress.finish();
                println!(
                    "Job {}/{} finished in {:.3}s ({} output(s))",
                    idx + 1,
                    total,
                    report.elapsed.as_secs_f64(),
                    report.datasets.len()
                );
            }
        }

        Commands::Vmd2Csv {
            input,
            out_dir,
            encoding,
        } => {
            let motion = load_motion_file(&input)?;
            let dir = out_dir.unwrap_or_else(|| {
                input
                    .parent()
                    .filter(|p| !p.as_os_str().is_empty())
                    .map(PathBuf::from)
                    .unwrap_or_else(|| PathBuf::from("."))
            });
            std::fs::create_dir_all(&dir)?;
            let stem = input
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("motion");
            let enc = match encoding {
                CsvEncodingArg::Utf8 => CsvEncoding::Utf8,
                CsvEncodingArg::Sjis => CsvEncoding::ShiftJis,
            };

            if motion.bone_frame_count() > 0 {
                let p = dir.join(format!("{stem}_bones.csv"));
                let n = write_bones_csv(&motion, &p, enc)?;
                println!("Wrote {n} bone frames -> {}", p.display());
            }
            if motion.morph_frame_count() > 0 {
                let p = dir.join(format!("{stem}_morphs.csv"));
                let n = write_morphs_csv(&motion, &p, enc)?;
                println!("Wrote {n} morph frames -> {}", p.display());
            }
            if !motion.cameras.is_empty() {
                let p = dir.join(format!("{stem}_cameras.csv"));
                let n = write_cameras_csv(&motion, &p, enc)?;
                println!("Wrote {n} camera frames -> {}", p.display());
            }
        }

        Commands::Csv2Vmd {
            bone,
            morph,
            camera,
            model_name,
            output,
        } => {
            if bone.is_none() && morph.is_none() && camera.is_none() {
                bail!("at least one of --bone, --morph, or --camera must be specified");
            }
            let mut motion = VmdMotion {
                model_name,
                ..Default::default()
            };
            if let Some(p) = bone {
                let n = read_bones_csv(&p, &mut motion)?;
                println!("Loaded {n} bone frames from {}", p.display());
            }
            if let Some(p) = morph {
                let n = read_morphs_csv(&p, &mut motion)?;
                println!("Loaded {n} morph frames from {}", p.display());
            }
            if let Some(p) = camera {
                let n = read_cameras_csv(&p, &mut motion)?;
                println!("Loaded {n} camera frames from {}", p.display());
            }
            motion.to_file(&output)?;
            println!("Wrote VMD -> {}", output.display());
        }

        Commands::Inspect { path } => {
            let ext = path
                .extension()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            match ext.as_str() {
                "pmx" => {
                    let info = inspect_pmx(&path)?;
                    println!("PMX Model: {} ({})", info.name, info.english_name);
                    println!(
                        "  Version: {:.1} | Vertices: {} | Bones: {} | Morphs: {} | RigidBodies: {}",
                        info.version,
                        info.vertex_count,
                        info.bone_count,
                        info.morph_count,
                        info.rigidbody_count
                    );
                    println!(
                        "  Proportions: height={:.3}, face={:.3}, heads_tall={:.2}, leg_len={:.3}, leg_y={:.3}",
                        info.proportions.total_height,
                        info.proportions.face_length,
                        info.proportions.heads_tall,
                        info.proportions.leg_length,
                        info.proportions.leg_y_span
                    );
                    println!("  Arm Sizing Supported: {}", info.can_arm_sizing);
                    if info.missing_standard_bones.is_empty() {
                        println!("  Standard Bones: All present");
                    } else {
                        println!(
                            "  Missing Standard Bones ({}): {}",
                            info.missing_standard_bones.len(),
                            info.missing_standard_bones.join(", ")
                        );
                    }
                }
                "vmd" | "vpd" => {
                    let info = inspect_motion(&path)?;
                    println!("Motion ({}) — Model: {}", ext.to_uppercase(), info.model_name);
                    println!(
                        "  Bone tracks: {} ({} frames) | Morph tracks: {} ({} frames) | Camera frames: {} | Last frame: {}",
                        info.bone_tracks,
                        info.bone_frames,
                        info.morph_tracks,
                        info.morph_frames,
                        info.camera_frames,
                        info.last_frame
                    );
                }
                other => bail!("unsupported extension '.{other}' (expected .pmx, .vmd, or .vpd)"),
            }
        }

        Commands::InitConfig { output, batch } => {
            let content = if batch {
                BatchConfig::sample_toml()
            } else {
                SizingJobConfig::sample_toml()
            };
            std::fs::write(&output, content)?;
            println!("Generated config template -> {}", output.display());
        }
    }

    Ok(())
}

fn parse_aspect_ratio(raw: &str) -> Result<f64> {
    if let Some((w, h)) = raw.split_once(':') {
        let wf: f64 = w.trim().parse().context("invalid aspect ratio width")?;
        let hf: f64 = h.trim().parse().context("invalid aspect ratio height")?;
        if wf <= 0.0 || hf <= 0.0 {
            bail!("aspect ratio dimensions must be positive");
        }
        return Ok(wf / hf);
    }
    let val: f64 = raw.trim().parse().context("invalid aspect ratio float")?;
    if val <= 0.0 {
        bail!("aspect ratio must be positive");
    }
    Ok(val)
}
