use serde::{Deserialize, Serialize};

/// Supported UI / CLI / log locales.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Locale {
    #[default]
    ZhCn,
    JaJp,
    EnUs,
}

impl Locale {
    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "zh" | "zh-cn" | "zh_cn" | "cn" => Some(Self::ZhCn),
            "ja" | "ja-jp" | "ja_jp" | "jp" => Some(Self::JaJp),
            "en" | "en-us" | "en_us" => Some(Self::EnUs),
            _ => None,
        }
    }
}

/// Structured localized message keys for core pipeline stages.
#[derive(Debug, Clone, Copy)]
pub enum Msg {
    StageLoad,
    StageLegRatio,
    StageMove,
    StageStance,
    StageTwist,
    StageArmAvoidance,
    StageArmAlignment,
    StageCamera,
    StageMorph,
    StageWrite,
    ArmSizingSkipped,
    CameraSkipped,
    SizingDone,
}

pub fn text(locale: Locale, msg: Msg) -> &'static str {
    match (locale, msg) {
        (Locale::ZhCn, Msg::StageLoad) => "正在加载 PMX 模型与动作数据...",
        (Locale::JaJp, Msg::StageLoad) => "PMXモデルとモーションを読み込み中...",
        (Locale::EnUs, Msg::StageLoad) => "Loading PMX models and motion data...",

        (Locale::ZhCn, Msg::StageLegRatio) => "计算腿部比例与多角色全局移动系数...",
        (Locale::JaJp, Msg::StageLegRatio) => "足の長さ比率と移動係数を計算中...",
        (Locale::EnUs, Msg::StageLegRatio) => "Computing leg proportions and movement ratios...",

        (Locale::ZhCn, Msg::StageMove) => "执行移动缩放与中心/足IK偏移校正...",
        (Locale::JaJp, Msg::StageMove) => "移動縮尺・センター/足IKオフセット補正を実行中...",
        (Locale::EnUs, Msg::StageMove) => "Running movement scaling and center/leg IK offsets...",

        (Locale::ZhCn, Msg::StageStance) => "执行全身姿态（Stance）校正...",
        (Locale::JaJp, Msg::StageStance) => "スタンス補正を実行中...",
        (Locale::EnUs, Msg::StageStance) => "Running full-body stance retargeting...",

        (Locale::ZhCn, Msg::StageTwist) => "执行手臂/手腕扭转分散（Twist Dispersion）...",
        (Locale::JaJp, Msg::StageTwist) => "腕・手首の捩り分散を実行中...",
        (Locale::EnUs, Msg::StageTwist) => "Running arm and wrist twist dispersion...",

        (Locale::ZhCn, Msg::StageArmAvoidance) => "执行刚体接触回避（Arm Avoidance）...",
        (Locale::JaJp, Msg::StageArmAvoidance) => "剛体接触回避を実行中...",
        (Locale::EnUs, Msg::StageArmAvoidance) => "Running arm rigid-body collision avoidance...",

        (Locale::ZhCn, Msg::StageArmAlignment) => "执行手腕/手指/地板/多人位置对齐...",
        (Locale::JaJp, Msg::StageArmAlignment) => "手首・指・床・複数人位置合わせを実行中...",
        (Locale::EnUs, Msg::StageArmAlignment) => {
            "Running wrist, finger, floor, and multi-character alignment..."
        }

        (Locale::ZhCn, Msg::StageCamera) => "执行单人/多人镜头构图适配（Camera Sizing）...",
        (Locale::JaJp, Msg::StageCamera) => "カメラサイジングを実行中...",
        (Locale::EnUs, Msg::StageCamera) => "Running single/multi-model camera retargeting...",

        (Locale::ZhCn, Msg::StageMorph) => "执行表情（Morph）替换与缩放...",
        (Locale::JaJp, Msg::StageMorph) => "モーフ置換・スケーリングを実行中...",
        (Locale::EnUs, Msg::StageMorph) => "Applying morph mappings and weight scaling...",

        (Locale::ZhCn, Msg::StageWrite) => "正在写出适配后的 VMD 文件...",
        (Locale::JaJp, Msg::StageWrite) => "サイジング済みVMDを書き出し中...",
        (Locale::EnUs, Msg::StageWrite) => "Writing retargeted VMD output...",

        (Locale::ZhCn, Msg::ArmSizingSkipped) => {
            "源模型或目标模型缺少标准手臂骨骼，已跳过腕部姿态与扭转分散"
        }
        (Locale::JaJp, Msg::ArmSizingSkipped) => {
            "作成元または変換先モデルに標準腕ボーンが不足しているため、腕系処理をスキップしました"
        }
        (Locale::EnUs, Msg::ArmSizingSkipped) => {
            "Skipping arm stance and twist dispersion because standard arm bones are missing"
        }

        (Locale::ZhCn, Msg::CameraSkipped) => "缺少有效的头部/躯干/足底骨骼锚点，已跳过镜头适配",
        (Locale::JaJp, Msg::CameraSkipped) => {
            "カメラ補正に必要なボーンが見つからなかったため、カメラ補正をスキップしました"
        }
        (Locale::EnUs, Msg::CameraSkipped) => {
            "Skipping camera retargeting because no valid framing anchors were found"
        }

        (Locale::ZhCn, Msg::SizingDone) => "动作适配完成",
        (Locale::JaJp, Msg::SizingDone) => "サイジング処理が完了しました",
        (Locale::EnUs, Msg::SizingDone) => "Motion sizing completed",
    }
}
