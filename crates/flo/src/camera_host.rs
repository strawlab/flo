//! First-class in-process camera hosting for FLO compositions.

use color_eyre::eyre::Result;
use flo_core::StrandCamRole;
use tokio::{sync::mpsc, task::JoinHandle};

use crate::{CentroidInputSender, ProcessingFeedback};

/// An in-process camera supplied by a [`CameraHost`].
///
/// FLO uses this identity to assign main/secondary centroid roles. Unlike
/// legacy Strand Camera configuration, control can remain entirely
/// in-process. A host may additionally provide its state-erased BUI router so
/// FLO can mount it under its authenticated web server without a second TCP
/// listener.
pub struct CameraRegistration {
    pub role: StrandCamRole,
    pub name: String,
    /// Receives the camera's browser UI router once camera startup has built
    /// it. FLO mounts it at its same-origin `/camera/<name>/` route.
    pub router_rx: Option<tokio::sync::oneshot::Receiver<axum::Router>>,
    /// Optional in-process replacement for Strand Cam's HTTP `callback`
    /// endpoint. FLO sends camera commands such as MP4 recording and
    /// post-trigger buffer control through this channel.
    pub control_tx: Option<mpsc::Sender<strand_cam_remote_control::CamArg>>,
    /// Frame rate used to convert FLO's pre-capture duration into this
    /// camera's post-trigger buffer frame count.
    pub expected_fps: Option<f64>,
    /// This camera's detector, when the host runs one. FLO publishes it to the
    /// BUI and applies the operator's changes through it.
    pub imops: Option<ImOpsControl>,
}

/// FLO's handle on the detector a [`CameraHost`] runs for one camera.
pub struct ImOpsControl {
    /// Whether the detector runs at all. Fixed for the life of the host.
    pub enabled: bool,
    /// The detector's current parameters. The host reads every change from
    /// this and applies it from the next frame; FLO is the only writer.
    pub params_tx: tokio::sync::watch::Sender<flo_core::ImOpsParams>,
}

/// Runtime resources made available to an in-process [`CameraHost`].
pub struct CameraHostContext<'a> {
    /// Bounded ingress for observations from all hosted cameras.
    pub centroid_tx: CentroidInputSender,
    /// Current controller state relevant to camera processing.
    pub processing_feedback: tokio::sync::watch::Receiver<ProcessingFeedback>,
    /// Set when FLO is stopping; camera hosts should shut down promptly.
    pub shutdown_rx: tokio::sync::watch::Receiver<bool>,
    /// What the operator's live view is currently showing. A host that can
    /// relay its cameras' frames to that view should send only for the selected
    /// camera and drop everything else — nothing is watching, so the bandwidth
    /// and the copy are pure cost.
    pub display_source: tokio::sync::watch::Receiver<flo_core::DisplaySource>,
    /// Directory where the host may write recordings or other camera outputs.
    pub data_dir: &'a camino::Utf8Path,
}

/// An in-process owner of one or more cameras.
///
/// `registrations` runs during startup, before legacy Strand Cam sessions are
/// initialized. `spawn` runs on FLO's caller-owned `LocalSet`, so a host may
/// launch thread-affine camera work with `tokio::task::spawn_local`.
pub trait CameraHost: 'static {
    /// Describe every camera this host will provide.
    fn registrations(&self) -> Vec<CameraRegistration>;

    /// Start the host's supervised task.
    fn spawn(self: Box<Self>, ctx: CameraHostContext<'_>) -> Result<JoinHandle<Result<()>>>;
}
