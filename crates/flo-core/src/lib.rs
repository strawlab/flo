use nalgebra as na;
use serde::{Deserialize, Deserializer, Serialize};
use std::net::SocketAddr;

pub mod math;
pub use math::*;

pub mod events;
pub use events::*;

pub mod drone_structs;
pub use drone_structs::{
    Attitude, DroneChannelData, GlobalPosition, GnssDop, GnssRtkMode, GpsGlobalOrigin,
    GpsOriginCheck, GpsOriginStatus, LocalPositionNed, MavlinkState, RcConfig, flight_mode_label,
};

mod eucm_camera;

pub mod osd_structs;
pub use osd_structs::{FpvCameraOSDCalibration, OsdConfig, OsdState};

pub mod focus;
pub use focus::{FocusMotorConfig, FocusMotorType, TrinamicFocusConfig};

pub mod linear_observation_model;
pub mod motion_model;

pub mod stereo_sync;
pub use stereo_sync::{
    CamRole, StereoPair, StereoSyncParams, StereoSyncStats, StereoSynchronizer, framenumber_offset,
};

pub mod utils;
pub use utils::{ChangeDetector, MyTimestamp, Timestamped, elapsed, elapsed_by, now};

pub const EVENTS_PATH: &str = "events";

/// Standalone page showing camshow's webcam. Opened from the main UI in its
/// own window rather than embedded: the whole preview path only runs while
/// this page is open. See `flo_webserver::WebcamPreview`.
pub const WEBCAM_PREVIEW_PATH: &str = "webcam-preview";

/// The newest webcam preview image, as JPEG. Fetching it is also what tells
/// FLO the preview is wanted, so nothing is produced until this is polled.
pub const WEBCAM_PREVIEW_IMAGE_PATH: &str = "webcam-preview.jpg";
/// URL path under which FLO reverse-proxies its configured Strand Cameras.
/// This matches Braid's camera proxy API.
pub const CAM_PROXY_PATH: &str = "camera";

/// The document title for one of FLO's pages: `FLO airborne2 webcam`.
///
/// `hostname` is the machine FLO is running on, as it reports itself (see
/// [`BuiEventData::Hostname`]), and `page` names the page when it is not the
/// main UI. Both are optional, and a missing one is left out rather than
/// standing in for itself, so nothing ever reads `FLO  webcam`.
///
/// Lives here because the titles are set from two places — the web UI sets its
/// own from the browser, while pages served as plain HTML are titled by the
/// server — and a row of browser tabs is only readable if they agree on the
/// shape.
pub fn page_title(hostname: Option<&str>, page: Option<&str>) -> String {
    let mut title = "FLO".to_string();
    for part in [hostname, page].into_iter().flatten() {
        title.push(' ');
        title.push_str(part);
    }
    title
}

/// Default bitrate offered when the operator adds an H.264/RTP stream.
pub const DEFAULT_RTP_BITRATE_KBPS: u32 = 4000;

/// One independently encoded H.264/RTP network stream.
///
/// This is what camshow is told to send. Whether the operator currently wants it
/// sent is [`RtpTargetConfig::enabled`], which is FLO's business: camshow is
/// given the streams it should be sending and nothing it has to ignore.
#[derive(Debug, PartialEq, Eq, Serialize, Deserialize, Clone, Copy)]
pub struct RtpTarget {
    pub addr: SocketAddr,
    pub bitrate_kbps: u32,
}

/// One H.264/RTP destination as FLO holds it: the stream, plus whether it is
/// being sent.
///
/// A disabled destination keeps its address and bitrate so that it can be
/// switched back on without being retyped.
#[derive(Debug, PartialEq, Eq, Serialize, Deserialize, Clone, Copy)]
pub struct RtpTargetConfig {
    // Flattened so that a destination reads as one flat object, and so that
    // anything recorded before this flag existed still deserializes — as
    // enabled, which is what it was doing.
    #[serde(flatten)]
    pub target: RtpTarget,
    #[serde(default = "default_true")]
    pub enabled: bool,
}

impl RtpTargetConfig {
    /// A newly added destination, which is sent to immediately: adding one is a
    /// request to send.
    pub fn new(target: RtpTarget) -> Self {
        Self {
            target,
            enabled: true,
        }
    }
}

/// The role a connected Strand Camera has in FLO's tracking configuration.
#[derive(Debug, PartialEq, Eq, Serialize, Deserialize, Clone, Copy)]
pub enum StrandCamRole {
    Main,
    Secondary,
}

/// What the operator's live view — the `camshow` display and its RTP stream —
/// is currently showing.
///
/// This selects the *display* only. The webcam recording written to disk is
/// always the clean FPV webcam image, whatever this is set to.
#[derive(Debug, Default, PartialEq, Eq, Serialize, Deserialize, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub enum DisplaySource {
    /// The FPV webcam camshow captures itself, with the OSD overlaid.
    #[default]
    Webcam,
    /// Frames relayed from the main tracking (IR) camera, no OSD: the OSD
    /// canvas is calibrated for the FPV camera's geometry, so overlaying it on
    /// a tracking-camera frame would put the marks in the wrong place.
    StrandCamMain,
    /// Frames relayed from the secondary tracking camera, no OSD.
    StrandCamSecondary,
}

impl DisplaySource {
    /// The Strand Camera whose frames this source needs, or `None` for the
    /// webcam, which camshow captures itself.
    pub fn strand_cam_role(self) -> Option<StrandCamRole> {
        match self {
            Self::Webcam => None,
            Self::StrandCamMain => Some(StrandCamRole::Main),
            Self::StrandCamSecondary => Some(StrandCamRole::Secondary),
        }
    }
}

/// The parameters of FLO's threshold-and-moments detector which the operator
/// may change while FLO runs. Start-up values come from each camera's `imops`
/// block in the `flo-strand-cam` config section.
///
/// Whether the detector runs at all is deliberately not among them: switching
/// detection off would switch tracking off, possibly mid-flight, so that stays
/// a config-file change and a restart.
#[derive(Debug, PartialEq, Eq, Serialize, Deserialize, Clone, Copy)]
pub struct ImOpsParams {
    /// Pixels darker than this are excluded before the moments are taken.
    pub threshold: u8,
    /// The image point the controller steers the subject towards.
    pub center_x: u32,
    pub center_y: u32,
}

/// One tracking camera's detector as the BUI shows it.
#[derive(Debug, PartialEq, Eq, Serialize, Deserialize, Clone)]
pub struct CameraImOps {
    pub camera_name: String,
    pub role: StrandCamRole,
    /// Fixed at start-up; see [`ImOpsParams`] for why.
    pub enabled: bool,
    pub params: ImOpsParams,
}

/// FLO's detector settings in effect when a recording began, saved as
/// [`IMOPS_FNAME`]. Changes made during the recording are in
/// [`BROADWAY_FNAME`] as [`FloCommand::SetImOpsParams`] commands.
#[derive(Debug, PartialEq, Eq, Serialize, Deserialize, Clone)]
pub struct ImOpsSettings {
    /// [`IMOPS_SCHEMA_VERSION`] when written.
    pub schema_version: u32,
    pub cameras: Vec<CameraImOps>,
}

/// The layout version of [`IMOPS_FNAME`] this build writes.
pub const IMOPS_SCHEMA_VERSION: u32 = 1;

impl ImOpsSettings {
    pub fn new(cameras: Vec<CameraImOps>) -> Self {
        Self {
            schema_version: IMOPS_SCHEMA_VERSION,
            cameras,
        }
    }
}

/// Runtime information needed to show a connected Strand Camera in the BUI.
#[derive(Debug, PartialEq, Eq, Serialize, Deserialize, Clone)]
pub struct StrandCamProxyInfo {
    pub role: StrandCamRole,
    /// Authoritative name returned by the camera's `/cam-name` endpoint.
    pub name: String,
    /// Same-origin path prefix through FLO's authenticated reverse proxy.
    pub proxy_prefix: String,
}

impl StrandCamProxyInfo {
    pub fn new(role: StrandCamRole, name: String) -> Self {
        let encoded_name =
            percent_encoding::utf8_percent_encode(&name, percent_encoding::NON_ALPHANUMERIC)
                .to_string();
        Self {
            role,
            name,
            proxy_prefix: format!("/{CAM_PROXY_PATH}/{encoded_name}/"),
        }
    }
}

pub type CamNameString = String;

pub const MOTOR_POSITIONS_FNAME: &str = "motor_positions.csv";
pub const TRACKING_STATE_FNAME: &str = "tracking_state.csv";
pub const CENTROID_FNAME: &str = "centroid.csv";
pub const ENCODER_DATA_FNAME: &str = "encoder_data.csv";
pub const ENCODER_OFFSETS_FNAME: &str = "encoder_offsets.csv";
/// Gimbal controller identity and stored configuration, queried at startup.
///
/// See [`GimbalProvenance`]. This is the record that lets a later analysis
/// establish *which* controller, running *which* firmware, with *which* encoder
/// calibration, produced a recording -- none of which is otherwise recoverable.
pub const GIMBAL_PROVENANCE_FNAME: &str = "gimbal-provenance.yaml";
/// Serialized [`FloControllerConfig`] saved alongside the recorded tables.
pub const FLO_CONFIG_FNAME: &str = "flo-config.yaml";
/// Identities of the software components that produced a recording.
///
/// See [`ComponentVersion`]. FLO is often flown as one component of a binary
/// built somewhere else, so "which FLO" does not answer "what produced this".
pub const VERSIONS_FNAME: &str = "versions.yaml";
/// Newline-delimited JSON log of [`StampedBMsg`] events (detections, mode
/// changes, commands) recorded during a session.
pub const BROADWAY_FNAME: &str = "broadway.jsonl";
/// FLO's detector settings as they were when the recording began. See
/// [`ImOpsSettings`].
pub const IMOPS_FNAME: &str = "imops.yaml";
/// Verbatim RTCM3 correction stream received from the NTRIP caster.
///
/// A byte-for-byte copy of the frames FLO relayed to the flight controller, in
/// arrival order, so RTKLIB and friends read it directly (`convbin -r rtcm3`).
/// The flight controller's own log holds what the *rover* measured; this is the
/// base station half, which post-processing needs and which nothing else keeps.
pub const NTRIP_RTCM_FNAME: &str = "ntrip.rtcm3";
/// Every parameter the flight controller holds, read once per connection.
///
/// See [`Px4Params`]. The flight controller's tuning, sensor calibration and
/// logging settings decide what a recording *is*, and none of it is otherwise
/// recoverable from the recording -- the flight log has its own copy, but only
/// if the flight controller was logging, and only for the span it logged.
pub const PX4_PARAMS_FNAME: &str = "px4-params.yaml";

pub use pwm_motor_types::{
    DATATYPES_VERSION, FloatType, PwmDuration, PwmSerial, PwmState, VERSION_RESPONSE_JSON_NEWLINE,
};

/// returns `true` if the value is `None` or equal to
/// `Some(Default::default())`.
fn is_none_or_default<T>(value: &Option<T>) -> bool
where
    T: PartialEq + Default,
{
    match value.as_ref() {
        None => true,
        Some(inner) => inner == &T::default(),
    }
}

/// returns `true` if the value is equal to
/// `Default::default()`.
fn is_default<T>(value: &T) -> bool
where
    T: PartialEq + Default,
{
    value == &T::default()
}

// --------------------------------------------------------------------------

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone, Default)]
pub enum SystemGeometry {
    #[default]
    MovingMirror,
    MovingCamera,
}

impl SystemGeometry {
    /// theta is tilt, phi is pan
    pub fn sensor_to_motor_transform(
        &self,
        sensor_x: FloatType,
        sensor_y: FloatType,
        theta: FloatType,
        phi: FloatType,
    ) -> (FloatType, FloatType) {
        match *self {
            SystemGeometry::MovingCamera => {
                let pan_angle = sensor_x / theta.cos();
                let tilt_angle = sensor_y;
                (pan_angle, tilt_angle)
            }
            SystemGeometry::MovingMirror => {
                let pan_angle =
                    sensor_x * phi.cos() / theta.cos() - sensor_y * phi.sin() / theta.cos();
                let tilt_angle = sensor_x * phi.sin() + sensor_y * phi.cos();
                (pan_angle, tilt_angle)
            }
        }
    }
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone, Default)]
pub enum MotorType {
    #[default]
    PwmServo,
    Trinamic,
    Gimbal,
}

#[derive(Debug, Clone)]
pub struct StampedTrackingState {
    /// The timestamp associated with the sensor data if an observation was used.
    pub centroid_timestamp: Option<chrono::DateTime<chrono::Utc>>,
    /// The tracking state, including the motor commands.
    pub tracking_state: TrackingState,
    /// The timestamp associated with processing the sensor data to update the
    /// motor commands.
    pub processed_timestamp: chrono::DateTime<chrono::Local>,
}

/// Tracking state in global coordinates with velocities
#[derive(Debug, Clone)]
pub struct TrackingState {
    pub mode: DeviceMode,
    /// (pan, tilt, pan_velocity, tilt_velocity) estimates for target. None if Kalman filter not yet started.
    pub kalman_estimates: KalmanEstimatesGlobalDynamic,
    /// Kalman estimates for target distance
    pub kalman_estimates_distance: KalmanEstimatesDistance,
    /// Pan observation
    pub pan_obs: FloatType,
    /// Tilt observation
    pub tilt_obs: FloatType,
    /// Distance observation
    pub dist_obs: FloatType,
    /// Timestamp of last observation
    pub last_observation: Option<chrono::DateTime<chrono::Utc>>,
    /// Pan integral error
    pub pan_err_integral: FloatType,
    /// Tilt integral error
    pub tilt_err_integral: FloatType,
    pub last_motor_readout: Option<MotorPositionResult>,
    /// Current motor command, pan angle
    pub pan_command: Angle,
    /// Current motor command, tilt angle
    pub tilt_command: Angle,
    /// Current motor command, focus distance
    pub focus_command: Option<RadialDistance>,
    pub focus_command_motpos: FloatType, //raw, in microsteps/motor coordinates
    pub focus_command_motpos_ng: FloatType, //noise-gate filtered focus_command_motpos
    pub focus_backlash_correction: FloatType,
    /// Actual motor position, prediction from position commands, pan angle
    pub pan: Angle,
    /// Actual motor position, prediction from position commands, tilt angle
    pub tilt: Angle,
    pub focus_motpos: FloatType, //microsteps
    /// Current motor speed, predicted from position command, pan angular velocity
    pub pan_velocity: Angle,
    /// Current motor speed, predicted from position command, tilt angular velocity
    pub tilt_velocity: Angle,
    /// Current motor speed, predicted from position command, focus velocity
    pub focus_mot_velocity: FloatType,
}

impl Default for TrackingState {
    fn default() -> Self {
        Self {
            mode: DeviceMode::ManualOpenLoop,
            kalman_estimates: None,
            kalman_estimates_distance: None,
            pan_obs: 0.0,
            tilt_obs: 0.0,
            dist_obs: 0.0,
            pan_err_integral: 0.0,
            tilt_err_integral: 0.0,
            focus_command: Some(RadialDistance(0.5)),
            focus_command_motpos: 0.0,
            focus_command_motpos_ng: 0.0,
            focus_backlash_correction: 0.0,
            last_motor_readout: None,
            pan_command: Angle(0.0),
            tilt_command: Angle(0.0),
            pan: Angle(0.0),
            tilt: Angle(0.0),
            pan_velocity: Angle(0.0),
            tilt_velocity: Angle(0.0),
            last_observation: None,
            focus_motpos: 0.0,
            focus_mot_velocity: 0.0,
        }
    }
}

impl TrackingState {
    pub fn compute_motor_cache(&self) -> MotorValueCache {
        let rel_frame = self.mode.is_rel_frame();
        MotorValueCache {
            // the motor value cache is what is sent to the motors. It should therefore contain the motor commands, not the motor positions
            pan: Angle(self.pan_command.0),
            tilt: Angle(self.tilt_command.0),
            vpan: self.pan_velocity.0,
            vtilt: self.tilt_velocity.0,
            drivemode: MotorDriveMode::Position,
            rel_frame,
            focus: self.focus_command_motpos + self.focus_backlash_correction,
        }
    }
}

// These are all f32 to keep file size down.
#[derive(Debug, PartialEq, Clone, Serialize, Deserialize)]
pub struct SaveTrackingState {
    pub centroid_timestamp: Option<chrono::DateTime<chrono::Utc>>,
    pub est_pan: Option<f32>,
    pub est_tilt: Option<f32>,
    pub est_dist: Option<f32>,
    pub pan_obs: f32,
    pub tilt_obs: f32,
    pub dist_obs: f32,
    pub cam_pan: f32,
    pub cam_tilt: f32,
    pub motor_cmd_pan: f32,
    pub motor_cmd_tilt: f32,
    pub motor_cmd_focus: f32,
    pub pan_predicted: f32,
    pub tilt_predicted: f32,
    pub pan_error_integral: f32,
    pub tilt_error_integral: f32,
    pub processed_timestamp: chrono::DateTime<chrono::Local>,
}

impl From<StampedTrackingState> for SaveTrackingState {
    fn from(orig: StampedTrackingState) -> Self {
        let (est_pan, est_tilt) = if let Some(ke) = orig.tracking_state.kalman_estimates.as_ref() {
            (Some(ke.0.state()[0]), Some(ke.0.state()[1]))
        } else {
            (None, None)
        };

        let est_dist = orig
            .tracking_state
            .kalman_estimates_distance
            .as_ref()
            .map(|ke| ke.0.state()[0]);

        let to_f32 = |x: FloatType| x as f32;
        let (cam_pan, cam_tilt) = if let Some(pos) = orig.tracking_state.last_motor_readout {
            (to_f32(pos.pan_imu.0), to_f32(pos.tilt_imu.0))
        } else {
            (0.0, 0.0)
        };

        Self {
            centroid_timestamp: orig.centroid_timestamp,
            est_pan: est_pan.map(to_f32),
            est_tilt: est_tilt.map(to_f32),
            est_dist: est_dist.map(to_f32),
            pan_obs: to_f32(orig.tracking_state.pan_obs),
            tilt_obs: to_f32(orig.tracking_state.tilt_obs),
            dist_obs: to_f32(orig.tracking_state.dist_obs),
            cam_pan,
            cam_tilt,
            motor_cmd_pan: to_f32(orig.tracking_state.pan_command.as_float()),
            motor_cmd_tilt: to_f32(orig.tracking_state.tilt_command.as_float()),
            motor_cmd_focus: to_f32(orig.tracking_state.focus_command.as_float()),
            pan_predicted: to_f32(orig.tracking_state.pan.as_float()),
            tilt_predicted: to_f32(orig.tracking_state.tilt.as_float()),
            pan_error_integral: to_f32(orig.tracking_state.pan_err_integral),
            tilt_error_integral: to_f32(orig.tracking_state.tilt_err_integral),
            processed_timestamp: orig.processed_timestamp,
        }
    }
}

trait AsFloat {
    fn as_float(&self) -> f64;
}

impl AsFloat for Option<RadialDistance> {
    fn as_float(&self) -> f64 {
        match self {
            None => f64::NAN,
            Some(v) => v.0,
        }
    }
}

// Kalman estimates for a dynamic motion model in global angular coordinates phi and theta
pub type KalmanEstimatesGlobalDynamic = Option<(adskalman::StateAndCovariance<FloatType, na::U4>,)>;

/// Kalman estimates for distance estimation
pub type KalmanEstimatesDistance = Option<(adskalman::StateAndCovariance<FloatType, na::U2>,)>;

/// Noise parameters for one Kalman filter.
///
/// Both fields are **RMS** (root-mean-square) values, for both the pan/tilt
/// filter ([`FloControllerConfig::kalman_filter_parameters`]) and the distance
/// filter ([`FloControllerConfig::kalman_filter_dist_parameters`]). The Kalman
/// filter itself works in variances, so `kalman_step` squares them at the point
/// of use.
///
/// The pan/tilt filter used to consume these two fields *unsquared*, i.e. as
/// variances, while the distance filter always squared them. A
/// `kalman_filter_parameters` block from a config at [`LEGACY_CONFIG_VERSION`]
/// — including one embedded in an old `.floz` recording — therefore holds
/// variances. [`migrate_config`] square-roots it on load, so such a file keeps
/// behaving exactly as it did. The `kalman_filter_dist_parameters` block is
/// unaffected.
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct KalmanFilterParameters {
    /// RMS of the unknown random acceleration: rad/s² for the pan/tilt filter,
    /// m/s² for the distance filter.
    pub motion_noise: FloatType,
    /// RMS measurement noise: rad for the pan/tilt filter, m at 1 m range
    /// (internally scaled by r²) for the distance filter.
    pub observation_noise: FloatType,
}

fn is_false(val: &bool) -> bool {
    !val
}

fn is_true(val: &bool) -> bool {
    *val
}

fn default_true() -> bool {
    true
}

/// Current config schema version, written into [`FloControllerConfig::config_version`].
///
/// Bump this only when the *meaning* of an existing field changes, so that an
/// older file cannot be read correctly as-is, and teach [`migrate_config`] how to
/// convert. Adding a new optional field does not need a bump.
///
/// * **1** (also assumed when the field is absent, see
///   [`LEGACY_CONFIG_VERSION`]): `kalman_filter_parameters` holds variances,
///   while `kalman_filter_dist_parameters` holds RMS values.
/// * **2**: both blocks hold RMS values.
pub const CURRENT_CONFIG_VERSION: u32 = 2;

/// Version assumed for a config file with no `config_version` field.
///
/// Versioning was introduced together with version 2, so every file that
/// predates it — and therefore omits the field — is a version 1 file.
pub const LEGACY_CONFIG_VERSION: u32 = 1;

/// `serde` default for [`FloControllerConfig::config_version`].
fn legacy_config_version() -> u32 {
    LEGACY_CONFIG_VERSION
}

/// Bring a freshly deserialized config up to [`CURRENT_CONFIG_VERSION`].
///
/// Returns one human-readable note per conversion applied, for the caller to log.
/// An empty return means the config was already current. Idempotent: migrating an
/// already-migrated config is a no-op, because the version is stamped forward.
///
/// Migrating is preferred over rejecting old files: the conversions here are all
/// exact, so an old config keeps producing exactly the filter behavior it always
/// did rather than failing to load.
///
/// Errors if a value cannot be converted, rather than producing a `NaN` that
/// would quietly disable a filter.
pub fn migrate_config(cfg: &mut FloControllerConfig) -> Result<Vec<String>, eyre::Error> {
    let mut notes = Vec::new();
    let from_version = cfg.config_version;

    if from_version < 2 {
        // The pan/tilt filter used to consume these two fields unsquared, i.e.
        // as variances. It now squares them, as the distance filter always did,
        // so take the square root to preserve the effective tuning exactly.
        // `kalman_filter_dist_parameters` was already RMS and is left alone.
        let p = &mut cfg.kalman_filter_parameters;
        let (motion_var, obs_var) = (p.motion_noise, p.observation_noise);
        if !(motion_var >= 0.0 && obs_var >= 0.0) {
            eyre::bail!(
                "at config_version {from_version} `kalman_filter_parameters` holds \
                 variances, so motion_noise ({motion_var}) and observation_noise \
                 ({obs_var}) must both be non-negative to be converted to RMS values"
            );
        }
        p.motion_noise = motion_var.sqrt();
        p.observation_noise = obs_var.sqrt();
        notes.push(format!(
            "this config is version {from_version}, in which `kalman_filter_parameters` held \
             variances; converted to the version {CURRENT_CONFIG_VERSION} RMS values \
             (motion_noise {motion_var} -> {}, observation_noise {obs_var} -> {}). The filter \
             behaves exactly as before. To silence this, store the new values and set \
             `config_version: {CURRENT_CONFIG_VERSION}`.",
            p.motion_noise, p.observation_noise,
        ));
    }

    if from_version > CURRENT_CONFIG_VERSION {
        eyre::bail!(
            "config_version {from_version} is newer than this build understands \
             ({CURRENT_CONFIG_VERSION}); use a newer FLO"
        );
    }

    cfg.config_version = CURRENT_CONFIG_VERSION;
    Ok(notes)
}

/// Top-level device configuration.
///
/// Unknown top-level YAML keys are not rejected here: anything that isn't a
/// named field above is collected into [`Self::extensions`] so out-of-tree
/// subsystems can carry their own configuration in the same file. See
/// `Extension::spawn` in `flo-app` for how each extension validates and parses
/// its section.
///
/// We do not use `#[serde(deny_unknown_fields)]` because it is incompatible
/// with our extensions system. To validate all top-level fields after
/// deserializing, use `validate_config`.
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct FloControllerConfig {
    /// Schema version of this config file. See [`CURRENT_CONFIG_VERSION`] for
    /// what each version means.
    ///
    /// Absent means [`LEGACY_CONFIG_VERSION`], i.e. a file written before
    /// versioning existed. [`migrate_config`] brings such a file up to the
    /// current version.
    #[serde(default = "legacy_config_version")]
    pub config_version: u32,

    pub geometry: SystemGeometry,

    #[serde(default, skip_serializing_if = "is_false")]
    pub pwm_output_enabled: bool,

    /// Kalman filter parameters for pan and tilt estimation
    pub kalman_filter_parameters: KalmanFilterParameters,

    /// Kalman filter parameters for distance estimation
    ///
    /// motion_noise: Motion noise (m/s²) for constant-speed dynamic model is
    /// root-mean-square of (unknown random) acceleration (m/s²).
    ///
    /// observation_noise: rms measurement noise at 1 meter; this is internally
    /// scaled according to stereopsis law (i.e., multiplied by r^2)
    #[serde(default, skip_serializing_if = "is_none_or_default")]
    pub kalman_filter_dist_parameters: Option<KalmanFilterParameters>,

    #[serde(default)]
    pub control_loop_timestep_secs: FloatType,

    pub kp_pan_angle: FloatType,

    pub kp_tilt_angle: FloatType,

    pub ki_pan_angle: FloatType,

    pub ki_tilt_angle: FloatType,

    /// D-term gains: `speed × kd` is added to position commands. Speed is from the global-coordinate Kalman filter.
    #[serde(default)]
    pub kd_pan: FloatType,

    #[serde(default)]
    pub kd_tilt: FloatType,

    /// Coefficients to find "sensor x error angle" from centroid
    pub centroid_to_sensor_x_angle_func: CentroidToAngleCalibration,

    /// Coefficients to find "sensor y error angle" from centroid
    pub centroid_to_sensor_y_angle_func: CentroidToAngleCalibration,

    /// lag between flash firing and centroid data arriving
    #[serde(default)]
    pub centroid_lag: FloatType,

    /// Coefficients for stereopsis calibration
    #[serde(default, skip_serializing_if = "is_none_or_default")]
    pub stereopsis_calib: Option<StereopsisCalibration>,

    /// Pan axis endpoints and "neutral position", which is used as the initial home position.
    pub pan_motor_config: MotorConfig,

    /// Tilt axis endpoints and "neutral position", which is used as the initial home position.
    pub tilt_motor_config: MotorConfig,

    /// focus axis endpoints and "neutral position", which is used as the initial home position.
    #[serde(default, skip_serializing_if = "is_none_or_default")]
    pub focus_motor_config: Option<FocusMotorConfig>,

    /// Pan axis PWM pulse widths corresponding to motor endpoints. Used only in PWM mode.
    #[serde(default, skip_serializing_if = "is_default")]
    pub pan_pwm_config: PwmConfig,

    /// Tilt axis PWM pulse widths corresponding to motor endpoints. Used only in PWM mode.
    #[serde(default, skip_serializing_if = "is_default")]
    pub tilt_pwm_config: PwmConfig,

    /// Pan axis Trinamic motor configuration. Used only with Trinamic motors.
    #[serde(default, skip_serializing_if = "is_none_or_default")]
    pub pan_trinamic_config: Option<TrinamicAxisConfig>,

    /// Tilt axis Trinamic motor configuration. Used only with Trinamic motors.
    #[serde(default, skip_serializing_if = "is_none_or_default")]
    pub tilt_trinamic_config: Option<TrinamicAxisConfig>,

    /// Focus axis Trinamic motor configuration. Used only with Trinamic motors.
    ///  Also contains lens-specific parameters
    #[serde(default, skip_serializing_if = "is_none_or_default")]
    pub focus_trinamic_config: Option<TrinamicFocusConfig>,

    #[serde(default, skip_serializing_if = "is_none_or_default")]
    pub pan_thorlabs_galvo_config: Option<ThorlabsGalvoConfig>,

    #[serde(default, skip_serializing_if = "is_none_or_default")]
    pub tilt_thorlabs_galvo_config: Option<ThorlabsGalvoConfig>,

    #[serde(default, skip_serializing_if = "is_none_or_default")]
    pub gimbal_config: Option<GimbalConfig>,

    /// Time thresholds for suspend/acquire lock modes.
    #[serde(default, skip_serializing_if = "is_default")]
    pub tracking_thresholds: TrackingThresholds,

    /// Time constant of the motor step response.
    pub motor_timeconstant_secs: FloatType,

    #[serde(default, skip_serializing_if = "is_default")]
    pub encoder_lag: FloatType,

    #[serde(default, skip_serializing_if = "is_default")]
    pub sounds_filenames: SoundsFilenames,

    #[serde(default, skip_serializing_if = "is_none_or_default")]
    pub osd_config: Option<OsdConfig>,

    #[serde(default, skip_serializing_if = "is_none_or_default")]
    pub highmag_visible_recorder: Option<HighmagVisbileRecorderConfig>,

    /// Pre-capture ("post-trigger") window in seconds that FLO starts with.
    ///
    /// Zero, the default, means no buffering: the post-trigger button then has
    /// nothing to flush and records from now, exactly like the normal record
    /// button. Set this so the buffer is armed from launch rather than only
    /// after an operator types a window into the BUI — an event worth
    /// capturing may well happen before anyone has touched the browser.
    #[serde(default, skip_serializing_if = "is_default")]
    pub precapture_window_secs: FloatType,

    /// Start and stop the tracking cameras' MP4 recordings together with the
    /// `.floz` recording, so that every source is saved for exactly the span
    /// the operator asked for. This is what arming over MAVLink already does;
    /// with this set, the BUI record button and the post-trigger button do the
    /// same. The BUI can turn it on and off while running.
    #[serde(default = "default_true", skip_serializing_if = "is_true")]
    pub record_tracking_cam_mp4_with_floz: bool,

    #[serde(default, skip_serializing_if = "is_none_or_default")]
    pub rc_config: Option<RcConfig>,

    /// MAVLink configuration
    #[serde(rename = "mavlink", skip_serializing_if = "is_none_or_default")]
    pub mavlink_config: Option<crate::drone_structs::MavlinkConfig>,

    /// YAML sections owned by [`Extension`]-style plug-ins. Any top-level key
    /// that is not a named field above is collected here; the extension reads
    /// its own subsection at startup. flo-app rejects keys that no registered
    /// extension claims, so a config with an `sample-name:` block fed to a
    /// binary built without the sample-name extension fails loudly.
    ///
    /// [`Extension`]: ../../flo/extension/trait.Extension.html
    #[serde(
        flatten,
        default,
        skip_serializing_if = "serde_yaml::Mapping::is_empty"
    )]
    pub extensions: serde_yaml::Mapping,
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone, Default)]
#[serde(deny_unknown_fields)]
pub struct HighmagVisbileRecorderConfig {
    pub ffmpeg_cli: String,
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct TrackingThresholds {
    pub msecs_to_suspend: i64,
    pub msecs_to_acquire_lock: i64,
}

impl Default for TrackingThresholds {
    fn default() -> Self {
        Self {
            msecs_to_suspend: 5000,
            msecs_to_acquire_lock: 10000,
        }
    }
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct MotorConfig {
    pub endpoint_low: Angle,
    pub endpoint_high: Angle,
    pub neutral_position: Angle,
    /// Lag from computed motor command to the motor beginning to move (seconds; excludes time to reach the commanded position).
    #[serde(default, skip_serializing_if = "is_default")]
    pub control_lag: FloatType,
}

impl Default for MotorConfig {
    fn default() -> Self {
        Self {
            endpoint_low: Angle::from_degrees(0.0),
            endpoint_high: Angle::from_degrees(90.0),
            neutral_position: Angle::from_degrees(45.0),
            control_lag: 0.0,
        }
    }
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct PwmConfig {
    /// Pulse width corresponding to [MotorConfig::endpoint_low], in microseconds
    pub low_value: PwmDuration,
    /// Pulse width corresponding to [MotorConfig::endpoint_high], in microseconds
    pub high_value: PwmDuration,
}

impl PwmConfig {
    pub fn pwm(&self, target_angle: Angle, motor_config: &MotorConfig) -> PwmDuration {
        let motor_range = motor_config.endpoint_high.0 - motor_config.endpoint_low.0;
        let pwm_range: FloatType = self.high_value.duration_usec - self.low_value.duration_usec;
        let frac = (target_angle.0 - motor_config.endpoint_low.0) / motor_range;
        let duration_usec = frac * pwm_range + self.low_value.duration_usec;

        PwmDuration { duration_usec }
    }
}

impl Default for PwmConfig {
    fn default() -> Self {
        Self {
            low_value: PwmDuration::new(1000.0),
            high_value: PwmDuration::new(2000.0),
        }
    }
}

/// The raw motor position values.
///
/// For galvos controlled by DACs, this is the raw DAC value. For PWM based
/// motor commands, this is the pulse width in microseconds.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq, Default)]
pub struct RawMotorValue(pub i32);

impl From<i32> for RawMotorValue {
    fn from(orig: i32) -> Self {
        Self(orig)
    }
}

pub const DEVICE_ID_LEN: usize = 12;

#[derive(Serialize, Deserialize, PartialEq, Eq, Clone)]
pub struct DeviceId([u8; DEVICE_ID_LEN]);

impl core::fmt::Debug for DeviceId {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::result::Result<(), core::fmt::Error> {
        let mut unique_id_hex = [0; DEVICE_ID_LEN * 2];
        unique_id_to_hex(&self.0, &mut unique_id_hex);
        let hex_str = core::str::from_utf8(&unique_id_hex).unwrap();
        write!(f, "{}", hex_str)
    }
}

impl DeviceId {
    pub fn new(data: [u8; DEVICE_ID_LEN]) -> Self {
        DeviceId(data)
    }
    pub fn as_hex(&self, dest: &mut [u8; 24]) {
        unique_id_to_hex(&self.0, dest)
    }
    pub fn as_hex_string(&self) -> String {
        let mut unique_id_hex = [0; 24];
        self.as_hex(&mut unique_id_hex);
        let unique_id_str = core::str::from_utf8(&unique_id_hex).unwrap();
        unique_id_str.into()
    }
}

/// The state of the FLO controller
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct DeviceState {
    /// Mode as displayed in the BUI; the authoritative value is in `TrackingStateGlobal`.
    pub mode: DeviceMode,
    pub motor_type: MotorType,
    pub focusing: bool,
    pub enqueue_drop: u16,
    pub cached_motors: MotorValueCache,
    pub motor_readout: Option<MotorPositionResult>,
    pub device_id: DeviceId,
    pub home_position: (Angle, Angle, RadialDistance),
    pub floz_recording_path: Option<RecordingPath>,
    pub webcam_recording_path: Option<RecordingPath>,
    /// Configured pre-capture buffer window in seconds (0 = disabled).
    #[serde(default)]
    pub precapture_window_secs: FloatType,
    /// Amount of data currently held in the pre-capture buffer, in seconds.
    #[serde(default)]
    pub precapture_buffered_secs: FloatType,
    pub stereopsis_state: Option<StereopsisState>,
    /// Is data from cameras stale.
    pub cam_stale: CamStaleBitmask,
    /// What camshow is currently displaying and sending over RTP.
    #[serde(default)]
    pub display_source: DisplaySource,
    /// Every H.264/RTP destination FLO knows about, enabled or not.
    ///
    /// Disabled ones are kept here so they can be switched back on without
    /// being retyped; only the enabled ones are given to camshow.
    #[serde(default)]
    pub rtp_targets: Vec<RtpTargetConfig>,
    /// The master switch over all of the destinations above.
    ///
    /// With this off camshow is told to send to nothing, freeing the encoders
    /// and the uplink in one tap while each destination keeps its own
    /// [`RtpTargetConfig::enabled`] setting for when sending resumes. Adding a
    /// destination turns it on, since adding one is a request to send.
    #[serde(default = "default_true")]
    pub rtp_send_enabled: bool,
    /// Whether starting a `.floz` recording also starts the tracking cameras'
    /// MP4 recordings. Initialized from
    /// [`FloControllerConfig::record_tracking_cam_mp4_with_floz`].
    #[serde(default)]
    pub record_tracking_cam_mp4: bool,
    /// What the flight controller has told FLO, or `None` when there is no
    /// flight controller — in which case the BUI has no MAVLink section to
    /// show, and the field is left out of the state event entirely.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mavlink: Option<MavlinkState>,
    /// FLO's detector on each tracking camera, in the order the cameras were
    /// registered. Empty when no camera host runs a detector.
    #[serde(default)]
    pub imops: Vec<CameraImOps>,
}

/// FLO state which is not shared with the BUI.
///
/// This should not implement Clone because we only want a single source of
/// truth.
#[derive(Debug, PartialEq, Serialize, Deserialize, Default)]
pub struct LocalFloStateInner {
    /// What the flight controller has told FLO, mirrored into
    /// [`DeviceState::mavlink`] each slow tick so the BUI can show it.
    ///
    /// `None` means there is no flight controller: only flo-mavlink fills this
    /// in, and that task runs only when one is configured.
    #[serde(default)]
    pub mavlink: Option<MavlinkState>,
    /// Whether FLO is currently writing a recording. MAVLink setup operations
    /// that would change the meaning of recorded positions wait until this is
    /// false.
    #[serde(default)]
    pub is_recording: bool,
    /// True when LOCAL_POSITION_NED is >=10km from global origin.
    #[serde(default)]
    pub local_position_out_of_bounds: bool,
}

impl LocalFloStateInner {
    /// The MAVLink state, created on first use.
    ///
    /// Reaching for this is what marks a flight controller as present, so it is
    /// for flo-mavlink only — anything else would make [`Self::mavlink`] claim
    /// a controller that is not there.
    pub fn mavlink_mut(&mut self) -> &mut MavlinkState {
        self.mavlink.get_or_insert_with(Default::default)
    }

    /// The GNSS mode the flight controller last reported, defaulting to
    /// [`GnssRtkMode::NoGps`] when there is no controller or it has not said.
    pub fn gnss_rtk_mode(&self) -> GnssRtkMode {
        self.mavlink
            .as_ref()
            .and_then(|mavlink| mavlink.gnss_rtk_mode.clone())
            .unwrap_or_default()
    }
}

/// FLO state which is not shared with the BUI.
///
/// This is a resource-counted pointer to [`LocalFloStateInner`]. The pointer
/// can be cheaply cloned.
pub type LocalFloState = std::sync::Arc<std::sync::RwLock<LocalFloStateInner>>;

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone, Copy, Default)]
#[serde(transparent)]
pub struct CamStaleBitmask(u8);

impl CamStaleBitmask {
    pub fn new(is_stale_primary: bool, is_stale_secondary: bool) -> Self {
        Self((is_stale_primary as u8) + 2 * (is_stale_secondary as u8))
    }
    pub fn as_msg(&self) -> &'static str {
        match self.0 {
            0b11 => "Both cameras missing",
            0b01 => "Primary camera missing",
            0b10 => "Secondary camera missing",
            0b00 => "OK",
            _ => "invalid state",
        }
    }
    pub fn as_osd_msg(&self) -> Option<&'static [u8]> {
        match self.0 {
            0b11 => Some(b"FAIL: 12"),
            0b01 => Some(b"FAIL: 1"),
            0b10 => Some(b"FAIL:  2"),
            0b00 => None,
            _ => Some(b"??"),
        }
    }
}

/// The data sent from FLO controller to the BUI
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
#[expect(clippy::large_enum_variant)]
pub enum BuiEventData {
    DeviceState(DeviceState),
    Config(FloControllerConfig),
    StrandCameras(Vec<StrandCamProxyInfo>),
    /// Sent once when a browser connects. Fixed for the life of the process,
    /// so it rides at the head of the stream rather than in the state updates.
    Versions(Vec<ComponentVersion>),
    /// The host name of the machine FLO is running on, which the UI shows in
    /// its title so that one browser with several FLOs open can tell them
    /// apart.
    ///
    /// It has to come from the server: the name in the address bar is whatever
    /// route the browser took — an IP address, an overlay network's name for
    /// the machine, `localhost` — and none of those is what the machine calls
    /// itself. Sent once at the head of the stream, and absent when the server
    /// cannot determine a name.
    Hostname(String),
}

/// What one piece of software in a running FLO was built from.
///
/// FLO is frequently one component of a binary built in a different repository,
/// with its own extensions -- so "which FLO" does not answer "what produced this
/// recording". Each component that can say who it is contributes one of these,
/// and the list is reported by `--version`, written into every `.floz`, and
/// shown in the web UI's footer.
///
/// Kept structured rather than pre-formatted because the three readers want
/// different things: a line of console output, a YAML document to be parsed
/// years later, and a footer.
///
/// A component can only fill this in from its own build script -- Cargo's
/// `rustc-env` reaches just the crate it belongs to -- so these values are
/// passed in rather than discovered.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ComponentVersion {
    /// Package name, e.g. `flo` or the name of a composing binary.
    pub name: String,
    /// Package version, e.g. `0.1.0`.
    pub version: String,
    /// Full git revision the component was built from, or `unknown` when the
    /// build script could not determine one.
    pub git_revision: String,
    /// Whether the working tree had uncommitted changes at build time.
    ///
    /// Without this a revision is not the whole truth: a binary built from a
    /// modified checkout reports the same hash as the commit it was modified
    /// from, and nothing later can tell the two apart. `None` when the build
    /// script did not check.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dirty: Option<bool>,
}

impl std::fmt::Display for ComponentVersion {
    /// One line, as `--version` and the web UI footer show it.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{} {} (git {}{})",
            self.name,
            self.version,
            self.git_revision,
            match self.dirty {
                Some(true) => "-dirty",
                _ => "",
            }
        )
    }
}

// /// Configuration to convert an angle into PWM units
// ///
// /// Currently, this implementation offers no actual configuration and sets an
// /// angle of 0 to have a PWM duration of 1.0 msec and an angle of 90 degrees to
// /// have a PWM duration of 2.0 msec.
// #[derive(Default)]
// pub struct PwmMotorCfg {}

// impl PwmMotorCfg {
//     pub fn pwm(
//         &self,
//         target_angle: &Angle,
//         pwm_config: &PwmConfig,
//         motor_config: &MotorConfig,
//     ) -> PwmDuration {
//         let motor_range = motor_config.endpoint_high.0 - motor_config.endpoint_low.0;
//         let pwm_range = pwm_config.high_value.duration_usec - pwm_config.low_value.duration_usec;
//         let frac = (target_angle.0 - motor_config.endpoint_low.0) / motor_range;
//         let duration_usec = frac * pwm_range + pwm_config.low_value.duration_usec;

//         PwmDuration { duration_usec }
//     }
// }

/// A 2D from sensor center to target. Always in radians.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SensorAngle2D {
    pub x: Angle,
    pub y: Angle,
}

impl SensorAngle2D {
    pub fn new(x: Angle, y: Angle) -> Self {
        Self { x, y }
    }

    pub fn nan() -> Self {
        Self {
            x: Angle::nan(),
            y: Angle::nan(),
        }
    }
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct MotorPositionResult {
    pub local: chrono::DateTime<chrono::Local>,
    /// Motor (encoder) position, relative to frame.
    pub pan_enc: Angle,
    pub tilt_enc: Angle,
    /// Camera rotational position in field CS, IMU-based (may drift). Equal to encoder values for BYO setups.
    pub pan_imu: Angle,
    pub tilt_imu: Angle,
    /// IMU angular speeds (gimbal only). Rotation speed around camera axes; may differ from motor speeds even with a stationary frame.
    pub vpan_imu: Option<FloatType>,
    pub vtilt_imu: Option<FloatType>,
}

impl Default for MotorPositionResult {
    fn default() -> Self {
        Self {
            local: chrono::Local::now(),
            pan_enc: Angle(0.0),
            tilt_enc: Angle(0.0),
            pan_imu: Angle(0.0),
            tilt_imu: Angle(0.0),
            vpan_imu: None,
            vtilt_imu: None,
        }
    }
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone, Copy)]
pub enum MotorDriveMode {
    /// Move to a specified position and hold (drone: relative to frame).
    Position,
    /// Move at a specified speed (drone: relative to earth).
    Speed,
    //Track, //move so that position = (specified_position) + speed * (now() - timestamp) (not yet supported by anything)
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct MotorValueCache {
    pub pan: Angle,
    pub tilt: Angle,
    pub vpan: FloatType,
    pub vtilt: FloatType,
    /// Drive mode applies to pan and tilt only; focus position is always used directly.
    pub drivemode: MotorDriveMode,
    /// If `true`, pan/tilt angles are relative to the drone frame; if `false`, they are IMU-absolute angles.
    pub rel_frame: bool,
    pub focus: FloatType,
}

impl Default for MotorValueCache {
    fn default() -> Self {
        Self {
            pan: Angle(0.0),
            tilt: Angle(0.0),
            vpan: 0.0,
            vtilt: 0.0,
            drivemode: MotorDriveMode::Position,
            rel_frame: true,
            focus: 0.0,
        }
    }
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct TrinamicAxisConfig {
    pub microsteps_per_radian: FloatType,
    /// Override for speed limit (microstep/s).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed_limit: Option<FloatType>,
    /// Override for acceleration (microstep/s²).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub acceleration: Option<FloatType>,
}

impl TrinamicAxisConfig {
    pub fn convert(&self, angle: Angle) -> i32 {
        ((angle.0) * self.microsteps_per_radian).round() as i32
    }
    pub fn convert_back(&self, pos: i32) -> Angle {
        Angle(pos as FloatType / self.microsteps_per_radian)
    }
}

impl Default for TrinamicAxisConfig {
    fn default() -> Self {
        Self {
            microsteps_per_radian: 10_000.0,
            speed_limit: None,
            acceleration: None,
        }
    }
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone, Default)]
pub struct GimbalConfig {
    pub port_path: String,
    pub reverse_pan: bool,
    pub reverse_tilt: bool,
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct ThorlabsGalvoConfig {
    scale: FloatType,
    offset: FloatType,
}

impl ThorlabsGalvoConfig {
    pub fn convert(&self, angle: &Angle) -> u16 {
        ((angle.0) * self.scale + self.offset).round() as u16
    }
}

impl Default for ThorlabsGalvoConfig {
    fn default() -> Self {
        Self {
            scale: 100.0,
            offset: 0.0,
        }
    }
}

#[derive(Debug, Default, PartialEq, Serialize, Deserialize, Clone)]
#[serde(deny_unknown_fields)]
pub struct SoundsFilenames {
    pub enter_manual_open_loop: Option<String>,
    pub enter_closed_loop: Option<String>,
    pub enter_suspended_closed_loop: Option<String>,
    pub enter_acquiring_lock: Option<String>,
}

impl SoundsFilenames {
    pub fn filename(&self, mode: DeviceMode) -> Option<&String> {
        match mode {
            DeviceMode::ManualOpenLoop => self.enter_manual_open_loop.as_ref(),
            DeviceMode::ClosedLoop => self.enter_closed_loop.as_ref(),
            DeviceMode::SuspendedClosedLoop => self.enter_suspended_closed_loop.as_ref(),
            DeviceMode::AcquiringLock => self.enter_acquiring_lock.as_ref(),
        }
    }
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct ClosedLoopErrors {
    pub pan_error: FloatType,
    pub tilt_error: FloatType,
    pub pan_error_variance: FloatType,
    pub tilt_error_variance: FloatType,
    pub pan_error_integral: FloatType,
    pub tilt_error_integral: FloatType,
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct StereopsisState {
    pub ctrd_x_0: FloatType,
    pub ctrd_x_1: FloatType,
    pub dx: FloatType,
    pub dist: FloatType,
}

impl StereopsisState {
    pub fn as_radial_distance(&self) -> RadialDistance {
        RadialDistance(self.dist)
    }
}

/// Result of calibration to calculate error angle from the centroid
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct CentroidToAngleCalibration {
    pub dx_gain: FloatType,
    pub dy_gain: FloatType,
    pub offset: FloatType,
}

/// Result of calibration to calculate distance from stereopsis
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct StereopsisCalibration {
    pub r1_m: FloatType,
    pub x_offset_1_px: FloatType,
    pub r2_m: FloatType,
    pub x_offset_2_px: FloatType,
    pub pixel_size_um: FloatType,
}

impl StereopsisCalibration {
    pub fn centroids_to_distance(
        &self,
        centroids: (MomentCentroid, MomentCentroid),
    ) -> StereopsisState {
        let (centroid_main, centroid_stereo) = centroids;

        let pixel_size = self.pixel_size_um * 1e6;
        let dx = (centroid_main.x() - centroid_stereo.x()) * pixel_size;
        let (r1, r2) = (self.r1_m, self.r2_m);
        let delta1 = (self.x_offset_1_px as FloatType) * pixel_size;
        let delta2 = (self.x_offset_2_px as FloatType) * pixel_size;

        let f = r1 * r2 * (delta1 - delta2) / (r2 - r1);
        let delta_infty = delta1 - f / r1;

        // let R = &self.scale * &self.focal_length_mm *&self.camera_distance_mm
        // /(&self.pixel_size_mm *(dx.abs()));
        let r = f / (dx - delta_infty).abs();

        StereopsisState {
            ctrd_x_0: centroid_main.x(),
            ctrd_x_1: centroid_stereo.x(),
            dx: centroid_main.x() - centroid_stereo.x(),
            dist: r,
        }
    }
}

#[derive(Debug, PartialEq, Eq, Serialize, Deserialize, Clone)]
pub enum TimestampSource {
    BraidTrigger,
    HostAcquiredTimestamp,
}

// This needs to be kept identical to the version in Strand Cam.
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct MomentCentroid {
    pub schema_version: u8,
    pub framenumber: u32,
    pub timestamp_source: TimestampSource,
    pub timestamp: chrono::DateTime<chrono::Utc>,
    pub mu00: FloatType,
    pub mu01: FloatType,
    pub mu10: FloatType,
    pub center_x: u32,
    pub center_y: u32,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub cam_name: CamNameString,
}

impl Default for MomentCentroid {
    fn default() -> Self {
        Self {
            schema_version: Default::default(),
            framenumber: 42,
            timestamp_source: TimestampSource::HostAcquiredTimestamp,
            timestamp: Default::default(),
            mu00: Default::default(),
            mu01: Default::default(),
            mu10: Default::default(),
            center_x: Default::default(),
            center_y: Default::default(),
            cam_name: Default::default(),
        }
    }
}

impl MomentCentroid {
    pub fn x(&self) -> FloatType {
        self.mu10 / self.mu00
    }
    pub fn y(&self) -> FloatType {
        self.mu01 / self.mu00
    }
}

/// A [MomentCentroid] stamped with the time it was received, as saved to the
/// `centroid.csv` file within a `.floz` archive.
///
/// This is kept as a superset of [MomentCentroid] (see the
/// `test_stamped_is_superset` test in the `flo` crate). The `deny_unknown_fields`
/// attribute ensures new fields added to [MomentCentroid] are not silently
/// dropped here.
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
#[serde(deny_unknown_fields)]
pub struct StampedMomentCentroid {
    pub received_timestamp: chrono::DateTime<chrono::Local>,
    pub schema_version: u8,
    pub framenumber: u32,
    pub timestamp_source: TimestampSource,
    pub timestamp: chrono::DateTime<chrono::Utc>,
    pub mu00: FloatType,
    pub mu01: FloatType,
    pub mu10: FloatType,
    pub center_x: u32,
    pub center_y: u32,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub cam_name: CamNameString,
}

impl Default for KalmanFilterParameters {
    fn default() -> Self {
        // RMS values. These are the square roots of the variances this default
        // carried while the pan/tilt filter consumed the fields unsquared, so
        // the effective tuning is unchanged: 1e2 rad²/s³ and 1e-3 rad².
        KalmanFilterParameters {
            motion_noise: 10.0,
            observation_noise: 0.031_622_776_601_683_79,
        }
    }
}

impl Default for FloControllerConfig {
    fn default() -> Self {
        Self {
            // Built in code, so it already uses the current field meanings.
            config_version: CURRENT_CONFIG_VERSION,
            geometry: SystemGeometry::default(),
            pwm_output_enabled: false,
            kalman_filter_parameters: KalmanFilterParameters::default(),
            kalman_filter_dist_parameters: None,
            control_loop_timestep_secs: 0.001,
            kp_pan_angle: 0.0,
            kp_tilt_angle: 0.0,
            ki_pan_angle: 1e3,
            ki_tilt_angle: 1e3,
            kd_pan: 0.0,
            kd_tilt: 0.0,
            centroid_to_sensor_x_angle_func: CentroidToAngleCalibration::default(),
            centroid_to_sensor_y_angle_func: CentroidToAngleCalibration::default(),
            centroid_lag: 0.0,
            stereopsis_calib: None,
            pan_motor_config: Default::default(),
            tilt_motor_config: Default::default(),
            focus_motor_config: Default::default(),
            pan_pwm_config: Default::default(),
            tilt_pwm_config: Default::default(),
            pan_trinamic_config: Default::default(),
            tilt_trinamic_config: Default::default(),
            focus_trinamic_config: Default::default(),
            gimbal_config: None,
            pan_thorlabs_galvo_config: Default::default(),
            tilt_thorlabs_galvo_config: Default::default(),
            tracking_thresholds: Default::default(),
            motor_timeconstant_secs: 0.02,
            encoder_lag: 0.0,
            sounds_filenames: Default::default(),
            osd_config: None,
            highmag_visible_recorder: Default::default(),
            precapture_window_secs: 0.0,
            record_tracking_cam_mp4_with_floz: default_true(),
            rc_config: None,
            mavlink_config: None,
            extensions: serde_yaml::Mapping::new(),
        }
    }
}

impl DeviceState {
    pub fn new(device_id: DeviceId) -> Self {
        Self {
            mode: DeviceMode::ManualOpenLoop,
            motor_type: MotorType::PwmServo,
            focusing: false,
            enqueue_drop: 0,
            cached_motors: MotorValueCache::default(),
            motor_readout: None,
            device_id,
            home_position: (Angle(0.0), Angle(0.0), RadialDistance(1.0)),
            floz_recording_path: None,
            webcam_recording_path: None,
            precapture_window_secs: 0.0,
            precapture_buffered_secs: 0.0,
            stereopsis_state: Default::default(),
            cam_stale: Default::default(),
            display_source: DisplaySource::default(),
            rtp_targets: Vec::new(),
            rtp_send_enabled: default_true(),
            record_tracking_cam_mp4: default_true(),
            mavlink: None,
            imops: Vec::new(),
        }
    }
}

impl Default for CentroidToAngleCalibration {
    fn default() -> Self {
        Self {
            dx_gain: 0.1,
            dy_gain: 0.1,
            offset: 0.0,
        }
    }
}

impl Default for StereopsisCalibration {
    fn default() -> Self {
        Self {
            // completely random values for now
            r1_m: 2.0,
            x_offset_1_px: 20.0,
            r2_m: 5.0,
            x_offset_2_px: 10.0,
            pixel_size_um: 3.4,
        }
    }
}

#[derive(Debug, Default, PartialEq, Serialize, Deserialize, Clone, Copy)]
pub enum DeviceMode {
    #[default]
    ManualOpenLoop,
    /// tracking!
    ClosedLoop,
    /// lost target. Pointing at the last valid observation (no kalman filter extrapolation).
    SuspendedClosedLoop,
    /// at home position, waiting for observations to begin tracking
    AcquiringLock,
}

impl std::fmt::Display for DeviceMode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::ManualOpenLoop => write!(f, "Manual Open Loop"),
            Self::ClosedLoop => write!(f, "Closed Loop"),
            Self::SuspendedClosedLoop => write!(f, "Suspended Closed Loop"),
            Self::AcquiringLock => write!(f, "Acquiring Lock"),
        }
    }
}

impl DeviceMode {
    pub fn is_rel_frame(&self) -> bool {
        !(*self == Self::ClosedLoop || *self == Self::SuspendedClosedLoop)
    }
    pub fn is_armed(&self) -> bool {
        match self {
            Self::ManualOpenLoop => false,
            Self::ClosedLoop => true,
            Self::SuspendedClosedLoop => true,
            Self::AcquiringLock => true,
        }
    }
}

fn unique_id_to_hex(unique_id: &[u8; DEVICE_ID_LEN], hex_out: &mut [u8; DEVICE_ID_LEN * 2]) {
    // This is inspired by stm32_device_signature::device_id_hex()
    let hex = b"0123456789abcdef";
    for (i, b) in unique_id.iter().enumerate() {
        let lo = b & 0xf;
        let hi = (b >> 4) & 0xfu8;
        hex_out[i * 2] = hex[hi as usize];
        hex_out[i * 2 + 1] = hex[lo as usize];
    }
}

// -----------------------------------------------------------------------------

#[derive(Debug)]
pub enum SaveToDiskMsg {
    /// Start or stop saving data to disk.
    ///
    /// On start, the boolean requests that the pre-capture buffer be flushed
    /// into the new recording first (so it begins with the buffered window).
    /// A normal recording passes `false` and ignores the buffer.
    ToggleSavingFloz(Option<(chrono::DateTime<chrono::Local>, camino::Utf8PathBuf, bool)>),
    /// Set the pre-capture buffer window in seconds (0 disables and clears it).
    ///
    /// While not recording, the writer task retains recent data messages in a
    /// RAM ring buffer covering this window. When recording subsequently
    /// starts, the buffered data is written first, so the recording includes
    /// the preceding window. See [`FloCommand::SetPreCaptureSeconds`].
    SetPreCaptureSeconds(FloatType),
    /// FLO's detector settings, sent at start-up and again after every change.
    ///
    /// The writer keeps the latest and writes it into each recording when the
    /// recording is created, as [`IMOPS_FNAME`]. It is not rewritten during a
    /// recording: the change itself is logged in [`BROADWAY_FNAME`], and the
    /// file keeps saying what the recording started with.
    ImOpsSettings(ImOpsSettings),
    /// New centroid data
    CentroidData((chrono::DateTime<chrono::Local>, MomentCentroid)),
    /// New tracking state data
    StampedTrackingState(Box<StampedTrackingState>),
    /// Gimbal encoder offsets
    GimbalEncoderOffsets(GimbalEncoderOffsets),
    /// Gimbal controller identity and stored configuration, read at startup.
    GimbalProvenance(Box<GimbalProvenance>),
    /// Every parameter the flight controller holds, read once per connection.
    ///
    /// Like [`Self::GimbalProvenance`], this is a property of the connection
    /// rather than a time series: the writer keeps it and writes it into every
    /// recording of the session, including ones started before it arrived.
    Px4Params(Box<Px4Params>),
    /// Gimbal encoder data
    GimbalEncoderData(GimbalEncoderData),
    /// Catch-all for (time)stamped JSON data from MAVLink
    MavlinkData(StampedJson),
    /// One complete RTCM3 correction frame received from the NTRIP caster.
    ///
    /// Appended verbatim to [`NTRIP_RTCM_FNAME`] rather than serialized: the
    /// consumer is a GNSS post-processing tool, which wants the byte stream, not
    /// a transcription of it. Frames carry their own GNSS epoch, so no timestamp
    /// is attached — and none would be trustworthy anyway, since a caster's
    /// stream arrives with whatever latency the network had.
    NtripRtcm(Vec<u8>),
    /// Motor positions
    MotorPosition(Box<MotorPositionResult>),
    /// Quit the writing thread.
    ///
    /// This is necessary because we block with no timeout in the writing thread
    /// task, so we have to send a quit message.
    Quit,
    BroadwaySaveToDiskMsg(StampedBMsg),
    /// Append a JSON line to `<output_dir>/<file_name>.jsonl`. The writer
    /// creates each file on the first record. Used by [`Extension`] plug-ins so
    /// they can persist diagnostic events without flo-core having to know what
    /// kinds of events they emit.
    ExtensionRecord {
        file_name: &'static str,
        stamp: chrono::DateTime<chrono::Local>,
        record: serde_json::Value,
    },
}

/// Timestamped broadway message
#[derive(Debug, Serialize, Deserialize)]
pub struct StampedBMsg {
    pub stamp: chrono::DateTime<chrono::Local>,
    pub msg: BMsg,
}

/// Broadway message
#[derive(Debug, Serialize, Deserialize)]
pub enum BMsg {
    FloEvent(FloEvent),
    FloDetectionEvent(FloDetectionEvent),
    DroneEvent(crate::drone_structs::DroneEvent),
    DroneRealtimeEvent(crate::drone_structs::DroneRealtimeEvent),
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct GimbalEncoderOffsets {
    pub pitch: f64,
    pub yaw: f64,
}

/// A per-axis triple, matching the gimbal controller's roll/pitch/yaw ordering.
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone, Copy)]
pub struct AxisTriple<T> {
    pub roll: T,
    pub pitch: T,
    pub yaw: T,
}

/// Identity of the gimbal controller board and the firmware it is running.
///
/// `mcu_id` is the microcontroller's unique device identifier: a hardware
/// serial number for the board, readable over the wire. Without it, "which
/// controller was this?" is unanswerable after the fact.
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct GimbalBoardIdentity {
    /// Unique microcontroller id, lowercase hex. The board's serial number.
    pub mcu_id: String,
    /// Board device id, lowercase hex.
    pub device_id: String,
    pub board_version_raw: u8,
    /// Decoded board version, e.g. `"3.0"`.
    pub board_version: String,
    pub firmware_version_raw: u16,
    /// Decoded firmware version, e.g. `"2.68b7"`.
    pub firmware_version: String,
    pub firmware_extra_id: u32,
    pub board_features_raw: u16,
    /// Decoded feature bits. `Encoders` and `CoggingCorrection` change how an
    /// encoder count becomes an angle, so they are geometry, not trivia.
    pub board_features: Vec<String>,
    pub state_flags_raw: u8,
    pub eeprom_size: u32,
    /// How many profile slots the board has.
    pub profile_slots: u8,
    /// Which profile slot is active. Switching slots replaces the entire
    /// parameter set with no other outward trace.
    pub profile_current: u8,
}

/// The gimbal's stored encoder calibration and configuration.
///
/// Every field here participates in turning a raw encoder count into an angle,
/// so every field is part of the geometric chain even though none of it is
/// mechanical.
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct GimbalEncoderConfig {
    /// Raw stored offset, units of 2^-14 turn.
    pub offset_raw: AxisTriple<i16>,
    /// Offset in turns (`offset_raw / 2^14`), as applied by FLO.
    pub offset_turns: AxisTriple<f64>,
    /// Magnetic field offset calibration, raw units.
    pub field_offset_raw: AxisTriple<i16>,
    /// Gear ratio in units of 0.001. Direct drive reads 1000, i.e. 1.000, in
    /// which case an encoder *scale* is 1 by construction and any apparent
    /// scale error is really something else.
    pub gear_ratio_milli: AxisTriple<u16>,
    pub encoder_type: AxisTriple<u8>,
    pub encoder_cfg: AxisTriple<u8>,
    /// Manual-set time, units of 10 ms.
    pub manual_set_time_10ms: AxisTriple<u8>,
}

/// Everything the gimbal controller can tell us about itself, captured once per
/// connection and stored in the recording.
///
/// The point is that this is *machine-observable*: a controller's configuration
/// can be read at every recording, so a change in it can be detected by
/// comparing consecutive recordings rather than by hoping someone remembered to
/// write down that they re-ran a calibration.
///
/// `raw_payloads` keeps the verbatim response bytes of each query, so a future
/// analysis can re-parse fields nobody thought to name today. Provenance you
/// have to anticipate is provenance you will lose.
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct GimbalProvenance {
    pub queried_at: chrono::DateTime<chrono::Local>,
    pub board: Option<GimbalBoardIdentity>,
    pub encoders: Option<GimbalEncoderConfig>,
    /// SHA-256 over the verbatim configuration payloads, excluding anything
    /// that varies between boots. Two recordings sharing this digest were made
    /// under an identical controller configuration; a change between
    /// consecutive recordings *is* an adjustment event, whether or not anyone
    /// logged one.
    pub config_fingerprint_sha256: Option<String>,
    /// Which payloads the fingerprint covers, in digest order.
    pub fingerprint_covers: Vec<String>,
    /// Verbatim response payloads, keyed by command name, lowercase hex.
    pub raw_payloads: std::collections::BTreeMap<String, String>,
    /// Queries that went unanswered. Recorded rather than omitted: a board that
    /// does not support a query is a fact about the board.
    pub unanswered: Vec<String>,
}

/// One parameter's value, as the flight controller reported its type.
///
/// MAVLink carries every value in a single `float` field and PX4 does not
/// convert: an integer parameter travels as the *bit pattern* of the integer,
/// and only `param_type` says which reading is the right one. Keeping the two
/// apart here means the recorded file says `1` for an int32 and `1.0` for a
/// float, so a reader need not guess either.
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone, Copy)]
#[serde(untagged)]
pub enum Px4ParamValue {
    Int(i32),
    Real(f32),
}

/// Every parameter the flight controller holds, read once per connection and
/// stored in each recording made afterwards.
///
/// This is the flight controller's half of a recording's provenance: what it was
/// tuned to, how its sensors were calibrated, what it was logging. A later
/// analysis can compare consecutive recordings and see that something was
/// changed between them, rather than hoping someone wrote it down.
///
/// # Why every parameter, and not only the changed ones
///
/// `param show -c` in the MAVLink shell lists only parameters that differ from
/// their firmware default, which is much the shorter list and the one a person
/// wants to read. It is not a list FLO can ask for: PX4 computes it on board
/// against defaults compiled into the firmware, and the MAVLink parameter
/// protocol transmits values only -- never defaults, and no "is default" flag.
/// Recovering it would mean fetching the firmware's parameter metadata, which
/// PX4 offers over MAVLink FTP or an HTTP URL, neither reliably available to an
/// aircraft in a field.
///
/// So FLO records everything, which is a superset: given the firmware's
/// parameter metadata, the changed-only view can be computed offline from this
/// file at any later date, whereas anything not recorded now is gone.
#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct Px4Params {
    /// When the read finished.
    pub retrieved_at: chrono::DateTime<chrono::Local>,
    /// How many parameters the flight controller said it had, from the
    /// `param_count` every `PARAM_VALUE` carries.
    pub reported_count: u16,
    /// Whether every one of them arrived. A snapshot is stored either way: a
    /// partial parameter set is worth more than none, provided nothing mistakes
    /// it for a complete one.
    pub complete: bool,
    /// The parameters, by name.
    pub params: std::collections::BTreeMap<String, Px4ParamValue>,
    /// Indices the flight controller never sent, when `complete` is false.
    ///
    /// Indices rather than names because a parameter that never arrived is one
    /// whose name FLO never learned. Empty when complete.
    pub missing_indices: Vec<u16>,
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct GimbalEncoderData {
    pub local: chrono::DateTime<chrono::Local>,
    pub timestamp_ms: u16,
    pub imu_angle_roll: i32,
    pub imu_angle_pitch: i32,
    pub imu_angle_yaw: i32,
    pub gyro_data_roll: i32,
    pub gyro_data_pitch: i32,
    pub gyro_data_yaw: i32,
    pub encoder_raw24_roll: i32,
    pub encoder_raw24_pitch: i32,
    pub encoder_raw24_yaw: i32,
}

#[derive(Debug, PartialEq, Serialize, Deserialize, Clone)]
pub struct GimbalRPY {
    pub roll: i32,
    pub pitch: i32,
    pub yaw: i32,
}

#[derive(Debug, PartialEq, Clone, Serialize, Deserialize)]
pub struct StampedJson {
    pub local: chrono::DateTime<chrono::Local>,
    pub typ: String,
    pub data: serde_json::Value,
}

impl StampedJson {
    pub fn new<T>(val: &T, typ: String) -> eyre::Result<Self>
    where
        T: Serialize,
    {
        let local = chrono::Local::now();
        let data = serde_json::to_value(val)?;
        Ok(Self { local, typ, data })
    }
}

// -----------------------------------------------------------------------------

#[cfg(feature = "full")]
/// Get all socket addresses on all interfaces for which this socket address can
/// be reached.
///
/// If this cannot be determined because it is an IPv6 unspecified address,
/// `None` is returned. (This could be fixed in the future.)
pub fn all_addrs(orig_addr: std::net::SocketAddr) -> Option<Vec<std::net::SocketAddr>> {
    use std::net::SocketAddr;

    if orig_addr.ip().is_unspecified() {
        let mut ifaces: Vec<_> = if_addrs::get_if_addrs()
            .unwrap_or_else(|e| {
                tracing::error!("Failed to get local interface addresses: {}", e);
                Default::default()
            })
            .into_iter()
            .filter_map(|iface| {
                let r: Option<SocketAddr> = match (orig_addr, iface.ip()) {
                    (SocketAddr::V4(mut sock_v4), std::net::IpAddr::V4(ipv4)) => {
                        sock_v4.set_ip(ipv4);
                        Some(sock_v4.into())
                    }
                    (SocketAddr::V6(_), std::net::IpAddr::V6(_)) => {
                        // TODO: how to specify interface in socket? At least
                        // for link local addresses, need to specify interface.
                        // See https://superuser.com/a/99753.
                        None
                    }
                    _ => None,
                };
                r
            })
            .collect();
        ifaces.sort();
        if ifaces.is_empty() {
            None
        } else {
            Some(ifaces)
        }
    } else {
        Some(vec![orig_addr])
    }
}

// -----------------------------------------------------------------------------
// HTTP stuff
pub const EVENT_NAME: &str = "flo-evt";

/// Event name for the server-is-quitting SSE message.
///
/// Broadcast to every connected browser just before the server shuts down so
/// that all clients (not only the one that initiated the quit) show the "FLO
/// has quit" screen and stop trying to reconnect.
pub const FLO_QUIT_EVENT_NAME: &str = "flo-quit";

#[derive(Debug, PartialEq, Eq, Clone, Serialize, Deserialize)]
pub struct RecordingPath {
    path: String,
    start_time: chrono::DateTime<chrono::Local>,
    current_size_bytes: Option<usize>,
}

impl RecordingPath {
    pub fn new(path: String) -> Self {
        let start_time = chrono::Local::now();
        RecordingPath::from_path_and_time(path, start_time)
    }
    pub fn from_path_and_time(path: String, start_time: chrono::DateTime<chrono::Local>) -> Self {
        Self {
            path,
            start_time,
            current_size_bytes: None,
        }
    }
    pub fn path(&self) -> String {
        self.path.clone()
    }
    pub fn start_time(&self) -> chrono::DateTime<chrono::Local> {
        self.start_time
    }
}

// -----------------------------------------------------------------------------

/// A helper to deserialize `FloatType`, treating JSON null as f64::NAN. See
/// https://github.com/serde-rs/json/issues/202
///
/// Caution: inf and -inf are serialized to null, so they will be deserialized
/// as NAN with this. Another caution: this in installed for all serde
/// deserializers, not just JSON. In other words, even if format can
/// serialize/deserialize NAN with no trouble, this deserialized will
/// nevertheless still be used.
fn deserialize_float_null_as_nan<'de, D: Deserializer<'de>>(des: D) -> Result<FloatType, D::Error> {
    let optional = Option::<FloatType>::deserialize(des)?;
    Ok(optional.unwrap_or(FloatType::NAN))
}

// -----------------------------------------------------------------------------
// tests

#[test]
fn a_page_title_names_the_machine_and_then_the_page() {
    assert_eq!(page_title(Some("airborne2"), None), "FLO airborne2");
    assert_eq!(
        page_title(Some("airborne2"), Some("webcam")),
        "FLO airborne2 webcam"
    );
}

#[test]
fn a_page_title_leaves_out_what_it_does_not_know() {
    // No host name yet, or a machine that reports none: the title is what the
    // served HTML already carries, so connecting does not make it flicker.
    assert_eq!(page_title(None, None), "FLO");
    // And no double space where the name would have gone.
    assert_eq!(page_title(None, Some("webcam")), "FLO webcam");
}

#[test]
fn strand_cam_proxy_info_uses_braid_compatible_name_encoding() {
    let info = StrandCamProxyInfo::new(StrandCamRole::Main, "camera one/left".to_string());
    assert_eq!(info.name, "camera one/left");
    assert_eq!(info.proxy_prefix, "/camera/camera%20one%2Fleft/");
}

/// Test [deserialize_float_null_as_nan] above in both CBOR (which natively
/// represents NaN and infinity) and JSON (which cannot).
#[test]
fn test_serde_nan() -> eyre::Result<()> {
    #[derive(Debug, Serialize, Deserialize)]
    struct MyStruct {
        angle: Angle,
        dist: RadialDistance,
    }

    // with finite floats
    let finite = MyStruct {
        angle: Angle(0.0),
        dist: RadialDistance(1.234),
    };

    let has_nans = MyStruct {
        angle: Angle(FloatType::NAN),
        dist: RadialDistance(FloatType::NAN),
    };

    // JSON with finite values
    let buf = serde_json::to_string(&finite)?;
    let normal_floats: MyStruct = serde_json::from_str(&buf)?;
    assert!((normal_floats.angle.0).abs() < 1e-10);
    assert!((normal_floats.dist.0 - 1.234).abs() < 1e-10);

    // JSON with NAN values
    let buf = serde_json::to_string(&has_nans)?;
    let with_nans: MyStruct = serde_json::from_str(&buf)?;
    assert!(with_nans.angle.0.is_nan());
    assert!(with_nans.dist.0.is_nan());

    Ok(())
}

#[test]
fn test_motor_position_result_csv_serialize_with_imu_velocity() -> eyre::Result<()> {
    use std::io::Write;

    let motor_position = MotorPositionResult {
        local: chrono::Local::now(),
        pan_enc: Angle(0.1),
        tilt_enc: Angle(0.2),
        pan_imu: Angle(0.3),
        tilt_imu: Angle(0.4),
        vpan_imu: Some(0.5),
        vtilt_imu: Some(0.6),
    };

    let motor_position_no_imu = MotorPositionResult {
        local: chrono::Local::now(),
        pan_enc: Angle(1.1),
        tilt_enc: Angle(1.2),
        pan_imu: Angle(1.3),
        tilt_imu: Angle(1.4),
        vpan_imu: None,
        vtilt_imu: None,
    };

    let wtr: Box<dyn Write + Send> = Box::new(Vec::<u8>::new());
    let mut motor_position_wtr = csv::Writer::from_writer(wtr);
    motor_position_wtr.serialize(motor_position)?;
    motor_position_wtr.serialize(motor_position_no_imu)?;
    motor_position_wtr.flush()?;

    Ok(())
}

/// A config written before versioning existed holds variances in
/// `kalman_filter_parameters`. Migrating must square-root them, so that the
/// filter — which now squares them — sees exactly the `Q` and `R` that the old
/// file produced under the old code.
#[test]
fn test_migrate_converts_legacy_kalman_variances_to_rms() {
    use approx::assert_relative_eq;

    // The values config-byo.yaml carried while these fields were variances.
    let mut cfg = FloControllerConfig {
        config_version: LEGACY_CONFIG_VERSION,
        kalman_filter_parameters: KalmanFilterParameters {
            motion_noise: 3.0,
            observation_noise: 1e-4,
        },
        kalman_filter_dist_parameters: Some(KalmanFilterParameters {
            motion_noise: 20.0,
            observation_noise: 5e-4,
        }),
        ..Default::default()
    };

    let notes = migrate_config(&mut cfg).unwrap();

    assert_eq!(notes.len(), 1, "expected one conversion, got {notes:?}");
    assert_eq!(cfg.config_version, CURRENT_CONFIG_VERSION);

    // Squaring the migrated RMS values recovers the variances the file meant.
    let p = &cfg.kalman_filter_parameters;
    assert_relative_eq!(sq(p.motion_noise), 3.0, max_relative = 1e-12);
    assert_relative_eq!(sq(p.observation_noise), 1e-4, max_relative = 1e-12);

    // The distance block was always RMS, so it must be left exactly alone.
    let d = cfg.kalman_filter_dist_parameters.as_ref().unwrap();
    assert_eq!(d.motion_noise, 20.0);
    assert_eq!(d.observation_noise, 5e-4);
}

/// Migrating twice must not convert twice. Guards the case where a config is
/// round-tripped through the migration more than once.
#[test]
fn test_migrate_config_is_idempotent() {
    let mut cfg = FloControllerConfig {
        config_version: LEGACY_CONFIG_VERSION,
        kalman_filter_parameters: KalmanFilterParameters {
            motion_noise: 3.0,
            observation_noise: 1e-4,
        },
        ..Default::default()
    };

    assert_eq!(migrate_config(&mut cfg).unwrap().len(), 1);
    let once = cfg.clone();

    assert!(
        migrate_config(&mut cfg).unwrap().is_empty(),
        "second migration should be a no-op"
    );
    assert_eq!(cfg, once);
}

/// An already-current config must be left untouched and reported as such, so
/// the operator is not warned about a file that needs no attention.
#[test]
fn test_migrate_config_leaves_current_config_alone() {
    let cfg = FloControllerConfig {
        kalman_filter_parameters: KalmanFilterParameters {
            motion_noise: 1.732_050_807_568_877_2,
            observation_noise: 0.01,
        },
        ..Default::default()
    };
    let mut migrated = cfg.clone();

    assert!(migrate_config(&mut migrated).unwrap().is_empty());
    assert_eq!(migrated, cfg);
}

/// A negative variance cannot be square-rooted. Erroring beats storing the
/// resulting `NaN`, which would quietly disable the filter for the whole flight.
#[test]
fn test_migrate_config_rejects_negative_legacy_variance() {
    for params in [
        KalmanFilterParameters {
            motion_noise: -1.0,
            observation_noise: 1e-4,
        },
        KalmanFilterParameters {
            motion_noise: 3.0,
            observation_noise: -1e-4,
        },
    ] {
        let mut cfg = FloControllerConfig {
            config_version: LEGACY_CONFIG_VERSION,
            kalman_filter_parameters: params,
            ..Default::default()
        };
        assert!(migrate_config(&mut cfg).is_err());
    }
}

/// A config from a newer FLO may use field meanings this build does not know,
/// so refuse it rather than misinterpret it.
#[test]
fn test_migrate_config_rejects_a_future_version() {
    let mut cfg = FloControllerConfig {
        config_version: CURRENT_CONFIG_VERSION + 1,
        ..Default::default()
    };
    assert!(migrate_config(&mut cfg).is_err());
}
