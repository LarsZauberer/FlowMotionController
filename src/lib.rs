#![allow(clippy::missing_safety_doc)]

mod calibration;
#[path = "../shared/protocol.rs"]
#[allow(dead_code)]
mod protocol;

use calibration::{Calibration, grip_pose_alignment, hand_pose_roll};
use protocol::{
    BUTTON_A, BUTTON_B, BUTTON_GRIP, BUTTON_JOYSTICK, BUTTON_SYSTEM, BUTTON_TRIGGER, FRAME_SIZE,
    InputFrame,
};
use std::env;
use std::ffi::{CStr, c_char, c_void};
use std::io::ErrorKind;
use std::net::{SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};
use std::{slice, thread};

const INPUT_TIMEOUT: Duration = Duration::from_millis(500);

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct FlowMotionInput {
    pub trigger: u8,
    pub a: u8,
    pub b: u8,
    pub grip: u8,
    pub system: u8,
    pub joystick_button: u8,
    pub joystick_x: f32,
    pub joystick_y: f32,
}

#[derive(Clone, Copy, Debug)]
struct ReceivedFrame {
    frame: InputFrame,
    received_at: Instant,
}

struct SharedState {
    latest: Option<ReceivedFrame>,
    peer: Option<SocketAddr>,
}

impl SharedState {
    fn new() -> Self {
        Self {
            latest: None,
            peer: None,
        }
    }
}

struct Runtime {
    left: Arc<Mutex<SharedState>>,
    right: Arc<Mutex<SharedState>>,
    stop: Arc<AtomicBool>,
    servers: Vec<JoinHandle<()>>,
    calibration: Calibration,
}

impl Drop for Runtime {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        for server in self.servers.drain(..) {
            let _ = server.join();
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct FlowMotionVec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct FlowMotionQuat {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct FlowMotionRelation {
    pub relation_flags: i32,
    pub orientation: FlowMotionQuat,
    pub position: FlowMotionVec3,
    pub linear_velocity: FlowMotionVec3,
    pub angular_velocity: FlowMotionVec3,
}

type Vec3 = FlowMotionVec3;
type Quat = FlowMotionQuat;

fn env_string(name: &str, default: &str) -> String {
    env::var(name).unwrap_or_else(|_| default.to_owned())
}

pub(crate) fn normalized(q: Quat) -> Quat {
    let length = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).sqrt();
    if length == 0.0 {
        Quat {
            w: 1.0,
            ..Quat::default()
        }
    } else {
        Quat {
            x: q.x / length,
            y: q.y / length,
            z: q.z / length,
            w: q.w / length,
        }
    }
}

pub(crate) fn quat_mul(a: Quat, b: Quat) -> Quat {
    Quat {
        x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    }
}

pub(crate) fn rotate(q: Quat, v: Vec3) -> Vec3 {
    let qv = Vec3 {
        x: q.y * v.z - q.z * v.y,
        y: q.z * v.x - q.x * v.z,
        z: q.x * v.y - q.y * v.x,
    };
    let qqv = Vec3 {
        x: q.y * qv.z - q.z * qv.y,
        y: q.z * qv.x - q.x * qv.z,
        z: q.x * qv.y - q.y * qv.x,
    };
    Vec3 {
        x: v.x + 2.0 * (q.w * qv.x + qqv.x),
        y: v.y + 2.0 * (q.w * qv.y + qqv.y),
        z: v.z + 2.0 * (q.w * qv.z + qqv.z),
    }
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3 {
        x: a.y * b.z - a.z * b.y,
        y: a.z * b.x - a.x * b.z,
        z: a.x * b.y - a.y * b.x,
    }
}

fn handle_frame(shared: &Arc<Mutex<SharedState>>, peer: SocketAddr, frame: InputFrame) {
    handle_frame_at(shared, peer, frame, Instant::now());
}

fn handle_frame_at(
    shared: &Arc<Mutex<SharedState>>,
    peer: SocketAddr,
    frame: InputFrame,
    now: Instant,
) {
    let mut shared = shared.lock().expect("input lock poisoned");
    let session_expired = shared
        .latest
        .is_none_or(|previous| now.duration_since(previous.received_at) > INPUT_TIMEOUT);
    if !session_expired && shared.peer != Some(peer) {
        return;
    }
    if session_expired {
        shared.peer = Some(peer);
    } else if let Some(previous) = shared.latest
        && !sequence_is_newer(frame.sequence, previous.frame.sequence)
    {
        return;
    }
    shared.latest = Some(ReceivedFrame {
        frame,
        received_at: now,
    });
}

fn sequence_is_newer(sequence: u32, previous: u32) -> bool {
    let difference = sequence.wrapping_sub(previous);
    difference != 0 && difference < (1 << 31)
}

fn run_server(socket: UdpSocket, shared: Arc<Mutex<SharedState>>, stop: Arc<AtomicBool>) {
    let mut receive = [0_u8; 256];
    while !stop.load(Ordering::Acquire) {
        match socket.recv_from(&mut receive) {
            Ok((FRAME_SIZE, peer)) => {
                if let Some(frame) = InputFrame::decode(&receive[..FRAME_SIZE]) {
                    handle_frame(&shared, peer, frame);
                }
            }
            Ok(_) => {}
            Err(error)
                if matches!(
                    error.kind(),
                    ErrorKind::Interrupted | ErrorKind::TimedOut | ErrorKind::WouldBlock
                ) => {}
            Err(error) => {
                eprintln!("Flow Motion Controller socket stopped: {error}");
                return;
            }
        }
    }
}

fn new_runtime() -> Option<Runtime> {
    let calibration = match Calibration::load() {
        Ok(calibration) => calibration,
        Err(error) => {
            eprintln!("{error}");
            return None;
        }
    };
    let left = Arc::new(Mutex::new(SharedState::new()));
    let right = Arc::new(Mutex::new(SharedState::new()));
    let stop = Arc::new(AtomicBool::new(false));
    let servers = if calibration.is_requested() {
        Vec::new()
    } else {
        let right_address = env_string("FMC_RIGHT_LISTEN_ADDR", "0.0.0.0:4242");
        let left_address = env_string("FMC_LEFT_LISTEN_ADDR", "0.0.0.0:4243");
        let bind = |hand: &str, address: &str| -> Option<UdpSocket> {
            let socket = UdpSocket::bind(address)
                .inspect_err(|error| {
                    eprintln!("Failed to bind {hand}-hand UDP input on {address}: {error}")
                })
                .ok()?;
            socket
                .set_read_timeout(Some(Duration::from_millis(100)))
                .inspect_err(|error| {
                    eprintln!("Failed to configure {hand}-hand UDP input on {address}: {error}")
                })
                .ok()?;
            Some(socket)
        };
        let right_socket = bind("right", &right_address)?;
        let left_socket = bind("left", &left_address)?;
        let right_server = match thread::Builder::new()
            .name("flow-motion-controller-right".to_owned())
            .spawn({
                let shared = Arc::clone(state_for_hand(&left, &right, false));
                let stop = Arc::clone(&stop);
                move || run_server(right_socket, shared, stop)
            }) {
            Ok(server) => server,
            Err(error) => {
                eprintln!("Failed to start right-hand UDP input server: {error}");
                return None;
            }
        };
        let left_server = match thread::Builder::new()
            .name("flow-motion-controller-left".to_owned())
            .spawn({
                let shared = Arc::clone(state_for_hand(&left, &right, true));
                let stop = Arc::clone(&stop);
                move || run_server(left_socket, shared, stop)
            }) {
            Ok(server) => server,
            Err(error) => {
                eprintln!("Failed to start left-hand UDP input server: {error}");
                stop.store(true, Ordering::Release);
                let _ = right_server.join();
                return None;
            }
        };
        eprintln!("Flow Motion Controller listening for right-hand UDP input on {right_address}");
        eprintln!("Flow Motion Controller listening for left-hand UDP input on {left_address}");
        vec![right_server, left_server]
    };
    Some(Runtime {
        left,
        right,
        stop,
        servers,
        calibration,
    })
}

fn poll_runtime(runtime: &Runtime, is_left: bool) -> FlowMotionInput {
    let shared = state_for_hand(&runtime.left, &runtime.right, is_left);
    poll_state_at(shared, Instant::now())
}

fn state_for_hand<'a>(
    left: &'a Arc<Mutex<SharedState>>,
    right: &'a Arc<Mutex<SharedState>>,
    is_left: bool,
) -> &'a Arc<Mutex<SharedState>> {
    if is_left { left } else { right }
}

fn poll_state_at(shared: &Mutex<SharedState>, now: Instant) -> FlowMotionInput {
    let shared = shared.lock().expect("input lock poisoned");
    let Some(received) = shared.latest else {
        return FlowMotionInput::default();
    };

    if now.duration_since(received.received_at) > INPUT_TIMEOUT {
        return FlowMotionInput::default();
    }

    input_from_frame(received.frame)
}

fn input_from_frame(frame: InputFrame) -> FlowMotionInput {
    let buttons = frame.buttons;
    FlowMotionInput {
        trigger: u8::from(buttons & BUTTON_TRIGGER != 0),
        a: u8::from(buttons & BUTTON_A != 0),
        b: u8::from(buttons & BUTTON_B != 0),
        grip: u8::from(buttons & BUTTON_GRIP != 0),
        system: u8::from(buttons & BUTTON_SYSTEM != 0),
        joystick_button: u8::from(buttons & BUTTON_JOYSTICK != 0),
        joystick_x: f32::from(frame.joystick_x) / f32::from(i16::MAX),
        joystick_y: f32::from(frame.joystick_y) / f32::from(i16::MAX),
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn flow_motion_rust_create() -> *mut c_void {
    new_runtime()
        .map(|runtime| Box::into_raw(Box::new(Arc::new(runtime))).cast())
        .unwrap_or(std::ptr::null_mut())
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn flow_motion_rust_clone(state: *const c_void) -> *mut c_void {
    if state.is_null() {
        return std::ptr::null_mut();
    }
    let runtime = unsafe { &*state.cast::<Arc<Runtime>>() };
    Box::into_raw(Box::new(Arc::clone(runtime))).cast()
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn flow_motion_rust_destroy(state: *mut c_void) {
    if !state.is_null() {
        unsafe { drop(Box::from_raw(state.cast::<Arc<Runtime>>())) };
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn flow_motion_rust_poll(
    state: *const c_void,
    is_left: bool,
    out_input: *mut FlowMotionInput,
) -> bool {
    if state.is_null() || out_input.is_null() {
        return false;
    }
    let runtime = unsafe { &*state.cast::<Arc<Runtime>>() };
    unsafe { *out_input = poll_runtime(runtime, is_left) };
    true
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn flow_motion_rust_should_calibrate(
    state: *const c_void,
    is_left: bool,
) -> bool {
    if state.is_null() {
        return false;
    }
    let runtime = unsafe { &*state.cast::<Arc<Runtime>>() };
    runtime.calibration.requested(is_left)
}

#[unsafe(no_mangle)]
pub extern "C" fn flow_motion_rust_calibration_duration_ms() -> u32 {
    Calibration::duration_ms()
}

#[unsafe(no_mangle)]
pub extern "C" fn flow_motion_rust_calibration_countdown_ms() -> u32 {
    Calibration::countdown_ms()
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn flow_motion_rust_save_calibration(
    state: *const c_void,
    is_left: bool,
    serial: *const c_char,
    tracker_samples: *const FlowMotionQuat,
    head_samples: *const FlowMotionQuat,
    sample_count: usize,
) -> bool {
    if state.is_null()
        || serial.is_null()
        || tracker_samples.is_null()
        || head_samples.is_null()
        || sample_count == 0
    {
        return false;
    }
    let runtime = unsafe { &*state.cast::<Arc<Runtime>>() };
    let serial = unsafe { CStr::from_ptr(serial) };
    let Ok(serial) = serial.to_str() else {
        eprintln!("Tracker serial is not valid UTF-8");
        return false;
    };
    let tracker_samples = unsafe { slice::from_raw_parts(tracker_samples, sample_count) };
    let head_samples = unsafe { slice::from_raw_parts(head_samples, sample_count) };
    match runtime
        .calibration
        .save(is_left, serial, tracker_samples, head_samples)
    {
        Ok(()) => true,
        Err(error) => {
            eprintln!("Failed to save calibration: {error}");
            false
        }
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn flow_motion_rust_write_calibration_status(
    state: *const c_void,
    success: bool,
) -> bool {
    if state.is_null() {
        return false;
    }
    let runtime = unsafe { &*state.cast::<Arc<Runtime>>() };
    runtime.calibration.write_status(success)
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn flow_motion_rust_apply_offset(
    state: *const c_void,
    is_left: bool,
    is_grip: bool,
    relation: *mut FlowMotionRelation,
) {
    if state.is_null() || relation.is_null() {
        return;
    }
    let runtime = unsafe { &*state.cast::<Arc<Runtime>>() };
    let relation = unsafe { &mut *relation };
    let offset = runtime.calibration.offset(is_left);
    let world_offset = rotate(relation.orientation, offset.position);
    relation.position.x += world_offset.x;
    relation.position.y += world_offset.y;
    relation.position.z += world_offset.z;
    relation.orientation = normalized(quat_mul(relation.orientation, offset.orientation));
    relation.orientation = normalized(quat_mul(relation.orientation, hand_pose_roll(is_left)));
    if is_grip {
        relation.orientation = normalized(quat_mul(relation.orientation, grip_pose_alignment()));
    }
    let tangential_velocity = cross(relation.angular_velocity, world_offset);
    relation.linear_velocity.x += tangential_velocity.x;
    relation.linear_velocity.y += tangential_velocity.y;
    relation.linear_velocity.z += tangential_velocity.z;
}

#[cfg(test)]
mod input_tests {
    use super::*;

    #[test]
    fn sequence_order_handles_duplicates_and_wraparound() {
        assert!(sequence_is_newer(11, 10));
        assert!(!sequence_is_newer(10, 10));
        assert!(!sequence_is_newer(9, 10));
        assert!(sequence_is_newer(0, u32::MAX));
    }

    #[test]
    fn canonical_hand_selection_routes_controller_states_independently() {
        let left = Arc::new(Mutex::new(SharedState::new()));
        let right = Arc::new(Mutex::new(SharedState::new()));
        let start = Instant::now();
        handle_frame_at(
            &left,
            "127.0.0.1:4243".parse().unwrap(),
            InputFrame {
                buttons: BUTTON_A,
                joystick_x: i16::MIN,
                ..InputFrame::default()
            },
            start,
        );
        handle_frame_at(
            &right,
            "127.0.0.1:4242".parse().unwrap(),
            InputFrame {
                buttons: BUTTON_B,
                joystick_y: i16::MAX,
                ..InputFrame::default()
            },
            start,
        );

        let left_input = poll_state_at(state_for_hand(&left, &right, true), start);
        let right_input = poll_state_at(state_for_hand(&left, &right, false), start);
        assert_eq!(left_input.a, 1);
        assert_eq!(left_input.b, 0);
        assert_eq!(
            left_input.joystick_x,
            f32::from(i16::MIN) / f32::from(i16::MAX)
        );
        assert_eq!(right_input.a, 0);
        assert_eq!(right_input.b, 1);
        assert_eq!(right_input.joystick_y, 1.0);
    }

    #[test]
    fn another_udp_sender_waits_for_the_active_session_to_expire() {
        let shared = Arc::new(Mutex::new(SharedState::new()));
        let start = Instant::now();
        let first_peer = "127.0.0.1:4242".parse().unwrap();
        let second_peer = "127.0.0.1:4243".parse().unwrap();

        handle_frame_at(
            &shared,
            first_peer,
            InputFrame {
                sequence: 10,
                ..InputFrame::default()
            },
            start,
        );
        handle_frame_at(
            &shared,
            second_peer,
            InputFrame {
                sequence: 11,
                ..InputFrame::default()
            },
            start + Duration::from_millis(1),
        );
        assert_eq!(shared.lock().unwrap().latest.unwrap().frame.sequence, 10);

        handle_frame_at(
            &shared,
            second_peer,
            InputFrame {
                sequence: 0,
                ..InputFrame::default()
            },
            start + INPUT_TIMEOUT + Duration::from_millis(1),
        );
        let state = shared.lock().unwrap();
        assert_eq!(state.peer, Some(second_peer));
        assert_eq!(state.latest.unwrap().frame.sequence, 0);
    }
}
