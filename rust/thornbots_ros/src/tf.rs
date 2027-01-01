// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

//! Transform lookups with tf2's semantics: interpolation inside each frame's history, no
//! extrapolation, and a cleared buffer when the clock jumps back.

use std::collections::{HashMap, HashSet, VecDeque};
use std::fmt;
use std::sync::{Arc, Mutex, MutexGuard};

use rclrs::*;
use ros_env::geometry_msgs::msg::{Quaternion, Transform as TransformMsg, TransformStamped};
use ros_env::tf2_msgs::msg::TFMessage;

use crate::node;

pub type Vector3 = [f64; 3];

/// x, y, z, w.
pub type Rotation = [f64; 4];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform {
    pub translation: Vector3,
    pub rotation: Rotation,
}

impl Transform {
    pub const IDENTITY: Self = Self {
        translation: [0.0; 3],
        rotation: [0.0, 0.0, 0.0, 1.0],
    };

    /// `self` after `other`.
    pub fn then(&self, other: &Self) -> Self {
        Self {
            translation: self.apply(other.translation),
            rotation: multiply(self.rotation, other.rotation),
        }
    }

    pub fn inverse(&self) -> Self {
        let [x, y, z, w] = self.rotation;
        let rotation = [-x, -y, -z, w];
        Self {
            translation: rotate(rotation, self.translation.map(|v| -v)),
            rotation,
        }
    }

    pub fn apply(&self, point: Vector3) -> Vector3 {
        let turned = rotate(self.rotation, point);
        std::array::from_fn(|i| turned[i] + self.translation[i])
    }

    pub fn rotate(&self, vector: Vector3) -> Vector3 {
        rotate(self.rotation, vector)
    }

    pub fn yaw(&self) -> f64 {
        yaw(self.rotation)
    }

    /// Linear in translation, slerp in rotation.
    pub fn interpolate(&self, other: &Self, fraction: f64) -> Self {
        let (a, b) = (self.translation, other.translation);
        Self {
            translation: std::array::from_fn(|i| a[i] + (b[i] - a[i]) * fraction),
            rotation: slerp(self.rotation, other.rotation, fraction),
        }
    }
}

impl From<&TransformMsg> for Transform {
    fn from(t: &TransformMsg) -> Self {
        Self {
            translation: [t.translation.x, t.translation.y, t.translation.z],
            rotation: rotation(&t.rotation),
        }
    }
}

impl From<&Transform> for TransformMsg {
    fn from(t: &Transform) -> Self {
        let mut out = Self::default();
        [out.translation.x, out.translation.y, out.translation.z] = t.translation;
        [
            out.rotation.x,
            out.rotation.y,
            out.rotation.z,
            out.rotation.w,
        ] = t.rotation;
        out
    }
}

pub fn rotation(q: &Quaternion) -> Rotation {
    [q.x, q.y, q.z, q.w]
}

pub fn yaw([x, y, z, w]: Rotation) -> f64 {
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

fn dot(a: Rotation, b: Rotation) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

fn multiply([ax, ay, az, aw]: Rotation, [bx, by, bz, bw]: Rotation) -> Rotation {
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by + ay * bw + az * bx - ax * bz,
        aw * bz + az * bw + ax * by - ay * bx,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

fn rotate([x, y, z, w]: Rotation, v: Vector3) -> Vector3 {
    let cross = |a: Vector3, b: Vector3| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let axis = [x, y, z];
    let t = cross(axis, v).map(|c| 2.0 * c);
    let u = cross(axis, t);
    std::array::from_fn(|i| v[i] + w * t[i] + u[i])
}

fn slerp(a: Rotation, b: Rotation, fraction: f64) -> Rotation {
    let cosine = dot(a, b);
    // Take the short way round.
    let (b, cosine) = if cosine < 0.0 {
        (b.map(|v| -v), -cosine)
    } else {
        (b, cosine)
    };
    let angle = cosine.min(1.0).acos();
    let (wa, wb) = if angle.sin() < 1e-9 {
        (1.0 - fraction, fraction)
    } else {
        (
            ((1.0 - fraction) * angle).sin() / angle.sin(),
            (fraction * angle).sin() / angle.sin(),
        )
    };
    std::array::from_fn(|i| wa * a[i] + wb * b[i])
}

/// The unit quaternion tf2 stores: w positive when it is over a half, else the largest axis is.
fn canonical(q: Rotation) -> Rotation {
    let length = dot(q, q).sqrt();
    let q = q.map(|v| v / length);
    let [x, y, z, w] = q;
    let leading = if w.abs() > 0.5 {
        w
    } else if x.abs() < y.abs() {
        if y.abs() < z.abs() {
            z
        } else {
            y
        }
    } else if x.abs() < z.abs() {
        z
    } else {
        x
    };
    if leading < 0.0 {
        q.map(|v| -v)
    } else {
        q
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum At {
    /// The newest time at which every frame on the path is known.
    Latest,
    /// ns; 0 means `Latest`, as in tf2.
    Time(i64),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TfError {
    UnknownFrame(String),
    NotConnected(String, String),
    /// The lookup is outside `frame`'s history, which covers `oldest` to `newest`, ns.
    Extrapolation {
        frame: String,
        requested: i64,
        oldest: i64,
        newest: i64,
    },
    Loop(String),
}

impl TfError {
    /// True when waiting may help: the lookup is newer than the newest transform.
    pub fn is_future(&self) -> bool {
        matches!(self, Self::Extrapolation { requested, newest, .. } if requested > newest)
    }
}

impl fmt::Display for TfError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let s = |ns: &i64| *ns as f64 * 1e-9;
        match self {
            Self::UnknownFrame(frame) => write!(f, "frame \"{frame}\" does not exist"),
            Self::NotConnected(a, b) => {
                write!(f, "frames \"{a}\" and \"{b}\" are not in the same tree")
            }
            Self::Extrapolation {
                frame,
                requested,
                oldest,
                newest,
            } => write!(
                f,
                "lookup of \"{frame}\" at {:.6} is outside its history, {:.6} to {:.6}",
                s(requested),
                s(oldest),
                s(newest)
            ),
            Self::Loop(frame) => write!(f, "the tree above frame \"{frame}\" contains a loop"),
        }
    }
}

impl std::error::Error for TfError {}

#[derive(PartialEq)]
struct Sample {
    t: i64,
    parent: String,
    transform: Transform,
}

enum History {
    Static(Sample),
    /// Oldest first; equal stamps in order of arrival.
    Moving(VecDeque<Sample>),
}

impl History {
    /// The newest sample's time (0 if static) and parent.
    fn latest(&self) -> Option<(i64, &str)> {
        match self {
            Self::Static(sample) => Some((0, &sample.parent)),
            Self::Moving(samples) => samples.back().map(|s| (s.t, s.parent.as_str())),
        }
    }

    /// The parent and the frame in it at `t`, or the range covered.
    fn at(&self, t: i64) -> Result<(&str, Transform), (i64, i64)> {
        let samples = match self {
            Self::Static(sample) => return Ok((&sample.parent, sample.transform)),
            Self::Moving(samples) => samples,
        };
        let (Some(oldest), Some(newest)) = (samples.front(), samples.back()) else {
            return Err((0, 0));
        };
        if t == 0 || t == newest.t {
            return Ok((&newest.parent, newest.transform));
        }
        if t == oldest.t {
            return Ok((&oldest.parent, oldest.transform));
        }
        if t < oldest.t || t > newest.t {
            return Err((oldest.t, newest.t));
        }
        let i = samples.partition_point(|s| s.t <= t);
        let (before, after) = (&samples[i - 1], &samples[i]);
        // Interpolating across a change of parent means nothing.
        let transform = if before.parent == after.parent {
            let fraction = (t - before.t) as f64 / (after.t - before.t) as f64;
            before.transform.interpolate(&after.transform, fraction)
        } else {
            before.transform
        };
        Ok((&before.parent, transform))
    }
}

/// ns
const HISTORY: i64 = 10_000_000_000;

const MAX_DEPTH: usize = 1000;

#[derive(Default)]
pub struct TfTree {
    frames: HashMap<String, History>,
    /// Every frame ever named, parents and cleared frames included.
    known: HashSet<String>,
}

fn strip(frame: &str) -> &str {
    frame.strip_prefix('/').unwrap_or(frame)
}

impl TfTree {
    pub fn insert(&mut self, message: &TransformStamped, is_static: bool) {
        let (parent, child) = (
            strip(&message.header.frame_id),
            strip(&message.child_frame_id),
        );
        let mut transform = Transform::from(&message.transform);
        transform.rotation = canonical(transform.rotation);
        let values = transform.translation.iter().chain(&transform.rotation);
        if parent.is_empty()
            || child.is_empty()
            || parent == child
            || values.into_iter().any(|v| v.is_nan())
        {
            return;
        }
        for frame in [parent, child] {
            if !self.known.contains(frame) {
                self.known.insert(frame.into());
            }
        }
        let sample = Sample {
            t: node::nanoseconds(&message.header.stamp),
            parent: parent.into(),
            transform,
        };
        if is_static {
            self.frames.insert(child.into(), History::Static(sample));
            return;
        }
        let history = self
            .frames
            .entry(child.into())
            .or_insert_with(|| History::Moving(VecDeque::new()));
        if let History::Static(_) = history {
            *history = History::Moving(VecDeque::new());
        }
        let History::Moving(samples) = history else {
            return;
        };
        // As in tf2, the sample being added does not itself push older ones out.
        if let Some(oldest) = samples.back().map(|newest| newest.t - HISTORY) {
            while samples.front().is_some_and(|first| first.t < oldest) {
                samples.pop_front();
            }
            if sample.t < oldest {
                return;
            }
        }
        let i = samples.partition_point(|s| s.t <= sample.t);
        let repeated = samples
            .range(..i)
            .rev()
            .take_while(|s| s.t == sample.t)
            .any(|s| *s == sample);
        if !repeated {
            samples.insert(i, sample);
        }
    }

    /// Drops everything but the static transforms.
    pub fn clear(&mut self) {
        for history in self.frames.values_mut() {
            if let History::Moving(samples) = history {
                samples.clear();
            }
        }
    }

    fn latest(&self, frame: &str) -> Option<(i64, &str)> {
        self.frames.get(frame)?.latest()
    }

    /// `frame`'s parent and place in it at `t`; `None` for a root.
    fn at(&self, frame: &str, t: i64) -> Result<Option<(&str, Transform)>, TfError> {
        let Some(history) = self.frames.get(frame) else {
            return Ok(None);
        };
        history
            .at(t)
            .map(Some)
            .map_err(|(oldest, newest)| TfError::Extrapolation {
                frame: frame.into(),
                requested: t,
                oldest,
                newest,
            })
    }

    /// The newest time every moving frame between the two has reached; 0 if none moves.
    fn common_time(&self, target: &str, source: &str) -> Result<i64, TfError> {
        // Stamp 0 is a static frame, or "latest": neither limits the answer.
        let earliest = |times: &mut dyn Iterator<Item = i64>| {
            times.filter(|t| *t != 0).min().unwrap_or_default()
        };
        let mut up: Vec<(i64, &str)> = Vec::new();
        let mut frame = source;
        while let Some((t, parent)) = self.latest(frame) {
            up.push((t, parent));
            if parent == target {
                return Ok(earliest(&mut up.iter().map(|(t, _)| *t)));
            }
            if up.len() > MAX_DEPTH {
                return Err(TfError::Loop(source.into()));
            }
            frame = parent;
        }
        let mut down = Vec::new();
        let mut frame = target;
        while let Some((t, parent)) = self.latest(frame) {
            down.push(t);
            if let Some(common) = up.iter().position(|(_, above)| *above == parent) {
                let up = up[..=common].iter().map(|(t, _)| *t);
                return Ok(earliest(&mut up.chain(down)));
            }
            if parent == source {
                return Ok(earliest(&mut down.into_iter()));
            }
            if down.len() > MAX_DEPTH {
                return Err(TfError::Loop(target.into()));
            }
            frame = parent;
        }
        Err(TfError::NotConnected(target.into(), source.into()))
    }

    /// `source` in `target`, and the time it holds for (`At::Latest` over static frames gives 0).
    pub fn lookup(&self, target: &str, source: &str, at: At) -> Result<(Transform, i64), TfError> {
        self.walk(target, source, at).map(|(mut found, t)| {
            found.rotation = canonical(found.rotation);
            (found, t)
        })
    }

    fn walk(&self, target: &str, source: &str, at: At) -> Result<(Transform, i64), TfError> {
        let requested = match at {
            At::Latest => 0,
            At::Time(t) => t,
        };
        if target == source {
            let t = match requested {
                0 => self.latest(target).map_or(0, |(t, _)| t),
                t => t,
            };
            return Ok((Transform::IDENTITY, t));
        }
        for frame in [target, source] {
            if !self.known.contains(frame) {
                return Err(TfError::UnknownFrame(frame.into()));
            }
        }
        let t = match requested {
            0 => self.common_time(target, source)?,
            t => t,
        };

        let mut source_in_top = Transform::IDENTITY;
        let (mut top, mut depth) = (source, 0);
        // A frame whose history misses `t` ends the climb, but may still be the common ancestor.
        let mut blocked = None;
        loop {
            match self.at(top, t) {
                Ok(Some(_)) if top == target => return Ok((source_in_top, t)),
                Ok(Some((parent, transform))) => {
                    source_in_top = transform.then(&source_in_top);
                    top = parent;
                }
                Ok(None) => break,
                Err(error) => {
                    blocked = Some(error);
                    break;
                }
            }
            depth += 1;
            if depth > MAX_DEPTH {
                return Err(TfError::Loop(source.into()));
            }
        }

        let mut target_in_top = Transform::IDENTITY;
        let (mut frame, mut depth) = (target, 0);
        while frame != top {
            let Some((parent, transform)) = self.at(frame, t)? else {
                return Err(
                    blocked.unwrap_or_else(|| TfError::NotConnected(target.into(), source.into()))
                );
            };
            if frame == source {
                return Ok((target_in_top.inverse(), t));
            }
            target_in_top = transform.then(&target_in_top);
            frame = parent;
            depth += 1;
            if depth > MAX_DEPTH {
                return Err(TfError::Loop(target.into()));
            }
        }
        Ok((target_in_top.inverse().then(&source_in_top), t))
    }
}

struct Buffer {
    tree: TfTree,
    node: Node,
    clock: Clock,
    last: i64,
}

impl Buffer {
    /// rclrs has no jump callbacks, so this runs before each use. As in tf2, only simulated time
    /// clears: a wall clock step must not.
    fn clear_if_time_went_back(&mut self) {
        if !matches!(self.clock.clock_type(), ClockType::RosTime) {
            return;
        }
        let now = self.clock.now().nsec;
        if now < self.last {
            log_warn!(
                &*self.node,
                "Detected jump back in time. Clearing TF buffer."
            );
            self.tree.clear();
        }
        self.last = now;
    }
}

/// Listens to /tf and /tf_static.
pub struct TfListener {
    buffer: Arc<Mutex<Buffer>>,
    _worker: Worker<()>,
    _subscriptions: [WorkerSubscription<TFMessage, ()>; 2],
}

impl TfListener {
    pub fn new(node: &Node) -> Result<Self, RclrsError> {
        let buffer = Arc::new(Mutex::new(Buffer {
            tree: TfTree::default(),
            node: Arc::clone(node),
            clock: node.get_clock(),
            last: i64::MIN,
        }));
        // Its own worker, so lookups in a callback see transforms that arrived during it.
        let worker = node.create_worker(());
        let insert = |is_static: bool| {
            let buffer = Arc::clone(&buffer);
            move |message: TFMessage| {
                let mut buffer = lock(&buffer);
                buffer.clear_if_time_went_back();
                for transform in &message.transforms {
                    buffer.tree.insert(transform, is_static);
                }
            }
        };
        let moving = worker.create_subscription("/tf".keep_last(100), insert(false))?;
        let fixed = worker.create_subscription(
            "/tf_static".keep_last(100).reliable().transient_local(),
            insert(true),
        )?;
        Ok(Self {
            buffer,
            _worker: worker,
            _subscriptions: [moving, fixed],
        })
    }

    pub fn lookup(&self, target: &str, source: &str, at: At) -> Result<(Transform, i64), TfError> {
        let mut buffer = lock(&self.buffer);
        buffer.clear_if_time_went_back();
        buffer.tree.lookup(target, source, at)
    }
}

fn lock(buffer: &Mutex<Buffer>) -> MutexGuard<'_, Buffer> {
    // A panicking holder leaves at worst one missing transform.
    buffer
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// Publishes on /tf with tf2's QoS.
pub fn broadcaster(node: &Node) -> Result<Publisher<TFMessage>, RclrsError> {
    node.create_publisher("/tf".keep_last(100))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stamped(t: i64, parent: &str, child: &str, x: f64, yaw: f64) -> TransformStamped {
        let mut out = TransformStamped::default();
        out.header.stamp = node::stamp(t);
        out.header.frame_id = parent.into();
        out.child_frame_id = child.into();
        out.transform = (&Transform {
            translation: [x, 0.0, 0.0],
            rotation: [0.0, 0.0, (yaw / 2.0).sin(), (yaw / 2.0).cos()],
        })
            .into();
        out
    }

    fn assert_near(a: Vector3, b: Vector3) {
        for (a, b) in a.iter().zip(b) {
            assert!((a - b).abs() < 1e-12, "{a} {b}");
        }
    }

    #[test]
    fn looks_up_through_the_common_ancestor_and_interpolates() {
        let mut tree = TfTree::default();
        tree.insert(&stamped(0, "root", "head", 1.0, 0.0), true);
        tree.insert(&stamped(100, "odom", "root", 0.0, 0.0), false);
        tree.insert(&stamped(200, "odom", "root", 2.0, 1.0), false);
        tree.insert(&stamped(100, "odom", "other", 5.0, 0.0), false);
        tree.insert(&stamped(200, "odom", "other", 5.0, 0.0), false);
        let (head, t) = tree.lookup("odom", "head", At::Time(150)).unwrap();
        assert_eq!(t, 150);
        assert_near(head.translation, [1.0 + 0.5f64.cos(), 0.5f64.sin(), 0.0]);
        assert!((head.yaw() - 0.5).abs() < 1e-12);
        let (back, _) = tree.lookup("head", "odom", At::Time(150)).unwrap();
        assert_near(head.then(&back).translation, [0.0; 3]);
        let (other, _) = tree.lookup("other", "odom", At::Time(150)).unwrap();
        assert_near(other.translation, [-5.0, 0.0, 0.0]);
    }

    #[test]
    fn latest_is_the_newest_time_every_frame_has() {
        let mut tree = TfTree::default();
        for t in [100, 200] {
            tree.insert(&stamped(t, "map", "odom", t as f64, 0.0), false);
        }
        for t in [100, 300] {
            tree.insert(&stamped(t, "odom", "root", 0.0, 0.0), false);
        }
        assert_eq!(tree.lookup("map", "root", At::Latest).unwrap().1, 200);
        assert_eq!(tree.lookup("odom", "root", At::Latest).unwrap().1, 300);
    }

    #[test]
    fn never_extrapolates() {
        let mut tree = TfTree::default();
        tree.insert(&stamped(100, "odom", "root", 0.0, 0.0), false);
        tree.insert(&stamped(200, "odom", "root", 1.0, 0.0), false);
        assert!(!tree
            .lookup("odom", "root", At::Time(99))
            .unwrap_err()
            .is_future());
        assert!(tree
            .lookup("odom", "root", At::Time(201))
            .unwrap_err()
            .is_future());
        assert!(tree.lookup("odom", "root", At::Time(200)).is_ok());
    }

    #[test]
    fn unknown_and_disconnected_frames_are_errors() {
        let mut tree = TfTree::default();
        tree.insert(&stamped(0, "a", "b", 0.0, 0.0), true);
        tree.insert(&stamped(0, "c", "d", 0.0, 0.0), true);
        assert!(matches!(
            tree.lookup("a", "nope", At::Latest),
            Err(TfError::UnknownFrame(_))
        ));
        assert!(matches!(
            tree.lookup("b", "d", At::Latest),
            Err(TfError::NotConnected(..))
        ));
        assert_eq!(
            tree.lookup("a", "a", At::Latest).unwrap().0,
            Transform::IDENTITY
        );
    }

    #[test]
    fn keeps_ten_seconds_and_clearing_keeps_static_frames() {
        let mut tree = TfTree::default();
        tree.insert(&stamped(0, "root", "head", 1.0, 0.0), true);
        let second = |s: i64| stamped(s * 1_000_000_000, "odom", "root", 0.0, 0.0);
        let covers = |tree: &TfTree, ns: i64| tree.lookup("odom", "root", At::Time(ns)).is_ok();
        for s in 1..=13 {
            tree.insert(&second(s), false);
        }
        assert!(!covers(&tree, 1_999_999_999));
        assert!(covers(&tree, 2_000_000_000));
        // After a gap the old samples stay until the next one, so the gap is interpolated.
        tree.insert(&second(30), false);
        assert!(covers(&tree, 3_000_000_000));
        tree.insert(&second(31), false);
        assert!(!covers(&tree, 29_999_999_999));
        tree.insert(&second(20), false);
        assert!(!covers(&tree, 20_000_000_000));
        tree.clear();
        assert!(tree.lookup("odom", "head", At::Latest).is_err());
        assert!(tree.lookup("root", "head", At::Latest).is_ok());
    }

    fn x_at(tree: &TfTree, parent: &str, t: i64) -> f64 {
        let (root, _) = tree.lookup(parent, "root", At::Time(t)).unwrap();
        root.translation[0]
    }

    #[test]
    fn equal_stamps_are_all_kept_in_order_of_arrival() {
        let mut tree = TfTree::default();
        for (t, x) in [(100, 1.0), (200, 2.0), (300, 3.0), (200, 20.0), (200, 2.0)] {
            tree.insert(&stamped(t, "odom", "root", x, 0.0), false);
        }
        let xs = [100, 150, 200, 250, 300].map(|t| x_at(&tree, "odom", t));
        assert_eq!(xs, [1.0, 1.5, 20.0, 11.5, 3.0]);
        for (t, x) in [(300, 30.0), (100, 10.0)] {
            tree.insert(&stamped(t, "odom", "root", x, 0.0), false);
        }
        let xs = [100, 150, 250, 300].map(|t| x_at(&tree, "odom", t));
        assert_eq!(xs, [1.0, 6.0, 11.5, 30.0]);
    }

    #[test]
    fn time_zero_is_the_latest() {
        let mut tree = TfTree::default();
        for t in [100, 200] {
            tree.insert(&stamped(t, "odom", "root", t as f64, 0.0), false);
        }
        let (root, t) = tree.lookup("odom", "root", At::Time(0)).unwrap();
        assert_eq!((root.translation[0], t), (200.0, 200));
    }

    #[test]
    fn latest_follows_the_parents_of_the_common_time() {
        let mut tree = TfTree::default();
        tree.insert(&stamped(100, "odom", "root", 1.0, 0.0), false);
        tree.insert(&stamped(200, "map", "root", 2.0, 0.0), false);
        tree.insert(&stamped(100, "root", "head", 5.0, 0.0), false);
        tree.insert(&stamped(0, "map", "odom", 10.0, 0.0), true);
        let (head, t) = tree.lookup("map", "head", At::Latest).unwrap();
        assert_eq!((head.translation[0], t), (16.0, 100));
    }

    #[test]
    fn quaternions_are_normalised_and_only_nan_is_refused() {
        let mut tree = TfTree::default();
        let mut message = stamped(5, "odom", "root", 1.0, 1.0);
        message.transform.rotation.z *= 1.1;
        message.transform.rotation.w *= 1.1;
        tree.insert(&message, false);
        let (root, _) = tree.lookup("odom", "root", At::Time(5)).unwrap();
        assert!((dot(root.rotation, root.rotation) - 1.0).abs() < 1e-15);
        assert!((root.yaw() - 1.0).abs() < 1e-15);
        message.child_frame_id = "zero".into();
        message.transform.rotation = Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 0.0,
        };
        tree.insert(&message, false);
        assert!(matches!(
            tree.lookup("odom", "zero", At::Latest),
            Err(TfError::UnknownFrame(_))
        ));
    }

    #[test]
    fn a_leading_slash_is_dropped_on_insert_but_refused_in_a_lookup() {
        let mut tree = TfTree::default();
        tree.insert(&stamped(5, "/odom", "/root", 1.0, 0.0), false);
        assert!(tree.lookup("odom", "root", At::Time(5)).is_ok());
        assert!(tree.lookup("/odom", "root", At::Time(5)).is_err());
    }

    #[test]
    fn a_loop_is_an_error_unless_the_target_is_met_first() {
        let mut tree = TfTree::default();
        tree.insert(&stamped(5, "a", "b", 1.0, 0.0), false);
        tree.insert(&stamped(5, "b", "a", 1.0, 0.0), false);
        tree.insert(&stamped(5, "c", "d", 1.0, 0.0), false);
        for at in [At::Latest, At::Time(5)] {
            assert!(tree.lookup("a", "b", at).is_ok());
            assert!(matches!(tree.lookup("d", "a", at), Err(TfError::Loop(_))));
        }
    }

    #[test]
    fn a_frame_changes_between_static_and_moving_without_keeping_its_past() {
        let mut tree = TfTree::default();
        tree.insert(&stamped(5, "odom", "root", 1.0, 0.0), true);
        tree.insert(&stamped(9, "odom", "root", 2.0, 0.0), false);
        assert!(tree.lookup("odom", "root", At::Time(5)).is_err());
        tree.insert(&stamped(9, "odom", "root", 3.0, 0.0), true);
        assert_eq!(x_at(&tree, "odom", 5), 3.0);
    }

    #[test]
    fn slerp_takes_the_short_way_round() {
        let a = Transform::IDENTITY;
        let b = Transform {
            rotation: [0.0, 0.0, -0.5f64.sin(), -0.5f64.cos()],
            ..a
        };
        assert!((a.interpolate(&b, 0.5).yaw() - 0.5).abs() < 1e-12);
    }
}
