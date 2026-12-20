use super::{
    Arm, Axes, Bones, Joint, LOCAL, Leg, Pivot, Q, V, add, arc, axis, bones_of, conj, cross, dot, find_legs, len, mul,
    pool, pos, rig_print, rotate, scale, slots, smooth, sub, unit, valid, world_bone, wrist_candidates,
};
use crate::pose::whole::{Rigid, Summary, apart};
use crate::pose::{Bone, parent, shape};
use crate::world;
use larp_mod_api::{Guid, Mod, script};
use std::collections::HashMap;
use std::f32::consts::{PI, TAU};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, RwLock};
use std::time::Instant;

pub(crate) const SECONDS: f32 = 1.0;
pub(crate) const BACKWARD: f32 = 2.1;
const LET_GO: f32 = 0.14;
const CHANNELS: usize = 14;
const SOLE: f32 = 0.10;

type Key = (f32, [f32; CHANNELS]);

#[rustfmt::skip]
const FORWARD: [Key; 8] = [
    (0.00, [0.00, 0.00, 0.12, 0.00, 0.15, 0.25, -0.10, 0.20, -0.05, 0.30, -0.28, -0.08, 0.30, -0.28]),
    (0.14, [0.60, 0.30, 0.75, 0.30, 1.20, 1.55, 0.10, 0.70, 0.05, 0.42, 0.10, 0.00, 0.36, -0.10]),
    (0.30, [2.35, 0.55, 1.05, 0.70, 1.60, 1.95, 1.00, 1.30, 0.06, 0.28, -0.08, -0.05, 0.24, -0.18]),
    (0.46, [3.95, 0.45, 1.05, 0.65, 1.85, 2.25, 1.50, 1.85, -0.02, 0.25, -0.20, -0.06, 0.24, -0.20]),
    (0.62, [5.40, 0.25, 0.88, 0.35, 1.75, 2.30, 1.25, 2.05, -0.04, 0.27, -0.20, -0.06, 0.25, -0.20]),
    (0.76, [6.10, 0.10, 0.65, 0.10, 1.40, 1.95, 0.55, 1.65, -0.05, 0.30, -0.18, -0.08, 0.28, -0.20]),
    (0.88, [TAU, 0.00, 0.35, 0.00, 0.80, 1.20, 0.15, 0.80, -0.05, 0.31, -0.22, -0.08, 0.30, -0.24]),
    (1.00, [TAU, 0.00, 0.12, 0.00, 0.15, 0.25, -0.10, 0.20, -0.05, 0.30, -0.28, -0.08, 0.30, -0.28]),
];

#[rustfmt::skip]
const BACK: [Key; 8] = [
    (0.00, [0.00, 0.00, 0.12, 0.00, 0.15, 0.25, -0.10, 0.20, -0.05, 0.30, -0.28, -0.08, 0.30, -0.28]),
    (0.15, [0.40, 0.05, 0.70, 0.35, 1.50, 2.05, 1.20, 1.95, -0.02, 0.32, -0.10, -0.06, 0.28, -0.18]),
    (0.31, [1.75, 0.25, 1.05, 0.75, 1.95, 2.15, 1.70, 2.05, 0.02, 0.26, -0.10, -0.05, 0.24, -0.18]),
    (0.47, [3.25, 0.35, 1.10, 0.75, 2.00, 2.00, 1.75, 1.90, 0.06, 0.26, 0.05, -0.04, 0.24, -0.12]),
    (0.63, [4.80, 0.20, 1.00, 0.45, 1.85, 2.15, 1.45, 2.05, 0.02, 0.30, -0.10, -0.06, 0.26, -0.18]),
    (0.78, [5.95, 0.05, 0.72, 0.15, 1.45, 2.05, 0.85, 1.90, -0.04, 0.30, -0.18, -0.08, 0.28, -0.20]),
    (0.89, [TAU, 0.00, 0.35, 0.00, 0.80, 1.20, 0.20, 0.85, -0.05, 0.31, -0.22, -0.08, 0.30, -0.24]),
    (1.00, [TAU, 0.00, 0.12, 0.00, 0.15, 0.25, -0.10, 0.20, -0.05, 0.30, -0.28, -0.08, 0.30, -0.28]),
];

pub(crate) fn curve<const N: usize>(keys: &[(f32, [f32; N])], at: f32) -> [f32; N] {
    let last = keys.len() - 1;
    let at = at.clamp(keys[0].0, keys[last].0);
    let i = keys.iter().rposition(|k| k.0 <= at).unwrap_or(0).min(last - 1);
    let width = keys[i + 1].0 - keys[i].0;
    let x = (at - keys[i].0) / width;
    std::array::from_fn(|c| {
        let slope = |j: usize| (keys[j + 1].1[c] - keys[j].1[c]) / (keys[j + 1].0 - keys[j].0);
        let tangent = |j: usize| {
            if j == 0 || j == last {
                return 0.;
            }
            let (a, b) = (slope(j - 1), slope(j));
            if a * b <= 0. { 0. } else { 2. * a * b / (a + b) }
        };
        let (a, b) = (keys[i].1[c], keys[i + 1].1[c]);
        let (u, v) = (x * x, x * x * x);
        a * (2. * v - 3. * u + 1.)
            + b * (3. * u - 2. * v)
            + width * (tangent(i) * (v - 2. * u + x) + tangent(i + 1) * (v - u))
    })
}

pub(crate) fn wrap(a: f32) -> f32 {
    (a + PI).rem_euclid(TAU) - PI
}

fn fade(t: f32) -> f32 {
    smooth(t / 0.10) * smooth((SECONDS - t) / 0.14)
}

#[derive(Clone, Copy, Debug)]
struct Shape {
    angle: f32,
    twist: f32,
    bend: f32,
    chin: f32,
    thigh: [f32; 2],
    knee: [f32; 2],
    hand: [V; 2],
}

impl Shape {
    fn at(t: f32, back: bool, right: bool) -> Shape {
        let k = curve(if back { &BACK } else { &FORWARD }, t / SECONDS);
        let side = if right { 1. } else { -1. };
        let pair = |lead: f32, trail: f32| if right { [trail, lead] } else { [lead, trail] };
        let hands = [[k[8], k[9], k[10]], [k[11], k[12], k[13]]];
        Shape {
            angle: k[0],
            twist: side * k[1],
            bend: k[2],
            chin: k[3],
            thigh: pair(k[4], k[6]),
            knee: pair(k[5], k[7]),
            hand: if right { [hands[1], hands[0]] } else { hands },
        }
    }
}

struct Rig {
    axes: Axes,
    head: V,
    spine: Pivot,
    spine_at: V,
    chin: Option<Pivot>,
    legs: [(Leg, V); 2],
    toes: [Option<V>; 2],
    held: Vec<Joint>,
    arms: [Option<(Arm, V)>; 2],
    ground: f32,
    tilt: f32,
}

const FLAT: V = [0., 0.14, -0.06];
const UPRIGHT: f32 = 0.05;

fn toes_of(ankle: usize, bones: &[Bone], parents: &[Option<usize>]) -> Option<V> {
    let offset = |i: usize| sub(pos(&bones[i]), pos(&bones[ankle]));
    let below = |i: usize| std::iter::successors(parents[i], |&j| parents[j]).take(12).any(|j| j == ankle);
    let near = |i: &usize| (0.08..0.26).contains(&len(offset(*i)));
    let widest = |a: &usize, b: &usize| len(offset(*a)).total_cmp(&len(offset(*b)));
    let after = || ankle + 1..bones.len();
    after()
        .filter(|&i| parents[i] == Some(ankle))
        .filter(near)
        .max_by(widest)
        .or_else(|| after().filter(|&i| below(i)).filter(near).max_by(widest))
        .map(offset)
}

fn held_above(
    ends: &[usize],
    driven: &[usize],
    root: usize,
    known: &Bones,
    bones: &[Bone],
    parents: &[Option<usize>],
) -> Vec<Joint> {
    let mut held: Vec<usize> = ends
        .iter()
        .flat_map(|&end| std::iter::successors(parents[end], |&j| parents[j]).take(32).take_while(|&j| j != root))
        .filter(|j| known.animated(*j) && !driven.contains(j))
        .collect();
    held.sort_unstable();
    held.dedup();
    held.into_iter().filter_map(|j| Some(Pivot::new(j, bones, parents)?.turned([0., 0., 0., 1.]))).collect()
}

struct Frame {
    angle: f32,
    joints: Vec<Joint>,
    turn: Q,
    from: V,
    to: V,
}

impl Frame {
    fn moved(&self, p: V) -> V {
        add(self.to, rotate(self.turn, sub(p, self.from)))
    }

    fn placed(&self, (q, p): Game) -> Game {
        (mul(self.turn, q), self.moved(p))
    }
}

fn pitch(direction: f32) -> V {
    [0., direction.sin(), -direction.cos()]
}

impl Rig {
    fn new(
        axes: Axes,
        bones: &[Bone],
        head: usize,
        spine: Pivot,
        chin: Option<Pivot>,
        legs: [Leg; 2],
        arms: [Option<Arm>; 2],
    ) -> Option<Rig> {
        let p = |i: usize| pos(&bones[i]);
        let legs = legs.map(|leg| {
            let hip = p(leg.hip.index);
            (leg, hip)
        });
        let arms = arms.map(|arm| {
            arm.map(|arm| {
                let shoulder = p(arm.shoulder.index);
                (arm, shoulder)
            })
        });
        let ground = legs
            .iter()
            .map(|(leg, hip)| dot(add(*hip, add(leg.upper, leg.lower)), axes.up) - SOLE)
            .fold(f32::INFINITY, f32::min);
        let torso = sub(p(head), p(spine.index));
        let tilt = (dot(torso, axes.forward).atan2(dot(torso, axes.up)) - UPRIGHT).clamp(0., 0.9);
        (ground.is_finite() && tilt.is_finite()).then_some(Rig {
            head: p(head),
            spine_at: p(spine.index),
            spine,
            chin,
            legs,
            toes: [None; 2],
            held: Vec::new(),
            arms,
            ground,
            tilt,
            axes,
        })
    }

    fn stands_on(mut self, floor: Option<f32>) -> Rig {
        if let Some(floor) = floor.filter(|floor| (-0.45..0.30).contains(&(floor - self.ground))) {
            self.ground = floor;
        }
        self
    }

    fn holding(mut self, root: usize, known: &Bones, bones: &[Bone], parents: &[Option<usize>], head: usize) -> Rig {
        let mut driven = vec![self.spine.index];
        driven.extend(self.chin.map(|chin| chin.index));
        for (leg, _) in &self.legs {
            driven.extend([leg.hip.index, leg.knee.index]);
            driven.extend(leg.ankle.map(|ankle| ankle.index));
        }
        for (arm, _) in self.arms.iter().flatten() {
            driven.extend([arm.shoulder.index, arm.elbow.index]);
        }
        let mut ends = driven.clone();
        ends.push(head);
        self.toes = self.legs.each_ref().map(|(leg, _)| toes_of(leg.ankle?.index, bones, parents));
        self.held = held_above(&ends, &driven, root, known, bones, parents);
        self
    }

    fn frame(&self, t: f32, travel: f32, back: bool, right: bool) -> Option<Frame> {
        let goal = wrap(if back { travel - PI } else { travel });
        self.frame_toward(t, travel, goal, back, right)
    }

    fn frame_toward(&self, t: f32, travel: f32, goal: f32, back: bool, right: bool) -> Option<Frame> {
        let axes = &self.axes;
        let shape = Shape::at(t, back, right);
        let u = t / SECONDS;
        let lean = axis(axes.right, self.tilt - shape.bend);
        let bent = |v: V| add(self.spine_at, rotate(lean, sub(v, self.spine_at)));
        let spin = if back { shape.angle } else { -shape.angle };
        let mut joints = self.held.clone();
        joints.push(self.spine.turned(lean));
        if let Some(chin) = self.chin {
            joints.push(chin.turned(axis(axes.right, -shape.chin)));
        }
        let mut points = Vec::with_capacity(14);
        points.push((bent(self.head), 0.15));
        points.push((self.spine_at, 0.13));
        points.push((bent(scale(add(self.head, self.spine_at), 0.5)), 0.14));
        for (i, (leg, hip)) in self.legs.iter().enumerate() {
            let side = if i == 0 { -1. } else { 1. };
            let (thigh, shin) = (shape.thigh[i], shape.thigh[i] - shape.knee[i]);
            let splay = axis([0., 0., 1.], -side * 0.16 * (thigh / 1.8).clamp(0., 1.));
            let aimed = |a: f32| axes.map(rotate(splay, pitch(a)));
            let (up, down) = (scale(aimed(thigh), len(leg.upper)), scale(aimed(shin), len(leg.lower)));
            let high = arc(leg.upper, up)?;
            let low = arc(leg.lower, down)?;
            joints.push(leg.hip.turned(high));
            joints.push(leg.knee.turned(mul(conj(high), low)));
            let level = -wrap(shin + spin);
            let flat = level.clamp(-0.65, 0.55) * (1. - smooth((level.abs() - 0.9) / 0.8));
            if let Some(foot) = leg.ankle {
                let pitched = axis([1., 0., 0.], shin + flat);
                let toes = match self.toes[i] {
                    Some(toes) => arc(toes, axes.map(rotate(splay, rotate(pitched, FLAT))))?,
                    None => axis(axes.right, shin + flat),
                };
                joints.push(foot.turned(mul(conj(low), toes)));
            }
            let (knee, ankle) = (add(*hip, up), add(add(*hip, up), down));
            let toe = add(ankle, axes.map(rotate(axis([1., 0., 0.], shin + flat), [0., 0.15, -0.07])));
            points.extend([(*hip, 0.12), (knee, 0.07), (ankle, SOLE - 0.02), (toe, 0.03)]);
            let heel = add(ankle, axes.map(rotate(axis([1., 0., 0.], shin + flat), [0., -0.03, -0.07])));
            points.push((heel, 0.03));
        }
        for (i, arm) in self.arms.iter().enumerate() {
            let Some((arm, shoulder)) = arm else { continue };
            let side = if i == 0 { -1. } else { 1. };
            points.push((bent(*shoulder), 0.10));
            let torso = axis([1., 0., 0.], -shape.bend);
            let [x, y, z] = shape.hand[i];
            let reach = len(arm.upper) + len(arm.lower);
            let hand = scale(rotate(torso, [side * x, y, z]), reach / 0.55);
            let pole = rotate(torso, [side * 0.75, -0.35, -0.6]);
            if let Some((pair, _)) = arm.aim(axes, hand, pole, lean) {
                joints.extend(pair);
            }
        }
        let facing = goal * smooth(u / 0.16) * (1. - smooth((u - 0.74) / 0.22)) + shape.twist;
        let across = rotate(axis(axes.up, travel), axes.right);
        let turn = mul(axis(across, -shape.angle), axis(axes.up, facing));
        let centre = scale(
            points.iter().take(3).chain(points.iter().skip(3).step_by(5).take(2)).fold([0.; 3], |sum, p| add(sum, p.0)),
            1. / 5.,
        );
        let below = points
            .iter()
            .map(|(p, thick)| thick - dot(rotate(turn, sub(*p, centre)), axes.up))
            .fold(f32::NEG_INFINITY, f32::max);
        let middle = scale(add(self.legs[0].1, self.legs[1].1), 0.5);
        let level = sub(middle, scale(axes.up, dot(middle, axes.up)));
        let to = add(level, scale(axes.up, self.ground + below));
        let frame = Frame { angle: shape.angle, joints, turn, from: centre, to };
        (valid(turn) && len(sub(to, centre)) < 2.).then_some(frame)
    }
}

const SAME_FRAME: f32 = 0.06;
const LONG_FRAME: f32 = 0.25;

type Game = (Q, V);

struct Cycle {
    began: f32,
    composed: bool,
    k: f32,
    frame: Frame,
}

#[derive(Clone, Copy)]
struct Slot<T, const N: usize> {
    ours: [u32; N],
    game: T,
    cycle: u32,
}

impl<T: Copy, const N: usize> Slot<T, N> {
    fn to_blend(kept: Option<&Self>, read: T, bits: [u32; N], cycle: u32) -> Option<T> {
        match kept.filter(|slot| slot.ours == bits) {
            Some(slot) if slot.cycle == cycle => None,
            Some(slot) => Some(slot.game),
            None => Some(read),
        }
    }
}

#[derive(Default)]
struct Work {
    cycle: Option<Cycle>,
    joints: HashMap<usize, Slot<Q, 4>>,
    root: Option<Slot<Game, 7>>,
    counts: [u32; 3],
    trace: Vec<(u32, [f32; 3])>,
    head: Option<V>,
    measured: Option<String>,
    corrected: u32,
    off: (f32, f32),
    summary: Option<Summary>,
    seen: Option<f32>,
    whole: f32,
}

const DOUBLED: f32 = 0.9;

impl Work {
    fn begin(&mut self, tumble: &Tumble, t: f32, composing: bool) -> Option<()> {
        let same = |c: &Cycle| {
            let limit = if c.composed { SAME_FRAME } else { LONG_FRAME };
            (0. ..limit).contains(&(t - c.began)) && (composing || !c.composed)
        };
        if !self.cycle.as_ref().is_some_and(same) {
            self.cycle = None;
            let frame = self.frame(tumble, t)?;
            self.cycle = Some(Cycle { began: t, composed: false, k: fade(t) * tumble.left(t), frame });
            self.counts[2] += 1;
        }
        self.counts[usize::from(composing)] += 1;
        self.cycle.as_mut()?.composed |= composing;
        Some(())
    }

    fn frame(&mut self, tumble: &Tumble, t: f32) -> Option<Frame> {
        let t = tumble.let_go_at().map_or(t, |at| t.min(at));
        let travel = f32::from_bits(tumble.travel.load(Ordering::Acquire));
        let goal = tumble.goal + travel - tumble.begun;
        if (0.16..0.74).contains(&(t / SECONDS)) {
            self.whole = TAU * (goal / TAU).round();
        }
        tumble.rig.frame_toward(t, travel, goal - self.whole, tumble.back, tumble.right)
    }
}

fn toward((q, p): Game, (to_q, to_p): Game, k: f32, start: Q) -> Game {
    let near = |v: Q| if (0..4).map(|i| v[i] * start[i]).sum::<f32>() < 0. { v.map(|x| -x) } else { v };
    let (from, to) = (near(q), near(to_q));
    let mix: Q = std::array::from_fn(|i| from[i] * (1. - k) + to[i] * k);
    let size = mix.iter().map(|v| v * v).sum::<f32>().sqrt();
    let q = if size > 0.001 { mix.map(|v| v / size) } else { to };
    (q, add(p, scale(sub(to_p, p), k)))
}

struct Tumble {
    bones: Arc<Bones>,
    skeleton: usize,
    print: u32,
    root: (usize, Game),
    hips: (usize, Game),
    head: usize,
    rig: Rig,
    back: bool,
    right: bool,
    early: bool,
    started: Instant,
    begun: f32,
    goal: f32,
    travel: AtomicU32,
    let_go: AtomicU32,
    work: Mutex<Work>,
}

const HELD: u32 = u32::MAX;

impl Tumble {
    fn let_go_at(&self) -> Option<f32> {
        Some(self.let_go.load(Ordering::Acquire)).filter(|&at| at != HELD).map(f32::from_bits)
    }

    fn left(&self, t: f32) -> f32 {
        self.let_go_at().map_or(1., |at| 1. - smooth((t - at) / LET_GO))
    }

    fn over(&self, t: f32) -> bool {
        t >= SECONDS || self.let_go_at().is_some_and(|at| t >= at + LET_GO)
    }

    fn steer(&self, travel: f32) {
        let before = f32::from_bits(self.travel.load(Ordering::Acquire));
        self.travel.store((before + wrap(travel - before)).to_bits(), Ordering::Release);
    }

    unsafe fn pass(&self, frame: usize, map: usize, composing: bool, t: f32) -> Option<()> {
        let mut work = self.work.lock().unwrap_or_else(|e| e.into_inner());
        let work = &mut *work;
        unsafe {
            let (_, shared, _) = shape(self.skeleton)?;
            if shared != self.bones.driven.len() || !self.bones.known() || rig_print(self.skeleton, shared) != self.print {
                return None;
            }
            work.begin(self, t, composing)?;
            let (cycle, count) = (work.cycle.as_ref()?, work.counts[2]);
            for joint in &cycle.frame.joints {
                if joint.index >= shared || !self.bones.animated(joint.index) {
                    continue;
                }
                let Some(slot) = slots(frame, map, joint.index).0 else { continue };
                let read = slot.read_unaligned();
                let kept = work.joints.get(&joint.index);
                let Some(game) = Slot::to_blend(kept, read, read.map(f32::to_bits), count) else { continue };
                if let Some(q) = joint.blend(game, cycle.k, composing) {
                    slot.write_unaligned(q);
                    work.joints.insert(joint.index, Slot { ours: q.map(f32::to_bits), game, cycle: count });
                }
            }
            let (turn, place) = slots(frame, map, self.root.0);
            let (turn, place) = (turn?, place?);
            let p = place.read_unaligned();
            let read = (turn.read_unaligned(), [p[0], p[1], p[2]]);
            let target = cycle.frame.placed(self.root.1);
            if (1.2..2.0).contains(&cycle.frame.angle) && work.trace.last().is_none_or(|last| last.0 == count) {
                let off = [apart(read.0, self.root.1.0), apart(read.0, target.0), read.1[2] - self.root.1.1[2]];
                work.trace.push((count, off));
            }
            if !self.early {
                return Some(());
            }
            let unset = !valid(read.0) || !read.1.into_iter().all(f32::is_finite);
            let read = if unset { self.root.1 } else { read };
            let Some(game) = Slot::to_blend(work.root.as_ref(), read, bits(read), count) else { return Some(()) };
            let next = toward(game, target, cycle.k, self.root.1.0);
            if valid(next.0) && next.1.into_iter().all(f32::is_finite) && len(next.1) < 1.55 {
                turn.write_unaligned(next.0);
                place.write_unaligned([next.1[0], next.1[1], next.1[2], if p[3].is_finite() { p[3] } else { 0. }]);
                work.root = Some(Slot { ours: bits(next), game, cycle: count });
            }
        }
        Some(())
    }

    fn rigid(&self, composed: &[Bone], t: f32) -> Option<Rigid> {
        let mut work = self.work.lock().unwrap_or_else(|e| e.into_inner());
        let work = &mut *work;
        let cycle = work.cycle.as_ref().filter(|c| c.composed && (0. ..LONG_FRAME).contains(&(t - c.began)))?;
        let hips = composed.get(self.hips.0).map(|bone| (bone.q, pos(bone)))?;
        if !valid(hips.0) || !hips.1.into_iter().all(f32::is_finite) {
            return None;
        }
        let target = cycle.frame.placed(self.hips.1);
        let rigid = Rigid::onto(hips, toward(hips, target, cycle.k, self.hips.1.0));
        if work.measured.is_none() && (1.2..2.6).contains(&cycle.frame.angle) {
            let full = cycle.frame.turn;
            let off = |turns: Q| apart(hips.0, mul(turns, self.hips.1.0));
            work.measured = Some(format!(
                "at {:.2} rad the game's hips are {:.2} off unturned, {:.2} off once, {:.2} off twice, {:.2} m away",
                cycle.frame.angle,
                off([0., 0., 0., 1.]),
                off(full),
                off(mul(full, full)),
                len(sub(hips.1, target.1))
            ));
        }
        let head = composed.get(self.head).map(pos);
        let (turned, moved) = (apart(hips.0, target.0), len(sub(hips.1, target.1)));
        let full = cycle.frame.turn;
        let twice = apart(hips.0, mul(mul(full, full), self.hips.1.0));
        work.off = (work.off.0.max(turned), work.off.1.max(moved));
        let doubled = cycle.k > 0.98 && turned > DOUBLED && twice < turned;
        if self.early && work.corrected == 0 && !doubled {
            work.head = head;
            return None;
        }
        if self.early {
            work.corrected += 1;
        }
        work.head = head.map(|p| rigid.point(p));
        (valid(rigid.turn) && rigid.at.into_iter().all(f32::is_finite)).then_some(rigid)
    }
}

static SKELETON: AtomicUsize = AtomicUsize::new(0);
static NOW: RwLock<Option<Arc<Tumble>>> = RwLock::new(None);

pub(crate) fn gesture() -> bool {
    LOCAL.load(Ordering::Acquire) != 0
}

pub(crate) fn clear() {
    SKELETON.store(0, Ordering::Release);
    if let Ok(mut now) = NOW.write() {
        *now = None;
    }
}

pub(crate) fn steer(travel: f32) {
    if let Ok(now) = NOW.read()
        && let Some(tumble) = now.as_ref()
    {
        tumble.steer(travel);
    }
}

pub(crate) fn let_go() {
    if let Ok(now) = NOW.read()
        && let Some(tumble) = now.as_ref()
        && tumble.let_go.load(Ordering::Acquire) == HELD
    {
        tumble.let_go.store(tumble.started.elapsed().as_secs_f32().to_bits(), Ordering::Release);
    }
}

pub(crate) fn tidy() {
    let over = |tumble: &Arc<Tumble>| tumble.over(tumble.started.elapsed().as_secs_f32());
    if rolling() && NOW.read().is_ok_and(|now| now.as_ref().is_none_or(over)) {
        clear();
    }
}

pub(crate) fn report() -> Option<String> {
    let now = NOW.read().ok()?.clone()?;
    let work = now.work.lock().ok()?;
    let [first, second, frames] = work.counts;
    Some(format!(
        "way {}, passes {first} and {second} in {frames} frames; {}; corrected {} times, off by {:.2?}; root as read, off the start, off ours, higher {:.2?}; {:?}; head seen {:.2?} m off",
        if now.early { 1 } else { 2 },
        work.measured.as_deref().unwrap_or("not measured"),
        work.corrected,
        work.off,
        work.trace.iter().map(|(_, off)| off).collect::<Vec<_>>(),
        work.summary,
        work.seen
    ))
}

pub(crate) fn check(m: &Mod, me: Guid, facing: f32) {
    let Some(now) = NOW.read().ok().and_then(|now| now.clone()) else { return };
    let head = now.work.try_lock().ok().and_then(|work| {
        let turning = work.cycle.as_ref().is_some_and(|c| (1.8..4.2).contains(&c.frame.angle));
        work.head.filter(|_| turning && work.seen.is_none())
    });
    let Some(head) = head else { return };
    let (Some(at), Some(here)) = (world_bone(m, me, now.head), larp_mod_api::game::coords(m, me)) else { return };
    let seen = rotate(axis([0., 0., 1.], -facing), sub(at, [here.x, here.y, here.z]));
    if let Ok(mut work) = now.work.try_lock() {
        work.seen = Some(len(sub(seen, head)));
    }
}

pub(crate) fn rolling() -> bool {
    SKELETON.load(Ordering::Acquire) != 0
}

static EARLY: AtomicBool = AtomicBool::new(true);

pub(crate) fn choose(early: bool) {
    EARLY.store(early, Ordering::Release);
}

fn active(skeleton: usize) -> Option<(Arc<Tumble>, f32)> {
    if skeleton == 0 || SKELETON.load(Ordering::Acquire) != skeleton {
        return None;
    }
    let now = NOW.read().ok()?.clone()?;
    let t = now.started.elapsed().as_secs_f32();
    (now.skeleton == skeleton && !now.over(t)).then_some((now, t))
}

pub(in crate::pose) struct Roll(Arc<Tumble>, f32);

impl Roll {
    pub(in crate::pose) fn rigid(&self, composed: &[Bone]) -> Option<Rigid> {
        self.0.rigid(composed, self.1)
    }

    pub(in crate::pose) fn note(&self, summary: Summary) {
        self.0.work.lock().unwrap_or_else(|e| e.into_inner()).summary = Some(summary);
    }
}

fn bits((q, t): (Q, V)) -> [u32; 7] {
    [q[0], q[1], q[2], q[3], t[0], t[1], t[2]].map(f32::to_bits)
}

fn level(up: V, right: V) -> Option<Axes> {
    let up = unit(up)?;
    let forward = unit(cross(up, right))?;
    let near = |v: V, i: usize| v[i] > 0.9;
    if near(up, 2) && near(forward, 1) {
        return Some(Axes { right: [1., 0., 0.], forward: [0., 1., 0.], up: [0., 0., 1.] });
    }
    Some(Axes { right: cross(forward, up), forward, up })
}

fn level_axes(m: &Mod, me: Guid, bones: &[Bone], known: &Bones, head: usize, spine: usize) -> Option<Axes> {
    let p = |i: usize| pos(&bones[i]);
    let up = unit(sub(p(head), p(spine)))?;
    let reach = |i: usize| len(cross(up, sub(p(i), p(spine))));
    let guide = (0..bones.len())
        .filter(|&i| known.animated(i) && (0.1..1.2).contains(&reach(i)))
        .max_by(|&a, &b| reach(a).total_cmp(&reach(b)))?;
    let basis = |[head, spine, point]: [V; 3]| Axes::from_shoulders(head, spine, [None, Some(point)]);
    let here = basis([p(head), p(spine), p(guide)])?;
    let there = basis([world_bone(m, me, head)?, world_bone(m, me, spine)?, world_bone(m, me, guide)?])?;
    let local = |v: V| here.map([dot(v, there.right), dot(v, there.forward), dot(v, there.up)]);
    let yaw = world::heading(m, me)?.to_radians();
    level(local([0., 0., 1.]), local([yaw.cos(), yaw.sin(), 0.]))
}

type Chains = [Option<[usize; 3]>; 2];
static CHAINS: Mutex<Option<HashMap<(u32, bool), Chains>>> = Mutex::new(None);

fn arm_of([shoulder, elbow, wrist]: [usize; 3], bones: &[Bone], parents: &[Option<usize>]) -> Option<Arm> {
    let p = |i: usize| pos(&bones[i]);
    Some(Arm {
        shoulder: Pivot::new(shoulder, bones, parents)?,
        elbow: Pivot::new(elbow, bones, parents)?,
        wrist,
        upper: sub(p(elbow), p(shoulder)),
        lower: sub(p(wrist), p(elbow)),
    })
}

fn find_arms(
    bones: &[Bone],
    parents: &[Option<usize>],
    known: &Bones,
    axes: &Axes,
    head: usize,
    spine: usize,
) -> Chains {
    let p = |i: usize| pos(&bones[i]);
    let above = |i: usize| std::iter::successors(parents[i], |&j| parents[j]).take(32);
    let joint = |i: usize| above(i).find(|&j| known.animated(j) && len(sub(p(i), p(j))) > 0.15);
    let tips = wrist_candidates(parents, known);
    let mut sides: [Option<(f32, [usize; 3])>; 2] = [None, None];
    for wrist in (0..bones.len()).filter(|&i| tips[i]) {
        let Some(elbow) = joint(wrist) else { continue };
        let Some(shoulder) = joint(elbow) else { continue };
        if !above(shoulder).any(|j| j == spine) || above(head).any(|j| j == shoulder) {
            continue;
        }
        let chain = [shoulder, elbow, wrist];
        let (upper, lower) = (len(sub(p(elbow), p(shoulder))), len(sub(p(wrist), p(elbow))));
        let x = dot(sub(p(shoulder), p(head)), axes.right);
        if !(0.18..0.43).contains(&upper)
            || !(0.16..0.39).contains(&lower)
            || !(0.10..0.55).contains(&len(sub(p(shoulder), p(head))))
            || x.abs() < 0.04
        {
            continue;
        }
        let Some(arm) = arm_of(chain, bones, parents) else { continue };
        let score = (upper - 0.3).abs()
            + (lower - 0.26).abs()
            + if arm.palm(bones, parents, known).is_some() { 0. } else { 0.10 };
        let side = &mut sides[usize::from(x > 0.)];
        if side.as_ref().is_none_or(|(best, _)| score < *best) {
            *side = Some((score, chain));
        }
    }
    sides.map(|side| side.map(|(_, chain)| chain))
}

fn leg_of([hip, knee, ankle]: [usize; 3], bones: &[Bone], parents: &[Option<usize>]) -> Option<Leg> {
    let p = |i: usize| pos(&bones[i]);
    Some(Leg {
        hip: Pivot::new(hip, bones, parents)?,
        knee: Pivot::new(knee, bones, parents)?,
        ankle: Pivot::new(ankle, bones, parents),
        upper: sub(p(knee), p(hip)),
        lower: sub(p(ankle), p(knee)),
    })
}

fn remembered(print: (u32, bool), found: Chains, count: usize) -> Chains {
    let mut kept = CHAINS.lock().unwrap_or_else(|e| e.into_inner());
    let kept = kept.get_or_insert_with(HashMap::new);
    if found.iter().all(Option::is_some) {
        kept.insert(print, found);
        return found;
    }
    let before = kept.get(&print).copied().unwrap_or_default();
    std::array::from_fn(|i| found[i].or(before[i]).filter(|chain| chain.iter().all(|&j| j < count)))
}

fn core_of(parents: &[Option<usize>], ends: [usize; 3]) -> Option<usize> {
    let above = |i: usize| std::iter::successors(Some(i), |&j| parents[j]).take(64).collect::<Vec<_>>();
    let chains = ends.map(above);
    let shared = chains[0].iter().copied().filter(|j| chains[1].contains(j) && chains[2].contains(j)).collect::<Vec<_>>();
    shared.iter().rev().copied().find(|&j| parents[j].is_some()).or_else(|| shared.last().copied())
}

pub(crate) fn start(m: &Mod, me: Guid, travel: f32) -> Result<String, &'static str> {
    if super::super::OFF.load(Ordering::Acquire) || !super::super::HOOKED.load(Ordering::Acquire) {
        return Err("pose driver");
    }
    let head = script::ped::get_ped_bone_index(m, me, 21030)
        .and_then(|i| usize::try_from(i).ok())
        .ok_or("head index")?;
    let (skeleton, print, bones, parents) = pool::with_skeleton(me, |s| {
        unsafe {
            let (buffer, count, n) = shape(s)?;
            if head >= count {
                return None;
            }
            let data = std::slice::from_raw_parts((buffer + 48 * (n + 1)) as *const Bone, count);
            let parents: Vec<_> = (0..count).map(|i| parent(s, count, i)).collect();
            Some((s, rig_print(s, count), data.to_vec(), parents))
        }
    })
    .flatten()
    .ok_or("skeleton")?;
    let known = bones_of(print, bones.len());
    if !known.known() || known.driven.len() != bones.len() {
        return Err("learning rig");
    }
    let p = |i: usize| pos(&bones[i]);
    let above = |i: usize| std::iter::successors(parents[i], |&j| parents[j]).take(32);
    let spine = above(head)
        .filter(|&j| known.animated(j) && parents[j].is_some())
        .filter(|&j| (0.38..0.82).contains(&len(sub(p(head), p(j)))))
        .min_by(|&a, &b| {
            let score = |j| (len(sub(p(head), p(j))) - 0.58).abs();
            score(a).total_cmp(&score(b))
        })
        .ok_or("torso")?;
    let chin = std::iter::once(head)
        .chain(above(head))
        .take_while(|&j| j != spine && len(sub(p(j), p(head))) < 0.16)
        .filter(|&j| known.animated(j))
        .find_map(|j| Pivot::new(j, &bones, &parents));
    let axes = level_axes(m, me, &bones, &known, head, spine).ok_or("body direction")?;
    let found = find_legs(&bones, &parents, &known, &axes, head, spine).map_or([None, None], |legs| {
        legs.map(|leg| leg.ankle.map(|ankle| [leg.hip.index, leg.knee.index, ankle.index]))
    });
    let [Some(left), Some(right)] = remembered((print, true), found, bones.len())
        .map(|chain| chain.and_then(|chain| leg_of(chain, &bones, &parents)))
    else {
        return Err("legs");
    };
    let legs = [left, right];
    let chains = remembered((print, false), find_arms(&bones, &parents, &known, &axes, head, spine), bones.len());
    let arms = chains.map(|chain| chain.and_then(|chain| arm_of(chain, &bones, &parents)));
    let both = arms.iter().flatten().count();
    let index = core_of(&parents, [spine, legs[0].hip.index, legs[1].hip.index]).ok_or("body root")?;
    if known.driven(index) {
        return Err("body root");
    }
    let hips = parents[legs[0].hip.index].ok_or("hips")?;
    let placed = |i: usize| (i, (bones[i].q, p(i)));
    let (hips, root) = (placed(hips), placed(index));
    let early = EARLY.load(Ordering::Acquire) && parents[index].is_none();
    let up = axes.up;
    let spine = Pivot::new(spine, &bones, &parents).ok_or("torso rotation")?;
    let floor = || {
        let here = larp_mod_api::game::coords(m, me)?;
        let floor = crate::race::ground_under(m, [here.x, here.y, here.z])?;
        Some(dot(p(head), axes.up) - (world_bone(m, me, head)?[2] - floor))
    };
    let floor = floor();
    let rig = Rig::new(axes, &bones, head, spine, chin, legs, arms)
        .ok_or("body shape")?
        .stands_on(floor)
        .holding(index, &known, &bones, &parents, head);
    let feet = rig.toes.iter().flatten().count();
    let (held, ground) = (rig.held.len(), rig.ground);
    let back = travel.abs() > BACKWARD;
    let right = travel <= 0.1;
    let joints = rig.frame(SECONDS * 0.4, travel, back, right).ok_or("body shape")?.joints.len();
    let tumble = Tumble {
        bones: known,
        skeleton,
        print,
        root,
        hips,
        head,
        rig,
        back,
        right,
        early,
        started: Instant::now(),
        begun: travel,
        goal: wrap(if back { travel - PI } else { travel }),
        travel: AtomicU32::new(travel.to_bits()),
        let_go: AtomicU32::new(HELD),
        work: Mutex::default(),
    };
    *NOW.write().map_err(|_| "busy")? = Some(Arc::new(tumble));
    SKELETON.store(skeleton, Ordering::Release);
    Ok(format!(
        "body bone {index}, {joints} joints with {held} held, {both} arms, {feet} feet, floor {floor:.2?} used {ground:.2}, up {up:.2?}, travel {:.0}, {}",
        travel.to_degrees(),
        if back { "backward" } else { "forward" }
    ))
}

pub(in crate::pose) unsafe fn apply(skeleton: usize, frame: usize, map: usize, composing: bool) -> Option<Roll> {
    let (now, t) = active(skeleton).filter(|_| frame != 0 && map != 0)?;
    unsafe { now.pass(frame, map, composing, t) };
    Some(Roll(now, t))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pose::whole::{self, fake};

    const ONE: Q = [0., 0., 0., 1.];
    const HEAD: usize = 3;
    const SPINE: usize = 2;

    struct Person {
        bones: Vec<Bone>,
        parents: Vec<Option<usize>>,
        rig: Rig,
    }

    fn person() -> Person {
        made(|_, _| {})
    }

    fn made(change: impl Fn(&mut Vec<Bone>, &[Option<usize>])) -> Person {
        let mut bones = Vec::new();
        let mut parents = Vec::new();
        let mut bone = |at: V, above: Option<usize>| {
            let n = bones.len() as f32;
            let q = if n == 0. { ONE } else { axis(unit([1., n, 2.]).unwrap(), 0.3 * n) };
            bones.push(Bone { q, t: [at[0], at[1], at[2], 0.], s: [1.; 4] });
            parents.push(above);
            bones.len() - 1
        };
        bone([0., 0., 0.], None);
        bone([0., 0., -0.02], Some(0));
        bone([0., 0., 0.06], Some(0));
        bone([0., 0.02, 0.64], Some(2));
        let mut legs = [[0; 3]; 2];
        let mut arms = [[0; 3]; 2];
        for (i, side) in [-1f32, 1.].into_iter().enumerate() {
            let hip = bone([side * 0.10, 0., -0.06], Some(1));
            let knee = bone([side * 0.11, 0.01, -0.49], Some(hip));
            legs[i] = [hip, knee, bone([side * 0.11, -0.02, -0.91], Some(knee))];
            let shoulder = bone([side * 0.19, 0., 0.47], Some(2));
            let elbow = bone([side * 0.22, -0.03, 0.19], Some(shoulder));
            arms[i] = [shoulder, elbow, bone([side * 0.21, 0.07, -0.05], Some(elbow))];
        }
        let sole: V = [0., 0.14, -0.06];
        for (i, [_, _, ankle]) in legs.into_iter().enumerate() {
            let at = [[-0.11, -0.02, -0.91], [0.11, -0.02, -0.91]][i];
            bone(add(at, sole), Some(ankle));
        }
        change(&mut bones, &parents);
        let p = |i: usize| pos(&bones[i]);
        let pivot = |i: usize| Pivot::new(i, &bones, &parents).unwrap();
        let axes = level([0., 0., 1.], [1., 0., 0.]).unwrap();
        let legs = legs.map(|[hip, knee, ankle]| Leg {
            hip: pivot(hip),
            knee: pivot(knee),
            ankle: Some(pivot(ankle)),
            upper: sub(p(knee), p(hip)),
            lower: sub(p(ankle), p(knee)),
        });
        let arms = arms.map(|chain| arm_of(chain, &bones, &parents));
        let known = all_animated(bones.len());
        let rig = Rig::new(axes, &bones, HEAD, pivot(SPINE), Some(pivot(HEAD)), legs, arms)
            .unwrap()
            .holding(0, &known, &bones, &parents, HEAD);
        Person { bones, parents, rig }
    }

    fn all_animated(count: usize) -> Bones {
        let bones = Bones::new(count);
        bones.animated.iter().for_each(|a| a.store(true, Ordering::Relaxed));
        bones.seen.store(crate::pose::STEPS_TO_KNOW, Ordering::Relaxed);
        bones
    }

    fn turn_at(bones: &mut [Bone], parents: &[Option<usize>], joint: usize, turn: Q) {
        let at = pos(&bones[joint]);
        for i in joint..bones.len() {
            if i == joint || std::iter::successors(parents[i], |&j| parents[j]).any(|j| j == joint) {
                let [x, y, z] = add(at, rotate(turn, sub(pos(&bones[i]), at)));
                bones[i].q = mul(turn, bones[i].q);
                bones[i].t = [x, y, z, 0.];
            }
        }
    }

    impl Person {
        fn posed(&self, t: f32, travel: f32) -> Vec<V> {
            let back = travel.abs() > BACKWARD;
            let frame = self.rig.frame(t, travel, back, travel <= 0.1).unwrap();
            let k = fade(t);
            let mut out: Vec<(Q, V)> = Vec::new();
            for (i, bone) in self.bones.iter().enumerate() {
                let Some(above) = self.parents[i] else {
                    out.push((bone.q, pos(bone)));
                    continue;
                };
                let up = &self.bones[above];
                let local = mul(conj(up.q), bone.q);
                let local = frame.joints.iter().find(|j| j.index == i).map_or(local, |j| {
                    j.blend(local, k, true).unwrap()
                });
                let offset = rotate(conj(up.q), sub(pos(bone), pos(up)));
                let (q, at) = out[above];
                out.push((mul(q, local), add(at, rotate(q, offset))));
            }
            let root = (self.bones[0].q, pos(&self.bones[0]));
            let rigid = Rigid::onto(root, toward(root, frame.placed(root), k, root.0));
            out.into_iter().map(|(_, at)| rigid.point(at)).collect()
        }
    }

    const WAYS: [f32; 8] = [0., 45., 90., 110., 135., 180., -90., -135.];

    #[test]
    fn it_starts_and_ends_exactly_as_the_game_has_it() {
        let person = person();
        for way in WAYS {
            for t in [0., SECONDS] {
                for (a, b) in person.posed(t, way.to_radians()).iter().zip(&person.bones) {
                    assert!(len(sub(*a, pos(b))) < 0.001, "{way} {t}");
                }
            }
        }
    }

    #[test]
    fn nothing_goes_under_the_ground_and_something_always_touches_it() {
        let person = person();
        let joints = [(0, 0.10), (3, 0.13), (4, 0.10), (5, 0.06), (6, 0.04), (7, 0.08), (10, 0.10), (11, 0.06), (12, 0.04)];
        for way in WAYS {
            for i in 12..=85 {
                let posed = person.posed(SECONDS * i as f32 / 100., way.to_radians());
                let low = joints.iter().map(|&(j, r)| posed[j][2] - r).fold(f32::INFINITY, f32::min);
                assert!((-0.03..0.16).contains(&(low - person.rig.ground)), "{way} {i}: {}", low - person.rig.ground);
            }
        }
    }

    #[test]
    fn the_body_turns_over_once_toward_the_way_it_travels() {
        let person = person();
        for way in WAYS {
            let way = way.to_radians();
            let toward = [-way.sin(), way.cos(), 0.];
            let (mut over, mut ahead) = (false, f32::NEG_INFINITY);
            for i in 0..=100 {
                let frame = person
                    .rig
                    .frame(SECONDS * i as f32 / 100., way, way.abs() > BACKWARD, way <= 0.1)
                    .unwrap();
                let up = rotate(frame.turn, [0., 0., 1.]);
                if !over {
                    ahead = ahead.max(dot(up, toward));
                }
                over |= up[2] < -0.95;
            }
            assert!(over && ahead > 0.95, "{way}: {ahead}");
        }
    }

    #[test]
    fn no_joint_jumps_between_two_frames() {
        let person = person();
        for way in WAYS {
            let mut before = person.posed(0., way.to_radians());
            for i in 1..=114 {
                let now = person.posed(SECONDS * i as f32 / 114., way.to_radians());
                for (j, (a, b)) in now.iter().zip(&before).enumerate() {
                    assert!(len(sub(*a, *b)) < 0.13, "{way} frame {i} bone {j}: {}", len(sub(*a, *b)));
                }
                before = now;
            }
        }
    }

    #[test]
    fn a_leaning_body_still_rolls_on_level_ground() {
        let axes = level([0.1, -0.2, 0.97], [0.98, 0.1, -0.08]).unwrap();
        assert_eq!((axes.right, axes.up), ([1., 0., 0.], [0., 0., 1.]));
        let other = level([0., 1., 0.02], [0., 0.02, 1.]).unwrap();
        assert!(other.up[1] > 0.99 && other.right[2] > 0.99 && dot(other.up, other.right).abs() < 0.001);
    }

    const LOOSE: usize = 18;
    const SEWN: usize = 19;
    const LEFT_HIP: usize = 4;

    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Title {
        Plain,
        Settles,
        Retouches,
        Copies,
        Leans,
    }

    fn dressed(person: &Person) -> (Vec<Bone>, Vec<Option<usize>>) {
        let (mut bones, mut parents) = (person.bones.clone(), person.parents.clone());
        for above in [None, Some(LEFT_HIP)] {
            bones.push(bones[LEFT_HIP]);
            parents.push(above);
        }
        (bones, parents)
    }

    fn tumble_of(person: Person, game: &fake::Game, travel: f32, early: bool) -> Tumble {
        let shared = person.bones.len();
        Tumble {
            bones: Arc::new(all_animated(shared)),
            skeleton: game.skeleton(),
            print: unsafe { rig_print(game.skeleton(), shared) },
            root: (0, (person.bones[0].q, pos(&person.bones[0]))),
            hips: (1, (person.bones[1].q, pos(&person.bones[1]))),
            head: HEAD,
            back: travel.abs() > BACKWARD,
            right: travel <= 0.1,
            rig: person.rig,
            early,
            started: Instant::now(),
            begun: travel,
            goal: wrap(if travel.abs() > BACKWARD { travel - PI } else { travel }),
            travel: AtomicU32::new(travel.to_bits()),
            let_go: AtomicU32::new(HELD),
            work: Mutex::default(),
        }
    }

    fn root_of(game: &fake::Game) -> Game {
        (game.data[1], [game.data[0][0], game.data[0][1], game.data[0][2]])
    }

    fn set_root(game: &mut fake::Game, (q, [x, y, z]): Game) {
        (game.data[0], game.data[1]) = ([x, y, z, 0.], q);
    }

    fn step(game: &mut fake::Game, kind: Title, pass: usize) {
        match (kind, pass) {
            (Title::Settles, 0) => {
                let (q, p) = root_of(game);
                set_root(game, (mul(axis([1., 0., 0.], 0.15), q), add(p, [0., 0., 0.25])));
                let hip = 2 * LEFT_HIP + 1;
                game.data[hip] = mul(axis([0., 1., 0.], 0.2), game.data[hip]);
            }
            (Title::Retouches, _) => game.data[1] = game.data[1].map(|v| v * (1. + 1e-6 * (pass + 1) as f32)),
            (Title::Copies, 0) => {
                let (turn, at) = root_of(game);
                for i in [1, 2] {
                    let [x, y, z, w] = game.data[2 * i];
                    let [x, y, z] = Rigid { turn, at }.point([x, y, z]);
                    game.data[2 * i] = [x, y, z, w];
                    game.data[2 * i + 1] = mul(turn, game.data[2 * i + 1]);
                }
            }
            (Title::Leans, 0) => {
                let (q, p) = root_of(game);
                set_root(game, (mul(axis([1., 0., 0.], 0.2), q), add(p, [0.1, 0.1, 0.2])));
                game.data[3] = mul(axis([0., 0., 1.], 0.4), game.data[3]);
            }
            _ => {}
        }
    }

    #[derive(Debug, Default)]
    struct Seen {
        turned: f32,
        moved: f32,
        clothes: f32,
        over: f32,
        jump: f32,
        corrected: u32,
        missed: u32,
        left: f32,
    }

    fn played(kind: Title, travel: f32, early: bool, refreshed: bool) -> Seen {
        let mut person = person();
        if matches!(kind, Title::Copies | Title::Leans) {
            person.rig.held.clear();
        }
        let (bones, parents) = dressed(&person);
        let mut game = fake::Game::new(&bones, &parents, person.bones.len());
        let tumble = tumble_of(person, &game, travel, early);
        let mut seen = Seen::default();
        let mut before: Option<Q> = None;
        for i in 0..=60 {
            let t = 0.004 + 0.0165 * i as f32;
            if t >= SECONDS {
                break;
            }
            if refreshed || i == 0 || kind == Title::Copies {
                game.animate(&bones);
            }
            let mut dressed = Vec::new();
            for pass in 0..6 {
                unsafe { tumble.pass(game.frame(), game.map(), false, t + 0.001 * pass as f32) };
                step(&mut game, kind, pass);
                dressed = game.model();
            }
            unsafe {
                tumble.pass(game.frame(), game.map(), true, t + 0.010);
                whole::before(game.skeleton());
                game.compose();
                whole::after(game.skeleton(), |composed| tumble.rigid(composed, t + 0.010));
            }
            let hips = &game.composed()[1];
            let corrected = tumble.work.lock().unwrap().corrected;
            seen.missed += u32::from(seen.corrected > 0 && corrected == seen.corrected);
            if fade(t) > 0.98 {
                let frame = tumble.rig.frame(t, travel, tumble.back, tumble.right).unwrap();
                let target = frame.placed((bones[1].q, pos(&bones[1])));
                seen.turned = seen.turned.max(apart(hips.q, target.0));
                seen.moved = seen.moved.max(len(sub(pos(hips), target.1)));
                if corrected > 0 {
                    seen.left = seen.left.max(apart(hips.q, target.0)).max(len(sub(pos(hips), target.1)));
                }
                seen.over = seen.over.max(-rotate(mul(hips.q, conj(bones[1].q)), [0., 0., 1.])[2]);
                let (worn, skin) = (dressed[LEFT_HIP], &game.composed()[LEFT_HIP]);
                let apart_by = len(sub([worn.1[0], worn.1[1], worn.1[2]], pos(skin)));
                seen.clothes = seen.clothes.max(apart(worn.0, skin.q)).max(apart_by);
            }
            seen.jump = seen.jump.max(before.map_or(0., |was| apart(was, hips.q)));
            before = Some(hips.q);
            seen.corrected = corrected;
        }
        unsafe { whole::after(game.skeleton(), |_| None) };
        seen
    }

    #[test]
    fn the_body_and_its_clothes_turn_once_however_the_game_treats_the_root() {
        for travel in [0., 1.2, -1.6, PI] {
            for kind in [Title::Plain, Title::Settles, Title::Retouches] {
                for refreshed in [true, false] {
                    let seen = played(kind, travel, true, refreshed);
                    let said = format!("{kind:?} {travel} {refreshed}: {seen:?}");
                    assert!(seen.turned < 0.01 && seen.moved < 0.01, "{said}");
                    assert!(seen.clothes < 0.01, "{said}");
                    assert!(seen.over > 0.9 && seen.jump < 0.5, "{said}");
                    assert_eq!(seen.corrected, 0, "{said}");
                }
            }
        }
    }

    #[test]
    fn the_body_is_put_right_even_where_bones_copy_the_root() {
        let seen = played(Title::Copies, 0.4, true, true);
        assert!(seen.turned < DOUBLED + 0.01 && seen.over > 0.9, "{seen:?}");
        assert!(seen.corrected > 20 && seen.missed == 0 && seen.left < 0.01, "{seen:?}");
    }

    #[test]
    fn a_body_that_leans_is_left_in_step_with_its_clothes() {
        for travel in [0., 1.2, -1.6, PI] {
            let seen = played(Title::Leans, travel, true, true);
            assert!(seen.corrected == 0 && seen.clothes < 0.01 && seen.over > 0.8, "{travel}: {seen:?}");
        }
    }

    #[test]
    fn turning_only_the_finished_body_leaves_the_clothes_behind() {
        for kind in [Title::Plain, Title::Settles] {
            let seen = played(kind, 0., false, true);
            assert!(seen.turned < 0.01 && seen.moved < 0.01, "{kind:?}: {seen:?}");
            assert!(seen.clothes > 2., "{kind:?}: {seen:?}");
        }
    }

    #[test]
    fn turning_what_is_read_turns_the_body_twice() {
        let person = person();
        let (bones, parents) = dressed(&person);
        let mut game = fake::Game::new(&bones, &parents, person.bones.len());
        let turn = axis([1., 0., 0.], -1.2);
        let mut ours = None;
        for pass in 0..6 {
            let (q, p) = root_of(&game);
            if ours != Some(bits((q, p))) {
                let next = (mul(turn, q), rotate(turn, p));
                set_root(&mut game, next);
                ours = Some(bits(next));
            }
            step(&mut game, Title::Settles, pass);
        }
        let off = |times: f32| apart(game.data[1], mul(axis([1., 0., 0.], -1.2 * times), bones[0].q));
        assert!(off(2.) < 0.2 && off(1.) > 1., "once {} twice {}", off(1.), off(2.));
    }

    const RIGHT_LEG: [usize; 4] = [10, 11, 12, 17];
    const LEFT_LEG: [usize; 4] = [4, 5, 6, 16];

    fn lowest(game: &fake::Game) -> f32 {
        let low = |i: usize, thick: f32| pos(&game.composed()[i])[2] - thick;
        LEFT_LEG
            .iter()
            .chain(&RIGHT_LEG)
            .zip([0.12, 0.07, 0.08, 0.03].into_iter().cycle())
            .map(|(&i, thick)| low(i, thick))
            .chain([low(HEAD, 0.15), low(7, 0.10), low(13, 0.10)])
            .fold(f32::INFINITY, f32::min)
    }

    fn rolled(person: Person, live: &[Bone], floor: Option<f32>, mut see: impl FnMut(f32, &fake::Game)) {
        let (_, parents) = dressed(&person);
        let shared = person.bones.len();
        let person = Person { rig: person.rig.stands_on(floor), ..person };
        let mut live = live.to_vec();
        live.extend([live[LEFT_HIP], live[LEFT_HIP]]);
        let mut game = fake::Game::new(&live, &parents, shared);
        let tumble = tumble_of(person, &game, 0., false);
        for i in 1..33 {
            let t = 0.03 * i as f32;
            game.animate(&live);
            for pass in 0..6 {
                unsafe { tumble.pass(game.frame(), game.map(), pass == 5, t) };
            }
            unsafe {
                whole::before(game.skeleton());
                game.compose();
                whole::after(game.skeleton(), |composed| tumble.rigid(composed, t));
            }
            see(t, &game);
        }
        unsafe { whole::after(game.skeleton(), |_| None) };
    }

    #[test]
    fn a_body_that_stops_aiming_meanwhile_keeps_its_shape() {
        let person = person();
        let (mut live, parents, ground) = (person.bones.clone(), person.parents.clone(), person.rig.ground);
        turn_at(&mut live, &parents, 1, axis([0., 0., 1.], 0.7));
        turn_at(&mut live, &parents, 2, axis([0., 0., 1.], -0.6));
        rolled(person, &live, None, |t, game| {
            if (0.12..0.84).contains(&t) {
                let off = lowest(game) - ground;
                assert!((-0.02..0.05).contains(&off), "{t}: {off}");
            }
        });
    }

    #[test]
    fn a_roll_begun_in_mid_stride_looks_like_one_begun_standing() {
        let stride = |bones: &mut Vec<Bone>, parents: &[Option<usize>]| {
            let right = [1., 0., 0.];
            turn_at(bones, parents, LEFT_LEG[0], axis(right, 0.7));
            turn_at(bones, parents, RIGHT_LEG[0], axis(right, -0.4));
            turn_at(bones, parents, RIGHT_LEG[1], axis(right, -1.1));
            turn_at(bones, parents, RIGHT_LEG[2], axis(right, -0.8));
        };
        let standing = person();
        let ground = standing.rig.ground;
        let (mut still, mut running) = (Vec::new(), Vec::new());
        let live = standing.bones.clone();
        rolled(standing, &live, None, |t, game| still.push((t, game.composed()[..18].to_vec())));
        let runner = made(stride);
        assert!(runner.rig.ground > ground + 0.05, "no foot is flat on the floor");
        let live = runner.bones.clone();
        rolled(runner, &live, Some(ground), |t, game| running.push((t, game.composed()[..18].to_vec())));
        for ((t, a), (_, b)) in still.iter().zip(&running) {
            if (0.12..0.84).contains(t) {
                for i in 0..18 {
                    assert!(len(sub(pos(&a[i]), pos(&b[i]))) < 0.02, "{t} bone {i}");
                }
            }
        }
    }

    #[test]
    fn a_roll_begun_leaning_forward_is_tucked_like_one_begun_upright() {
        let heads = |person: Person| {
            let (live, mut heads) = (person.bones.clone(), Vec::new());
            rolled(person, &live, None, |t, game| heads.push((t, pos(&game.composed()[HEAD]))));
            heads
        };
        let leaning = made(|bones, parents| turn_at(bones, parents, SPINE, axis([1., 0., 0.], -0.5)));
        assert!((0.4..0.55).contains(&leaning.rig.tilt), "{}", leaning.rig.tilt);
        assert_eq!(person().rig.tilt, 0.);
        for ((t, a), (_, b)) in heads(person()).iter().zip(heads(leaning)) {
            if (0.12..0.84).contains(t) {
                assert!(len(sub(*a, b)) < 0.06, "{t}: {}", len(sub(*a, b)));
            }
        }
    }

    #[test]
    fn the_legs_are_found_in_any_pose_and_end_at_the_ankle() {
        let right = [1., 0., 0.];
        for (thigh, shin) in [(0., 0.), (0., -1.22), (-0.3, -1.1), (1.31, -1.31), (1.31, -2.4), (-0.6, -0.8)] {
            let bent = made(|bones, parents| {
                for leg in [LEFT_LEG, RIGHT_LEG] {
                    turn_at(bones, parents, leg[0], axis(right, thigh));
                    turn_at(bones, parents, leg[1], axis(right, shin));
                }
            });
            let known = all_animated(bent.bones.len());
            let legs = find_legs(&bent.bones, &bent.parents, &known, &bent.rig.axes, HEAD, SPINE)
                .unwrap_or_else(|| panic!("no legs at {thigh} {shin}"));
            let found = legs.map(|leg| [leg.hip.index, leg.knee.index, leg.ankle.unwrap().index]);
            assert_eq!(found, [[4, 5, 6], [10, 11, 12]], "{thigh} {shin}");
        }
    }

    #[test]
    fn the_floor_is_believed_only_where_a_floor_can_be() {
        let ground = person().rig.ground;
        for floor in [ground - 0.2, ground + 0.17] {
            assert_eq!(person().rig.stands_on(Some(floor)).ground, floor);
        }
        for wrong in [None, Some(ground - 2.), Some(ground + 0.5), Some(f32::NAN)] {
            assert_eq!(person().rig.stands_on(wrong).ground, ground);
        }
    }

    fn let_go_at(since: f32, travel: f32, early: bool, rate: f32) -> f32 {
        let person = person();
        let (bones, parents) = dressed(&person);
        let mut game = fake::Game::new(&bones, &parents, person.bones.len());
        let tumble = tumble_of(person, &game, travel, early);
        let (mut before, mut worst): (Option<Q>, f32) = (None, 0.);
        for i in 0.. {
            let t = since - 0.04 + i as f32 / rate;
            if t >= since && tumble.let_go_at().is_none() {
                tumble.let_go.store(since.to_bits(), Ordering::Release);
            }
            if tumble.over(t) {
                break;
            }
            let mut live = bones.clone();
            turn_at(&mut live, &parents, 0, axis([1., 0., 0.], 0.15 * (i as f32).sin()));
            game.animate(&live);
            for pass in 0..6 {
                unsafe { tumble.pass(game.frame(), game.map(), pass == 5, t) };
            }
            unsafe {
                whole::before(game.skeleton());
                game.compose();
                whole::after(game.skeleton(), |composed| tumble.rigid(composed, t));
            }
            let now = game.composed()[1].q;
            worst = worst.max(before.map_or(0., |was| apart(was, now)));
            before = Some(now);
        }
        assert!(apart(before.unwrap(), bones[1].q) < 1.2, "back toward what the game has");
        unsafe { whole::after(game.skeleton(), |_| None) };
        worst
    }

    #[test]
    fn a_roll_that_is_let_go_stands_up_smoothly() {
        for travel in [0.5, PI] {
            for early in [true, false] {
                for i in 0..28 {
                    let since = 0.20 + 0.01 * i as f32;
                    let worst = let_go_at(since, travel, early, 200.);
                    assert!(worst < 0.6, "{travel} {early} {since}: {worst}");
                    let worst = let_go_at(since, travel, early, 30.);
                    assert!(worst < 1.9, "{travel} {early} {since} at 30: {worst}");
                }
            }
        }
    }

    #[test]
    fn a_roll_straight_back_never_whirls_round_while_standing_up() {
        for side in [1., -1.] {
            let person = person();
            let (bones, parents) = dressed(&person);
            let game = fake::Game::new(&bones, &parents, person.bones.len());
            let tumble = tumble_of(person, &game, -2.1 * side, true);
            let (mut work, mut way) = (Work::default(), 2.7f32);
            let mut before: Option<Q> = None;
            tumble.steer(-3.1 * side);
            for i in 0..=60 {
                let t = i as f32 / 60.;
                if i > 0 {
                    tumble.steer(way * side);
                    way = (way - 0.2).max(0.);
                }
                let turn = work.frame(&tumble, t).unwrap().turn;
                assert!(t < 0.7 || before.is_none_or(|was| apart(was, turn) < 0.3), "{side} {t}");
                before = Some(turn);
            }
            assert!(apart(before.unwrap(), ONE) < 0.05, "{side}: ends as it began");
        }
    }

    #[test]
    fn a_stutter_never_parts_the_body_from_its_clothes() {
        for (slow, wait) in [(3, 0.09), (5, 0.12), (5, 0.2)] {
            let person = person();
            let (bones, parents) = dressed(&person);
            let mut game = fake::Game::new(&bones, &parents, person.bones.len());
            let tumble = tumble_of(person, &game, 0., true);
            let mut t = 0.20;
            for frame in 0..8 {
                game.animate(&bones);
                let mut worn = Vec::new();
                for pass in 0..6 {
                    unsafe { tumble.pass(game.frame(), game.map(), false, t) };
                    t += if frame == 4 && pass == slow { wait } else { 0.002 };
                    worn.push(game.model()[LEFT_HIP]);
                }
                unsafe {
                    tumble.pass(game.frame(), game.map(), true, t);
                    whole::before(game.skeleton());
                    game.compose();
                    whole::after(game.skeleton(), |composed| tumble.rigid(composed, t));
                }
                let skin = game.composed()[LEFT_HIP].q;
                assert!(worn.iter().all(|w| apart(w.0, skin) < 0.01), "{slow} {wait} {frame}");
                t += 0.016;
            }
            assert_eq!(tumble.work.lock().unwrap().counts[2], 8);
            unsafe { whole::after(game.skeleton(), |_| None) };
        }
    }

    #[test]
    fn a_fast_camera_never_turns_the_body_the_other_way_round() {
        let person = person();
        let (bones, parents) = dressed(&person);
        let game = fake::Game::new(&bones, &parents, person.bones.len());
        let tumble = tumble_of(person, &game, 1.6, false);
        let (mut work, mut before) = (Work::default(), None);
        for i in 0..120 {
            let t = 0.70 + 0.0025 * i as f32;
            tumble.steer(wrap(1.6 + 0.018 * i as f32));
            let frame = work.frame(&tumble, t).unwrap();
            assert!(before.is_none_or(|was| apart(was, frame.turn) < 0.2), "{t}");
            before = Some(frame.turn);
        }
    }

    #[test]
    fn six_passes_fade_a_joint_no_faster_than_one() {
        let person = person();
        let (bones, parents) = dressed(&person);
        let mut game = fake::Game::new(&bones, &parents, person.bones.len());
        let tumble = tumble_of(person, &game, 0., false);
        let t = 0.04;
        let frame = tumble.rig.frame(t, 0., false, true).unwrap();
        let game_has: Vec<Q> = frame.joints.iter().map(|j| game.data[2 * j.index + 1]).collect();
        for pass in 0..6 {
            unsafe { tumble.pass(game.frame(), game.map(), pass == 5, t) };
        }
        for (joint, was) in frame.joints.iter().zip(game_has) {
            let wanted = joint.blend(was, fade(t), true).unwrap();
            assert!(apart(game.data[2 * joint.index + 1], wanted) < 0.002);
        }
        game.compose();
        assert!(fade(t) > 0.2 && fade(t) < 0.5);
    }

    #[test]
    fn arms_found_once_are_used_again() {
        let both: Chains = [Some([1, 2, 3]), Some([4, 5, 6])];
        assert_eq!(remembered((0xdead_0001, false), [None, None], 9), [None, None]);
        assert_eq!(remembered((0xdead_0001, false), both, 9), both);
        assert_eq!(remembered((0xdead_0001, false), [None, Some([7, 8, 8])], 9), [both[0], Some([7, 8, 8])]);
        assert_eq!(remembered((0xdead_0001, false), [None, None], 5), [both[0], None]);
    }

    #[test]
    fn the_curve_passes_every_key_without_overshooting() {
        for keys in [&FORWARD, &BACK] {
            for (at, values) in keys {
                for (a, b) in curve(keys, *at).iter().zip(values) {
                    assert!((a - b).abs() < 0.0001);
                }
            }
            let mut before = 0.;
            for i in 0..=200 {
                let angle = curve(keys, i as f32 / 200.)[0];
                assert!(angle >= before - 0.0001 && angle <= TAU + 0.0001);
                before = angle;
            }
        }
    }

    #[test]
    fn writes_the_frames_for_a_picture() {
        let Some(file) = std::env::var_os("SIXM_ROLL_FRAMES") else { return };
        let person = person();
        let mut text = format!("ground {}\n", person.rig.ground);
        for (i, above) in person.parents.iter().enumerate() {
            text += &format!("bone {i} {}\n", above.map_or(-1, |a| a as i32));
        }
        for way in WAYS {
            for i in 0..=12 {
                let posed = person.posed(SECONDS * i as f32 / 12., way.to_radians());
                text += &format!("frame {way} {i}");
                for p in posed {
                    text += &format!(" {:.4} {:.4} {:.4}", p[0], p[1], p[2]);
                }
                text += "\n";
            }
        }
        std::fs::write(file, text).unwrap();
    }
}
