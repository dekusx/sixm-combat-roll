use super::{Bone, conj, mul, parent, shape, turn};
use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

type Q = [f32; 4];
type V = [f32; 3];

#[derive(Clone, Copy, Debug)]
pub(crate) struct Rigid {
    pub turn: Q,
    pub at: V,
}

impl Rigid {
    pub(crate) fn point(&self, p: V) -> V {
        let [x, y, z, _] = turn(self.turn, [p[0], p[1], p[2], 0.]);
        [x + self.at[0], y + self.at[1], z + self.at[2]]
    }

    pub(crate) fn onto(from: (Q, V), to: (Q, V)) -> Rigid {
        let around = Rigid { turn: mul(to.0, conj(from.0)), at: [0.; 3] };
        let moved = around.point(from.1);
        Rigid { at: std::array::from_fn(|k| to.1[k] - moved[k]), ..around }
    }

    fn bone(&self, bone: &Bone) -> Bone {
        let [x, y, z] = self.point([bone.t[0], bone.t[1], bone.t[2]]);
        Bone { q: mul(self.turn, bone.q), t: [x, y, z, bone.t[3]], s: bone.s }
    }
}

pub(crate) fn apart(a: Q, b: Q) -> f32 {
    let norm = |q: Q| q.iter().map(|v| v * v).sum::<f32>().sqrt();
    let d = a.iter().zip(b).map(|(a, b)| a * b).sum::<f32>().abs() / (norm(a) * norm(b)).max(0.0001);
    2. * d.clamp(0., 1.).acos()
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Summary {
    pub bones: usize,
    pub worn: usize,
    pub loose: usize,
    pub still: usize,
    pub unread: usize,
}

struct Pair {
    game: Bone,
    ours: Bone,
    local: Option<(Bone, Bone)>,
}

struct Kept {
    buffer: usize,
    at: Instant,
    pairs: Vec<Pair>,
}

const LASTS: Duration = Duration::from_millis(500);
const MOST: usize = 8;

impl Kept {
    fn holds(&self, buffer: usize, n: usize) -> bool {
        self.buffer == buffer && self.pairs.len() == n
    }
}

static KEPT: Mutex<Option<HashMap<usize, Arc<Kept>>>> = Mutex::new(None);
static TURNED: [AtomicUsize; MOST] = [const { AtomicUsize::new(0) }; MOST];

fn all() -> MutexGuard<'static, Option<HashMap<usize, Arc<Kept>>>> {
    KEPT.lock().unwrap_or_else(|e| e.into_inner())
}

fn kept_of(skeleton: usize) -> Option<Arc<Kept>> {
    if skeleton == 0 || !TURNED.iter().any(|kept| kept.load(Ordering::Acquire) == skeleton) {
        return None;
    }
    all().as_ref()?.get(&skeleton).cloned()
}

fn keep(skeleton: usize, new: Option<Kept>) {
    let new = new.map(Arc::new);
    let mut guard = all();
    let all = guard.get_or_insert_with(HashMap::new);
    let old = match new {
        Some(new) => all.insert(skeleton, new),
        None => all.remove(&skeleton),
    };
    let oldest = (all.len() > MOST)
        .then(|| all.iter().min_by_key(|(_, kept)| kept.at).map(|(&skeleton, _)| skeleton))
        .flatten()
        .and_then(|skeleton| all.remove(&skeleton));
    let mut keys = all.keys().copied();
    for slot in &TURNED {
        slot.store(keys.next().unwrap_or(0), Ordering::Release);
    }
    drop(guard);
    drop((old, oldest));
}

fn bits(bone: &Bone) -> [u32; 7] {
    [bone.q[0], bone.q[1], bone.q[2], bone.q[3], bone.t[0], bone.t[1], bone.t[2]].map(f32::to_bits)
}

fn usable(bone: &Bone) -> bool {
    let norm = bone.q.iter().map(|v| v * v).sum::<f32>();
    (0.25..4.0).contains(&norm) && bone.t[..3].iter().all(|v| v.is_finite())
}

pub(crate) fn clear() {
    let old = all().take();
    drop(old);
    TURNED.iter().for_each(|slot| slot.store(0, Ordering::Release));
}

pub(in crate::pose) unsafe fn before(skeleton: usize) {
    let Some(kept) = kept_of(skeleton) else { return };
    unsafe {
        let Some((buffer, _, n)) = shape(skeleton) else { return };
        if kept.holds(buffer, n) {
            put_back(&kept);
        } else {
            keep(skeleton, None);
        }
    }
}

unsafe fn put_back(kept: &Kept) {
    let local = kept.buffer as *mut Bone;
    unsafe {
        let composed = local.add(kept.pairs.len() + 1);
        for (i, pair) in kept.pairs.iter().enumerate() {
            if bits(&composed.add(i).read()) == bits(&pair.ours) {
                composed.add(i).write(pair.game);
            }
            if let Some((game, ours)) = &pair.local
                && bits(&local.add(i).read()) == bits(ours)
            {
                local.add(i).write(*game);
            }
        }
    }
}

pub(in crate::pose) unsafe fn after(
    skeleton: usize,
    wanted: impl FnOnce(&[Bone]) -> Option<Rigid>,
) -> Option<Summary> {
    let (buffer, shared, n) = unsafe { shape(skeleton) }?;
    let composed = unsafe { (buffer as *const Bone).add(n + 1) };
    let rigid = (n > 0).then(|| wanted(unsafe { std::slice::from_raw_parts(composed, n) })).flatten();
    let was = kept_of(skeleton);
    let Some(rigid) = rigid else {
        if was.is_some() {
            keep(skeleton, None);
        }
        return None;
    };
    let was = was.filter(|kept| kept.holds(buffer, n));
    let (pairs, summary) = unsafe { turn_all(skeleton, (buffer, shared, n), was.as_deref(), rigid) };
    keep(skeleton, Some(Kept { buffer, at: Instant::now(), pairs }));
    Some(summary)
}

unsafe fn turn_all(
    skeleton: usize,
    (buffer, shared, n): (usize, usize, usize),
    was: Option<&Kept>,
    rigid: Rigid,
) -> (Vec<Pair>, Summary) {
    let local = buffer as *mut Bone;
    let mut summary = Summary { bones: n, worn: n - shared, ..Summary::default() };
    let mut pairs = Vec::with_capacity(n);
    unsafe {
        let composed = local.add(n + 1);
        for i in 0..n {
            let game = composed.add(i).read();
            let loose = parent(skeleton, shared, i).is_none();
            summary.loose += usize::from(loose && i >= shared);
            let left = was.is_some_and(|was| {
                let pair = &was.pairs[i];
                bits(&pair.game) != bits(&pair.ours) && bits(&pair.game) == bits(&game)
            });
            summary.still += usize::from(left);
            if !usable(&game) {
                summary.unread += 1;
                pairs.push(Pair { game, ours: game, local: None });
                continue;
            }
            let ours = rigid.bone(&game);
            composed.add(i).write(ours);
            let under = local.add(i).read();
            let local = (loose && usable(&under)).then(|| {
                let turned = Bone { q: ours.q, t: ours.t, s: under.s };
                local.add(i).write(turned);
                (under, turned)
            });
            pairs.push(Pair { game, ours, local });
        }
    }
    (pairs, summary)
}

pub(in crate::pose) unsafe fn steady(skeleton: usize, buffer: usize, n: usize) -> Option<Vec<Bone>> {
    let kept = kept_of(skeleton).filter(|kept| kept.holds(buffer, n) && kept.at.elapsed() < LASTS)?;
    Some(kept.pairs.iter().map(|pair| pair.ours).collect())
}

#[cfg(test)]
pub(in crate::pose) mod fake {
    use super::super::{Bone, conj, mul, turn};

    pub(in crate::pose) struct Game {
        words: Box<[u64; 64]>,
        _holder: Box<[u64; 9]>,
        _shared: Vec<i16>,
        _worn: Vec<i16>,
        pub parents: Vec<Option<usize>>,
        pub buffer: Vec<Bone>,
        pub data: Vec<[f32; 4]>,
        pub map: Vec<u16>,
        pub skips: Vec<usize>,
    }

    const EMPTY: Bone = Bone { q: [0., 0., 0., 1.], t: [0.; 4], s: [1.; 4] };

    impl Game {
        pub(in crate::pose) fn new(bones: &[Bone], parents: &[Option<usize>], shared: usize) -> Game {
            let n = bones.len();
            let table = |range: std::ops::Range<usize>| {
                range.map(|i| parents[i].map_or(-1, |p| p as i16)).collect::<Vec<i16>>()
            };
            let (first, worn) = (table(0..shared), table(shared..n));
            let mut holder = Box::new([0u64; 9]);
            holder[8] = first.as_ptr() as u64;
            let mut buffer = vec![EMPTY; 2 * n + 1];
            let mut words = Box::new([0u64; 64]);
            words[0] = buffer.as_mut_ptr() as u64;
            words[0x18 / 8] = holder.as_ptr() as u64;
            words[0x198 / 8] = worn.as_ptr() as u64;
            words[0x1D0 / 8] = shared as u64;
            words[0x1D8 / 8] = n as u64;
            let mut map = vec![0u16; 6 * n];
            for i in 0..n {
                map[6 * i] = (8 * i) as u16;
                map[6 * i + 1] = (8 * i + 4) as u16;
            }
            let mut game = Game {
                words,
                _holder: holder,
                _shared: first,
                _worn: worn,
                parents: parents.to_vec(),
                buffer,
                data: vec![[0.; 4]; 2 * n],
                map,
                skips: Vec::new(),
            };
            game.animate(bones);
            game.compose();
            game
        }

        pub(in crate::pose) fn skeleton(&self) -> usize {
            self.words.as_ptr() as usize
        }

        pub(in crate::pose) fn frame(&self) -> usize {
            self.data.as_ptr() as usize
        }

        pub(in crate::pose) fn map(&self) -> usize {
            self.map.as_ptr() as usize
        }

        pub(in crate::pose) fn count(&self) -> usize {
            self.parents.len()
        }

        pub(in crate::pose) fn animate(&mut self, bones: &[Bone]) {
            for (i, bone) in bones.iter().enumerate() {
                let (q, t) = match self.parents[i] {
                    Some(p) => {
                        let back = conj(bones[p].q);
                        let d: [f32; 4] = std::array::from_fn(|k| if k < 3 { bone.t[k] - bones[p].t[k] } else { 0. });
                        (mul(back, bone.q), turn(back, d))
                    }
                    None => (bone.q, bone.t),
                };
                self.data[2 * i] = t;
                self.data[2 * i + 1] = q;
            }
        }

        pub(in crate::pose) fn model(&self) -> Vec<([f32; 4], [f32; 4])> {
            let mut out: Vec<([f32; 4], [f32; 4])> = Vec::new();
            for i in 0..self.count() {
                let (t, q) = (self.data[2 * i], self.data[2 * i + 1]);
                out.push(match self.parents[i] {
                    Some(p) => {
                        let (above, at) = out[p];
                        let d = turn(above, t);
                        (mul(above, q), [at[0] + d[0], at[1] + d[1], at[2] + d[2], 0.])
                    }
                    None => (q, t),
                });
            }
            out
        }

        pub(in crate::pose) fn compose(&mut self) {
            let n = self.count();
            for i in 0..n {
                if self.skips.contains(&i) {
                    continue;
                }
                let (t, q) = (self.data[2 * i], self.data[2 * i + 1]);
                self.buffer[i] = Bone { q, t, s: [1.; 4] };
                let up = self.parents[i].map(|p| self.buffer[n + 1 + p]);
                self.buffer[n + 1 + i] = match up {
                    Some(up) => {
                        let d = turn(up.q, t);
                        let t = [up.t[0] + d[0], up.t[1] + d[1], up.t[2] + d[2], 0.];
                        Bone { q: mul(up.q, q), t, s: [1.; 4] }
                    }
                    None => Bone { q, t, s: [1.; 4] },
                };
            }
        }

        pub(in crate::pose) fn composed(&self) -> &[Bone] {
            &self.buffer[self.count() + 1..]
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    static TURN: Mutex<()> = Mutex::new(());

    fn around(a: f32) -> Q {
        [(a / 2.).sin(), 0., 0., (a / 2.).cos()]
    }

    fn body() -> (Vec<Bone>, Vec<Option<usize>>) {
        let bone = |a: f32, t: V| Bone { q: around(a), t: [t[0], t[1], t[2], 0.], s: [1.; 4] };
        let bones = vec![
            bone(0.1, [0., 0., 0.]),
            bone(0.2, [0., 0., 0.5]),
            bone(0.3, [0.1, 0., 0.9]),
            bone(0.2, [0., 0., 0.52]),
            bone(0.4, [0.1, 0., 0.95]),
        ];
        (bones, vec![None, Some(0), Some(1), None, Some(3)])
    }

    fn near(a: &Bone, b: &Bone) -> bool {
        apart(a.q, b.q) < 0.002 && (0..3).all(|k| (a.t[k] - b.t[k]).abs() < 0.0005)
    }

    #[test]
    fn everything_worn_turns_with_the_body_and_never_adds_up() {
        let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
        let (bones, parents) = body();
        let mut game = fake::Game::new(&bones, &parents, 3);
        for angle in [0.3f32, 1.1, 2.0, 3.0] {
            let rigid = Rigid { turn: around(angle), at: [0., 0.2, -0.4] };
            for _ in 0..3 {
                let summary = unsafe {
                    before(game.skeleton());
                    game.compose();
                    after(game.skeleton(), |_| Some(rigid)).unwrap()
                };
                assert_eq!((summary.bones, summary.worn, summary.loose, summary.unread), (5, 2, 1, 0));
                for (now, was) in game.composed().iter().zip(&bones) {
                    assert!(near(now, &rigid.bone(was)), "{angle}: {:?}", now.q);
                }
                assert!(near(&game.buffer[3], &rigid.bone(&bones[3])), "a worn bone with no parent, in both arrays");
            }
        }
        unsafe {
            before(game.skeleton());
            game.compose();
            assert!(after(game.skeleton(), |_| None).is_none());
        }
        assert!(game.composed().iter().zip(&bones).all(|(a, b)| near(a, b)));
        assert!(kept_of(game.skeleton()).is_none());
    }

    #[test]
    fn a_bone_the_game_leaves_out_is_turned_once_and_put_back() {
        let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
        let (bones, parents) = body();
        let mut game = fake::Game::new(&bones, &parents, 3);
        game.skips = vec![1];
        for step in 1..=12 {
            let rigid = Rigid { turn: around(0.25 * step as f32), at: [0., 0., -0.02 * step as f32] };
            unsafe {
                before(game.skeleton());
                game.compose();
                after(game.skeleton(), |_| Some(rigid)).unwrap();
            }
            for (i, (now, was)) in game.composed().iter().zip(&bones).enumerate() {
                assert!(near(now, &rigid.bone(was)), "{step} bone {i}");
            }
        }
        unsafe {
            before(game.skeleton());
            game.compose();
            after(game.skeleton(), |_| None);
        }
        assert!(game.composed().iter().zip(&bones).all(|(a, b)| near(a, b)));
    }

    #[test]
    fn a_loose_bone_left_out_comes_back_in_both_arrays() {
        let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
        let (bones, parents) = body();
        let mut game = fake::Game::new(&bones, &parents, 3);
        game.skips = vec![3];
        for angle in [1f32, 2., 3.] {
            let rigid = Rigid { turn: around(angle), at: [0.; 3] };
            unsafe {
                before(game.skeleton());
                game.compose();
                after(game.skeleton(), |_| Some(rigid)).unwrap();
            }
            assert!(near(&game.buffer[3], &rigid.bone(&bones[3])));
            assert!(near(&game.composed()[4], &rigid.bone(&bones[4])));
        }
        unsafe {
            before(game.skeleton());
            game.compose();
            after(game.skeleton(), |_| None);
        }
        assert!(near(&game.buffer[3], &bones[3]) && near(&game.composed()[3], &bones[3]));
    }

    #[test]
    fn a_bone_another_step_moves_is_not_put_back() {
        let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
        let (bones, parents) = body();
        let mut game = fake::Game::new(&bones, &parents, 3);
        game.skips = vec![3];
        let rigid = Rigid { turn: around(1.), at: [0.; 3] };
        let n = game.count();
        for step in 0..4 {
            let moved = Bone { q: around(0.1 * step as f32), ..bones[3] };
            game.buffer[n + 1 + 3] = moved;
            unsafe {
                before(game.skeleton());
                game.compose();
                after(game.skeleton(), |_| Some(rigid)).unwrap();
            }
            assert!(near(&game.composed()[3], &rigid.bone(&moved)), "{step}");
        }
        unsafe { after(game.skeleton(), |_| None) };
    }

    #[test]
    fn a_body_that_is_gone_leaves_nothing_for_the_next_one() {
        let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
        let (bones, parents) = body();
        let mut game = fake::Game::new(&bones, &parents, 3);
        let rigid = Rigid { turn: around(1.), at: [0.; 3] };
        unsafe { after(game.skeleton(), |_| Some(rigid)).unwrap() };
        let buffer = game.buffer.as_ptr() as usize;
        assert_eq!(unsafe { steady(game.skeleton(), buffer, 5) }.unwrap().len(), 5);
        assert!(unsafe { steady(game.skeleton(), buffer + 48, 5) }.is_none());
        game.buffer.iter_mut().for_each(|bone| bone.t[0] += 1.);
        let here = game.composed()[1].t;
        unsafe { before(game.skeleton()) };
        assert_eq!(game.composed()[1].t, here);
        clear();
        assert!(kept_of(game.skeleton()).is_none());
        assert!(unsafe { steady(game.skeleton(), buffer, 5) }.is_none());
    }

    #[test]
    fn no_bone_is_read_or_written_under_the_lock() {
        let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
        let (bones, parents) = body();
        let game = fake::Game::new(&bones, &parents, 3);
        let rigid = Rigid { turn: around(1.), at: [0.; 3] };
        let shape = unsafe { shape(game.skeleton()) }.unwrap();
        let locked = all();
        let (pairs, summary) = unsafe { turn_all(game.skeleton(), shape, None, rigid) };
        assert_eq!(summary.bones, 5);
        assert!(near(&game.composed()[2], &rigid.bone(&bones[2])));
        unsafe { put_back(&Kept { buffer: shape.0, at: Instant::now(), pairs }) };
        assert!(game.composed().iter().zip(&bones).all(|(a, b)| near(a, b)));
        drop(locked);
    }

    #[test]
    fn another_skeleton_leaves_the_rolling_one_alone() {
        let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
        let (bones, parents) = body();
        let game = fake::Game::new(&bones, &parents, 3);
        let other = fake::Game::new(&bones, &parents, 3);
        let rigid = Rigid { turn: around(1.), at: [0.; 3] };
        unsafe {
            after(game.skeleton(), |_| Some(rigid)).unwrap();
            before(other.skeleton());
            assert!(after(other.skeleton(), |_| None).is_none());
        }
        assert!(other.composed().iter().zip(&bones).all(|(a, b)| near(a, b)));
        assert!(kept_of(game.skeleton()).is_some() && kept_of(other.skeleton()).is_none());
        unsafe { after(game.skeleton(), |_| None) };
        assert!(kept_of(game.skeleton()).is_none());
    }

    fn aged(skeleton: usize) {
        let Some(at) = Instant::now().checked_sub(2 * LASTS) else { return };
        let mut guard = all();
        let kept = guard.as_mut().and_then(|all| all.get_mut(&skeleton)).unwrap();
        let old = Arc::get_mut(kept).unwrap();
        old.at = at;
    }

    #[test]
    fn a_body_that_stalls_mid_roll_is_put_back_when_it_resumes() {
        let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
        let (bones, parents) = body();
        let mut game = fake::Game::new(&bones, &parents, 3);
        let other = fake::Game::new(&bones, &parents, 3);
        game.skips = vec![3];
        let rigid = Rigid { turn: around(1.5), at: [0., 0.1, -0.3] };
        for _ in 0..3 {
            unsafe {
                before(game.skeleton());
                game.compose();
                after(game.skeleton(), |_| Some(rigid)).unwrap();
            }
        }
        assert!(near(&game.buffer[3], &rigid.bone(&bones[3])), "our write in the bone the game leaves out");
        aged(game.skeleton());
        let buffer = game.buffer.as_ptr() as usize;
        assert!(unsafe { steady(game.skeleton(), buffer, 5) }.is_none(), "too old to send");
        unsafe {
            before(other.skeleton());
            assert!(after(other.skeleton(), |_| None).is_none());
        }
        unsafe {
            before(game.skeleton());
            game.compose();
            assert!(after(game.skeleton(), |_| None).is_none());
        }
        assert!(near(&game.buffer[3], &bones[3]), "put back after the stall");
        assert!(game.composed().iter().zip(&bones).all(|(a, b)| near(a, b)));
        assert!(kept_of(game.skeleton()).is_none());
    }

    #[test]
    fn a_new_buffer_or_too_many_bodies_drop_a_record() {
        let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
        clear();
        let (bones, parents) = body();
        let game = fake::Game::new(&bones, &parents, 3);
        let rigid = Rigid { turn: around(1.), at: [0.; 3] };
        unsafe { after(game.skeleton(), |_| Some(rigid)).unwrap() };
        let mut guard = all();
        let kept = guard.as_mut().and_then(|all| all.get_mut(&game.skeleton())).unwrap();
        Arc::get_mut(kept).unwrap().buffer += 48;
        drop(guard);
        unsafe { before(game.skeleton()) };
        assert!(kept_of(game.skeleton()).is_none(), "another buffer: nothing to put back");
        let start = Instant::now();
        for i in 1..=MOST + 1 {
            let at = start + Duration::from_millis(i as u64);
            keep(usize::MAX - i, Some(Kept { buffer: 0, at, pairs: Vec::new() }));
        }
        let left = all().as_ref().map_or(0, HashMap::len);
        assert_eq!(left, MOST);
        assert!(kept_of(usize::MAX - 1).is_none() && kept_of(usize::MAX - 2).is_some(), "the oldest went");
        clear();
    }

    #[test]
    fn unset_values_stay_as_they_are() {
        let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
        let (bones, parents) = body();
        let mut game = fake::Game::new(&bones, &parents, 3);
        let none = f32::from_bits(u32::MAX);
        let n = game.count();
        game.buffer[n + 1 + 4] = Bone { q: [none; 4], t: [none; 4], s: [none; 4] };
        game.skips = vec![4];
        let summary =
            unsafe { after(game.skeleton(), |_| Some(Rigid { turn: around(1.), at: [0.; 3] })).unwrap() };
        assert_eq!(summary.unread, 1);
        assert!(game.composed()[4].q.iter().all(|v| v.to_bits() == u32::MAX));
        unsafe { after(game.skeleton(), |_| None) };
    }

    #[test]
    fn one_place_is_brought_onto_another() {
        let (from, to) = ((around(0.4), [0.1, -0.2, 0.3]), (around(-1.9), [0.5, 0.6, -0.7]));
        let rigid = Rigid::onto(from, to);
        assert!(apart(mul(rigid.turn, from.0), to.0) < 0.001);
        assert!(rigid.point(from.1).iter().zip(to.1).all(|(a, b)| (a - b).abs() < 0.0001));
    }
}
