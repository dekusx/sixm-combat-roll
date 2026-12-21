use std::sync::Mutex;
use std::time::{Duration, Instant};

use larp_mod_api::{Args, Guid, Mod, Vector3, game, natives as n, pad, vk};

use crate::pose::gesture_pose::tumble::{self, SECONDS, curve, wrap};
use crate::{keys, net, pad_source, world};

const AGAIN: Duration = Duration::from_millis(250);
const FASTEST: f32 = 6.5;
const TURN: f32 = 12.;
const LEDGE: f32 = 0.7;
const CLIMB: f32 = 0.45;
const REACH: f32 = 0.35;
const SIDE: f32 = 0.25;
const HEIGHTS: [f32; 3] = [-0.5, -0.1, 0.3];
const FEET: std::ops::Range<f32> = 0.4..1.6;
const READY_FOR: Duration = Duration::from_millis(500);
const AIM_AGAIN: f32 = 0.72;
const OWED: Duration = Duration::from_millis(400);

struct Roll {
    me: Guid,
    since: Instant,
    last: Instant,
    way: f32,
    entered: f32,
    aiming: bool,
    faced: f32,
    put: Option<Vector3>,
    step: f32,
    pushed_back: u8,
    stopped: Option<&'static str>,
}

struct State {
    now: Option<Roll>,
    ended: Option<Instant>,
    ready: Option<(Guid, Instant, bool)>,
    next: bool,
    owed: Owed,
}

static STATE: Mutex<State> =
    Mutex::new(State { now: None, ended: None, ready: None, next: false, owed: Owed(None) });

#[derive(Debug, Default)]
struct Owed(Option<Instant>);

impl Owed {
    fn took(&mut self, now: Instant) {
        self.0.get_or_insert(now);
    }

    fn settle(&mut self, started: bool, now: Instant) -> bool {
        self.0.take().is_some_and(|at| !started && now.duration_since(at) < OWED)
    }
}

fn pace(entered: f32, t: f32) -> f32 {
    let entered = entered.clamp(0., FASTEST);
    let peak = entered.max(5.2);
    let leave = entered.clamp(0.8, 3.5);
    let keys = [
        (0.00, [entered]),
        (0.16, [peak * 0.92]),
        (0.45, [peak]),
        (0.72, [(peak * 0.6).max(leave)]),
        (0.90, [leave]),
        (1.00, [leave * 0.8]),
    ];
    curve(&keys, t / SECONDS)[0]
}

fn heading_of(x: f32, y: f32) -> f32 {
    (-x).atan2(y)
}

fn toward(way: f32) -> [f32; 2] {
    let (sin, cos) = way.sin_cos();
    [-sin, cos]
}

fn choose(stick: [f32; 2], camera: Option<f32>, moving: [f32; 2], facing: f32) -> f32 {
    if stick[0].hypot(stick[1]) > 0.35
        && let Some(camera) = camera
    {
        return wrap(camera + heading_of(stick[0], stick[1]));
    }
    if moving[0].hypot(moving[1]) > 0.7 {
        return heading_of(moving[0], moving[1]);
    }
    facing
}

fn pushed_back(put: Vector3, here: Vector3, way: f32, step: f32) -> bool {
    let [x, y] = toward(way);
    step > 0.005 && (here.x - put.x) * x + (here.y - put.y) * y < -0.5 * step
}

fn stick(m: &Mod) -> [f32; 2] {
    let axis = |plus: char, minus: char| {
        f32::from(u8::from(m.key_down(vk::key(plus)))) - f32::from(u8::from(m.key_down(vk::key(minus))))
    };
    let keys = [axis('d', 'a'), axis('w', 's')];
    if keys != [0., 0.] {
        return keys;
    }
    pad_source::sample(m).map_or([0., 0.], |p| [p.left_x, p.left_y])
}

fn camera(m: &Mod) -> Option<f32> {
    let turn = m.call(n::GET_FINAL_RENDERED_CAM_ROT, &Args::new().int(2))?.vector().z;
    turn.is_finite().then_some(turn)
}

fn aiming(m: &Mod) -> bool {
    m.call(n::IS_PLAYER_FREE_AIMING, &Args::new().int(0)).is_some_and(|r| r.bool())
}

fn jump_pressed(m: &Mod) -> bool {
    let action = || {
        let args = Args::new().int(crate::control_actions::PLAYER).hash(crate::control_actions::action("jump")?);
        m.call(n::IS_CONTROL_JUST_PRESSED, &args).map(|r| r.bool())
    };
    m.key_pressed(vk::SPACE) || pad_source::pressed(m, pad::A) || action() == Some(true)
}

fn block(m: &Mod, names: &[&str]) {
    for action in names.iter().filter_map(|name| crate::control_actions::action(name)) {
        let args = Args::new().int(crate::control_actions::PLAYER).hash(action).bool(false);
        m.call(n::DISABLE_CONTROL_ACTION, &args);
    }
}

fn away() -> bool {
    crate::console::is_open()
        || crate::menu::is_open()
        || crate::resources::holding_input()
        || crate::resources::resource_typing()
        || crate::nui::captures_game_input()
        || !crate::controller::foreground()
}

fn cut_short(m: &Mod, me: Guid) -> bool {
    crate::combat::dead()
        || crate::tp::busy()
        || game::in_any_vehicle(m, me) != Some(false)
        || world::is_ragdoll(m, me)
}

fn can_go_on(m: &Mod, me: Guid) -> bool {
    !cut_short(m, me)
        && !world::is_swimming(m, me)
        && !world::is_climbing(m, me)
        && !world::is_vaulting(m, me)
        && !tumble::gesture()
        && crate::puppets::grabbed_by(me).is_none()
}

fn can_start(m: &Mod, me: Guid) -> bool {
    can_go_on(m, me)
        && world::can_take_task(m, me)
        && !world::is_jumping(m, me)
        && !world::is_in_air(m, me)
        && !crate::noclip::on()
        && larp_mod_api::script::entity::is_entity_frozen(m, me) != Some(true)
}

fn stop(state: &mut State) {
    if state.now.take().is_some() {
        state.ended = Some(Instant::now());
    }
    tumble::clear();
}

fn let_go(state: &mut State) {
    state.now = None;
    state.ended = Some(Instant::now());
    tumble::let_go();
}

fn rise(z: f32, below: Option<f32>, next: Option<f32>, beyond: Option<f32>) -> Result<f32, &'static str> {
    let (Some(below), Some(next), Some(beyond)) = (below, next, beyond) else { return Err("no ground found") };
    if !FEET.contains(&(z - below)) {
        return Err("no ground underfoot");
    }
    if below - next.min(beyond) >= LEDGE {
        return Err("a drop");
    }
    if next.max(beyond) - below >= CLIMB {
        return Err("a high step");
    }
    Ok((next - below).clamp(-0.12, 0.15))
}

fn lines(here: Vector3, way: [f32; 2], step: f32) -> impl Iterator<Item = (Vector3, Vector3)> {
    let [x, y] = way;
    let at = move |side: f32, far: f32, up: f32| {
        Vector3::new(here.x + y * side + x * far, here.y - x * side + y * far, here.z + up)
    };
    let straight = HEIGHTS.into_iter().flat_map(|up| [-SIDE, 0., SIDE].map(|side| (side, side, up)));
    let across = [(-SIDE, SIDE, HEIGHTS[1]), (SIDE, -SIDE, HEIGHTS[1])];
    straight.chain(across).map(move |(from, to, up)| (at(from, 0., up), at(to, step + REACH, up)))
}

fn onward(here: Vector3, put: Option<Vector3>, way: [f32; 2], step: f32) -> f32 {
    let gained = put.map_or(0., |put| (put.x - here.x) * way[0] + (put.y - here.y) * way[1]);
    (gained + step).max(0.)
}

fn ahead(m: &Mod, me: Guid, here: Vector3, way: [f32; 2], step: f32) -> Result<f32, &'static str> {
    let [x, y] = way;
    let ground = |far: f32| crate::race::ground_under(m, [here.x + x * far, here.y + y * far, here.z]);
    let rise = rise(here.z, ground(0.), ground(step), ground(step + 0.3))?;
    for (from, to) in lines(here, way, step) {
        match world::clear_between(m, from, to, me) {
            Some(true) => {}
            Some(false) => return Err("a wall"),
            None => return Err("no answer about walls"),
        }
    }
    Ok(rise)
}

fn glide(m: &Mod, roll: &mut Roll, dt: f32) {
    let Some(here) = game::coords(m, roll.me) else { return };
    if let Some(put) = roll.put {
        roll.pushed_back = if pushed_back(put, here, roll.way, roll.step) { roll.pushed_back + 1 } else { 0 };
        if roll.pushed_back >= 2 || (here.x - put.x).hypot(here.y - put.y) > 1. {
            roll.stopped = Some("pushed back");
            return;
        }
    }
    let way = toward(roll.way);
    let step = pace(roll.entered, roll.since.elapsed().as_secs_f32()) * dt.min(0.05);
    let length = onward(here, roll.put.filter(|_| roll.pushed_back == 0), way, step);
    let rise = match ahead(m, roll.me, here, way, length) {
        Ok(rise) => rise,
        Err(why) => {
            roll.stopped = Some(why);
            return;
        }
    };
    let to = Vector3::new(here.x + way[0] * length, here.y + way[1] * length, here.z + rise);
    if world::set_coords_no_offset(m, roll.me, to).is_some() {
        (roll.put, roll.step) = (Some(to), step);
    }
}

fn go_on(m: &Mod, roll: &mut Roll) -> bool {
    let now = Instant::now();
    let dt = now.duration_since(roll.last).as_secs_f32();
    roll.last = now;
    if now.duration_since(roll.since).as_secs_f32() >= SECONDS || !can_go_on(m, roll.me) {
        return false;
    }
    let Some(mut facing) = world::heading(m, roll.me).map(f32::to_radians) else { return false };
    block(m, &["jump", "attack", "input_sprint", "input_duck"]);
    let done = now.duration_since(roll.since).as_secs_f32() / SECONDS;
    if done < AIM_AGAIN {
        block(m, &["aim"]);
    }
    if !roll.aiming || done < AIM_AGAIN {
        let wanted = if roll.aiming { roll.faced } else { roll.way };
        let turn = wrap(wanted - facing).clamp(-TURN * dt, TURN * dt);
        if turn.abs() > 0.02 && world::set_heading(m, roll.me, (facing + turn).to_degrees().rem_euclid(360.)).is_some() {
            facing += turn;
        }
    }
    tumble::steer(wrap(roll.way - facing));
    tumble::check(m, roll.me, facing);
    if roll.stopped.is_none() {
        glide(m, roll, dt);
    }
    true
}

impl State {
    fn ready(&mut self, m: &Mod, me: Guid) -> bool {
        match self.ready {
            Some((who, at, ready)) if who == me && at.elapsed() < READY_FOR => ready,
            _ => {
                let ready = tumble::ready(m, me);
                self.ready = Some((me, Instant::now(), ready));
                ready
            }
        }
    }
}

pub fn tick(m: &Mod) {
    let mut state = STATE.lock().unwrap_or_else(|e| e.into_inner());
    let key = keys::pressed(m, keys::Action::Roll);
    let Some(me) = game::player_ped(m).filter(|_| net::joined()) else {
        if state.now.is_some() {
            stop(&mut state);
        }
        return;
    };
    if let Some(roll) = state.now.as_mut() {
        if roll.me != me || !go_on(m, roll) {
            let seconds = roll.since.elapsed().as_secs_f32();
            let glide = roll.stopped.unwrap_or("to the end");
            if let Some(text) = tumble::report() {
                m.log(&format!("roll: ended after {seconds:.2} s, glide {glide}, {text}"));
            }
            if roll.me != me || seconds >= SECONDS || cut_short(m, me) {
                stop(&mut state);
            } else {
                let_go(&mut state);
            }
        }
        return;
    }
    tumble::tidy();
    if away() || game::in_any_vehicle(m, me) != Some(false) {
        return;
    }
    let aiming = aiming(m);
    let pressed = aiming && jump_pressed(m);
    if tumble::rolling() || state.ended.is_some_and(|at| at.elapsed() < AGAIN) {
        if pressed && state.ready(m, me) {
            state.next = true;
            state.owed.took(Instant::now());
            block(m, &["jump"]);
        }
        return;
    }
    let asked = std::mem::take(&mut state.next) || pressed;
    let started = (asked && aiming || key) && start(m, &mut state, me, aiming, key);
    if started {
        block(m, &["jump"]);
    }
    let on_foot = || game::in_any_vehicle(m, me) == Some(false) && world::can_take_task(m, me);
    if state.owed.settle(started, Instant::now()) && on_foot() && world::jump(m, me) {
        m.log("roll: refused, so the jump kept for it is given back");
    }
}

fn start(m: &Mod, state: &mut State, me: Guid, aiming: bool, key: bool) -> bool {
    if !can_start(m, me) {
        return false;
    }
    let Some(facing) = world::heading(m, me).map(f32::to_radians) else { return false };
    let v = world::velocity(m, me);
    let way = choose(stick(m), camera(m), [v.x, v.y], facing);
    let travel = if aiming { wrap(way - facing) } else { wrap(way - facing).clamp(-tumble::BACKWARD, tumble::BACKWARD) };
    match tumble::start(m, me, travel) {
        Ok(text) => {
            m.log(&format!("roll: started, {text}, aiming {aiming}"));
            let now = Instant::now();
            let entered = v.x.hypot(v.y);
            let mut roll =
                Roll { me, since: now, last: now, way, entered, aiming, faced: facing, put: None, step: 0., pushed_back: 0, stopped: None };
            let going = go_on(m, &mut roll);
            if going {
                state.now = Some(roll);
            }
            going
        }
        Err(why) => {
            state.ready = Some((me, Instant::now(), false));
            m.log(&format!("roll: not now: {why}"));
            if key {
                crate::ui::notify(m, "The roll isn't ready yet. Try again in a moment.", 2500);
            }
            false
        }
    }
}

pub fn command(way: Option<&str>) -> Result<String, String> {
    let early = match way {
        Some("1") => true,
        Some("2") => false,
        _ => return Err("roll 1 or roll 2".into()),
    };
    tumble::choose(early);
    Ok(if early { "Roll: way 1." } else { "Roll: way 2." }.into())
}

pub fn held_aim() -> Option<f32> {
    let state = STATE.try_lock().ok()?;
    let roll = state.now.as_ref().filter(|roll| roll.aiming)?;
    (roll.since.elapsed().as_secs_f32() < AIM_AGAIN * SECONDS).then_some(roll.faced)
}

pub fn clear() {
    stop(&mut STATE.lock().unwrap_or_else(|e| e.into_inner()));
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f32, b: f32) -> bool {
        wrap(a - b).abs() < 0.001
    }

    #[test]
    fn it_carries_a_standing_player_and_never_slows_a_runner_at_once() {
        let steps = 400;
        let travel = |entered| {
            (0..steps).map(|i| pace(entered, SECONDS * i as f32 / steps as f32) * SECONDS / steps as f32).sum::<f32>()
        };
        assert!((2.8..4.2).contains(&travel(0.)), "{}", travel(0.));
        assert!(travel(6.) > travel(0.));
        assert!((0..steps / 2).all(|i| pace(6., SECONDS * i as f32 / steps as f32) >= 5.4));
        assert!((0..=steps).all(|i| pace(40., SECONDS * i as f32 / steps as f32) <= FASTEST + 0.001));
    }

    #[test]
    fn it_goes_where_the_stick_points_from_the_camera() {
        let quarter = std::f32::consts::FRAC_PI_2;
        for camera in [0., 1.2, -2.9] {
            let go = |x, y| choose([x, y], Some(camera), [0., 0.], 0.4);
            assert!(near(go(0., 1.), camera));
            assert!(near(go(1., 0.), camera - quarter));
            assert!(near(go(-1., 0.), camera + quarter));
            assert!(near(go(0., -1.), camera + 2. * quarter));
            assert!(near(go(1., 1.), camera - quarter / 2.));
        }
        assert!(near(choose([0., 0.], Some(1.), [0., 0.], 0.4), 0.4));
        assert!(near(choose([0., 0.], Some(1.), [-2., 0.], 0.4), quarter));
        let [x, y] = toward(quarter);
        assert!((x + 1.).abs() < 0.001 && y.abs() < 0.001);
    }

    #[test]
    fn it_stops_where_the_ground_is_unknown_too_low_or_too_high() {
        let on = |next, beyond| rise(10.9, Some(10.), Some(next), Some(beyond));
        assert_eq!(on(10.05, 10.1).map(|r| (r * 100.).round()), Ok(5.));
        assert_eq!(on(10.3, 10.34), Ok(0.15), "stairs are climbed a little at a time");
        assert_eq!(on(9.5, 9.4), Ok(-0.12));
        assert_eq!(on(10., 9.2), Err("a drop"));
        assert_eq!(on(10., 11.5), Err("a high step"), "the top of a low wall is no ground to walk on to");
        for (below, next, beyond) in [(None, Some(1.), Some(1.)), (Some(1.), None, Some(1.)), (Some(1.), Some(1.), None)] {
            assert_eq!(rise(1.9, below, next, beyond), Err("no ground found"));
        }
        let flat = |z, ground| rise(z, Some(ground), Some(ground), Some(ground));
        assert_eq!(flat(0.9, 0.), Ok(0.), "the ground can be at sea level");
        assert_eq!(flat(3.8, 0.), Err("no ground underfoot"), "0 is also what the game says with nothing loaded");
        assert_eq!(flat(12.4, 10.), Err("no ground underfoot"), "the road below a truck bed");
    }

    #[test]
    fn the_whole_body_is_looked_for_in_the_way() {
        let here = Vector3::new(5., -3., 20.);
        for way in [0f32, 1.1, -2.6] {
            let [x, y] = toward(way);
            let along = |p: Vector3| (p.x - here.x) * x + (p.y - here.y) * y;
            let across = |p: Vector3| (p.x - here.x) * y - (p.y - here.y) * x;
            let hits = |wall: f32, half: f32, side: f32, (low, high): (f32, f32)| {
                lines(here, [x, y], 0.1).any(|(a, b)| {
                    let k = (wall - along(a)) / (along(b) - along(a));
                    let off = across(a) + (across(b) - across(a)) * k;
                    (0. ..=1.).contains(&k) && (off - side).abs() <= half && (low..=high).contains(&(a.z - here.z))
                })
            };
            assert!(hits(0.44, 5., 0., (-0.9, 1.5)), "a wall");
            assert!(!hits(0.47, 5., 0., (-0.9, 1.5)), "one further off than the step and the body");
            assert!(hits(0.44, 5., 0., (-0.9, -0.45)), "a low one");
            assert!(hits(0.44, 5., 0., (-0.15, -0.05)), "a table top");
            assert!(!hits(0.44, 5., 0., (-0.9, -0.6)), "a kerb");
            for side in [-0.2f32, -0.12, 0., 0.08, 0.2] {
                let near = (0..45).any(|i| hits(0.45 - 0.01 * i as f32, 0.05, side, (-0.9, 1.5)));
                assert!(near, "a post {side} m beside the middle");
            }
        }
    }

    #[test]
    fn a_shove_to_the_side_is_not_taken_back() {
        let way = toward(0.);
        let here = Vector3::new(1., 2., 3.);
        assert!((onward(here, None, way, 0.1) - 0.1).abs() < 0.0001);
        assert!((onward(here, Some(Vector3::new(1.8, 2.02, 3.)), way, 0.1) - 0.12).abs() < 0.0001);
        assert_eq!(onward(here, Some(Vector3::new(1., 1.5, 3.)), way, 0.1), 0.);
    }

    #[test]
    fn a_probe_without_an_answer_is_not_a_free_way() {
        use crate::vehicle_lights::tests::fake_host;
        let (a, b) = (Vector3::new(0., 0., 1.), Vector3::new(0., 1., 1.));
        let clear = |probe, result| {
            let m = fake_host::test_mod();
            fake_host::answer(n::START_EXPENSIVE_SYNCHRONOUS_SHAPE_TEST_LOS_PROBE, probe);
            fake_host::answer(n::GET_SHAPE_TEST_RESULT, result);
            world::clear_between(&m, a, b, Guid { low: 1, high: 2 })
        };
        assert_eq!(clear(5, 2), Some(true));
        assert_eq!(clear(5, 1), None);
        assert_eq!(clear(0, 2), None, "no probe, so its result is not asked for");
    }

    #[test]
    fn a_wall_is_noticed_at_any_frame_rate() {
        for rate in [30., 60., 144.] {
            let step = 4.5 / rate;
            let put = Vector3::new(10., 10., 1.);
            assert!(pushed_back(put, Vector3::new(10., 10. - step, 1.), 0., step), "{rate}");
            assert!(!pushed_back(put, Vector3::new(10., 10.02, 1.), 0., step));
            assert!(!pushed_back(put, Vector3::new(10. - step, 10., 1.), 0., step));
        }
        assert!(!pushed_back(Vector3::new(1., 1., 1.), Vector3::new(1., 0.999, 1.), 0., 0.001));
    }

    #[test]
    fn a_jump_kept_for_a_refused_roll_is_given_back() {
        let at = Instant::now();
        let later = |ms: u64| at + Duration::from_millis(ms);
        let mut owed = Owed::default();
        assert!(!owed.settle(false, at), "nothing was kept");
        owed.took(at);
        assert!(!owed.settle(true, later(100)), "the roll started");
        owed.took(at);
        owed.took(later(200));
        assert!(owed.settle(false, later(300)), "refused: given back, timed from the first press");
        assert!(!owed.settle(false, later(310)), "only once");
        owed.took(at);
        assert!(!owed.settle(false, later(500)), "too late to jump now");
    }
}
