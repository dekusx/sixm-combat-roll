use std::sync::Mutex;
use std::time::{Duration, Instant};

use larp_mod_api::{Args, Guid, Mod, Vector3, game, natives as n, pad, vk};

use crate::pose::gesture_pose::tumble::{self, SECONDS, curve, wrap};
use crate::{keys, net, pad_source, world};

const AGAIN: Duration = Duration::from_millis(250);
const FASTEST: f32 = 6.5;
const TURN: f32 = 12.;
const LEDGE: f32 = 0.7;
const AIM_AGAIN: f32 = 0.72;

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
    gliding: bool,
}

struct State {
    now: Option<Roll>,
    ended: Option<Instant>,
}

static STATE: Mutex<State> = Mutex::new(State { now: None, ended: None });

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

fn glide(m: &Mod, roll: &mut Roll, dt: f32) {
    let Some(here) = game::coords(m, roll.me) else { return };
    if let Some(put) = roll.put {
        roll.pushed_back = if pushed_back(put, here, roll.way, roll.step) { roll.pushed_back + 1 } else { 0 };
        if roll.pushed_back >= 2 || (here.x - put.x).hypot(here.y - put.y) > 1. {
            roll.gliding = false;
            return;
        }
    }
    let from = if roll.pushed_back > 0 { here } else { roll.put.unwrap_or(here) };
    let [x, y] = toward(roll.way);
    let step = pace(roll.entered, roll.since.elapsed().as_secs_f32()) * dt.min(0.05);
    let (to_x, to_y) = (from.x + x * step, from.y + y * step);
    let ground = |x: f32, y: f32| crate::race::ground_under(m, [x, y, here.z]);
    let rise = match (ground(here.x, here.y), ground(to_x, to_y), ground(to_x + x * 0.3, to_y + y * 0.3)) {
        (Some(below), Some(next), Some(beyond)) if below - next.min(beyond) < LEDGE => (next - below).clamp(-0.12, 0.15),
        (None, _, _) => 0.,
        _ => {
            roll.gliding = false;
            return;
        }
    };
    let to = Vector3::new(to_x, to_y, here.z + rise);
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
    if roll.gliding {
        glide(m, roll, dt);
    }
    true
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
            let glided = roll.put.is_some() && roll.gliding;
            if let Some(text) = tumble::report() {
                m.log(&format!("roll: ended after {seconds:.2} s, glided to the end {glided}, {text}"));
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
    if aiming {
        block(m, &["jump"]);
    }
    let pressed = key || aiming && (m.key_pressed(vk::SPACE) || pad_source::pressed(m, pad::A));
    if !pressed || tumble::rolling() || state.ended.is_some_and(|at| at.elapsed() < AGAIN) || !can_start(m, me) {
        return;
    }
    let Some(facing) = world::heading(m, me).map(f32::to_radians) else { return };
    let v = world::velocity(m, me);
    let way = choose(stick(m), camera(m), [v.x, v.y], facing);
    let travel = if aiming { wrap(way - facing) } else { wrap(way - facing).clamp(-tumble::BACKWARD, tumble::BACKWARD) };
    match tumble::start(m, me, travel) {
        Ok(text) => {
            m.log(&format!("roll: started, {text}, aiming {aiming}"));
            let now = Instant::now();
            let entered = v.x.hypot(v.y);
            let mut roll =
                Roll { me, since: now, last: now, way, entered, aiming, faced: facing, put: None, step: 0., pushed_back: 0, gliding: true };
            if go_on(m, &mut roll) {
                state.now = Some(roll);
            }
        }
        Err(why) => {
            state.ended = Some(Instant::now());
            m.log(&format!("roll: not now: {why}"));
            crate::ui::notify(m, "The roll isn't ready yet. Try again in a moment.", 2500);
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
}
