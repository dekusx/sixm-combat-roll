# Combat roll for SixM

A combat roll for GTA VI, in the style of GTA 5's.

![A player rolling forward and sideways while aiming](media/combat-roll.webp)

- Rolls in every direction: forward, sideways, diagonally and backward.
- The body, clothes and hair turn together.
- Follows the ground, and stops at walls, ledges and where the ground can't be read.
- Works standing, walking, running and aiming. While you aim, you keep facing your target.
- Needs no animation file. The movement is calculated from the character's own skeleton.

This is source code to add to your server, not a ready-made mod. 

## What's here

| File | What it is |
|---|---|
| `src/roll.rs` | Keys, direction, speed, walls and ledges |
| `src/tumble.rs` | The animation |
| `src/pose/whole.rs` | Turns a finished skeleton in one go. Used as a safety net |
| `fastermp.patch` | The small edits to FasterMP's own files, for build 196 |
| `fastermp-main.patch` | The same edits for FasterMP's newer source, which has the `Target` key |

## Add it

You need [Git](https://git-scm.com), [Rust](https://rustup.rs), the Visual Studio C++ build tools and the FasterMP source, cloned with git. In PowerShell, from the FasterMP folder:

```powershell
Copy-Item -Recurse -Force "C:\path\to\combat-roll\src\*" mods\sixm\src\
git apply "C:\path\to\combat-roll\fastermp.patch"
```

Use `fastermp-main.patch` instead if `mods\sixm\src\keys.rs` has `Target` in it. FasterMP added that key on 20 December 2026 (commit `fe508e22`). Apply only one of the two.

Check it:

```powershell
cargo test -p sixm --lib -- roll:: tumble:: whole::
```

39 tests should pass. If it says 0 passed, the patch was not applied.

## Give it to your players

- The roll runs in each player's game, so everyone who wants to roll needs your `sixm.dll`.
- The server needs no code change, but keep it on the same FasterMP build as your `sixm.dll`: by default a server only lets in games on its own build.

## Keys

| Key | What it does |
|---|---|
| **R** | Roll. Players can change it in FasterMP's settings |
| Aim + **Space**, or aim + **A** on a controller | Roll while aiming |

The roll goes where the movement keys or the stick point. With nothing held it goes the way you are moving, or else the way you face.

The roll only works while you are connected to a server. You can't roll in a vehicle, while swimming, in the air, while climbing or while knocked down.

The movement keys are read as W, A, S and D. For another layout, such as AZERTY, change `stick` in `roll.rs`.

## Change it

| What | Where |
|---|---|
| Key | `Roll` in `mods/sixm/src/keys.rs` |
| Length in seconds | `SECONDS` in `tumble.rs`. Above 1.3, also raise `KEPT_BEFORE` in `pose.rs` above it |
| Speed during the roll | `pace` and `FASTEST` in `roll.rs` |
| Wait between two rolls | `AGAIN` in `roll.rs` |
| Highest drop it will roll off, in metres | `LEDGE` in `roll.rs` |
| Highest step it will roll up, in metres | `CLIMB` in `roll.rs` |
| The poses | `FORWARD` and `BACK` in `tumble.rs` |

One of the tests checks how far the roll carries you. If you change the length or the speed a lot, change its limits too.

Each line of `FORWARD` and `BACK` is one pose: when it happens (0 is the start, 1 the end), then 14 values. Values 1 to 8 are angles in radians. Values 9 to 14 are distances in metres for an arm 0.55 m long, and are scaled to the character's arm.

| Values | Meaning |
|---|---|
| 1 | How far the body has turned over. A full turn is `TAU` |
| 2 | Twist toward one shoulder |
| 3, 4 | Bend of the back, then of the neck |
| 5, 6 | Thigh and knee of the leading leg |
| 7, 8 | Thigh and knee of the other leg |
| 9–11 | Leading hand from its shoulder: outward, forward, up |
| 12–14 | The other hand, the same way |

## How it works

The game builds a character in several passes: it works out the clothes and hair first, then the finished skeleton. If you turn only the finished skeleton, the clothes stay behind. If you turn the body again in every pass, it turns twice.

So the roll works out one exact position for the whole body and writes that same position in every pass. If the game still ends up with the body turned twice, the finished skeleton is put right.

For testing, `roll 2` in FasterMP's F9 console switches to turning only the finished skeleton, and `roll 1` switches back. Each roll writes a `roll: ended` line to the log. With `way 1` in that line, `corrected 0 times` means all went well. With `way 2` the count is always 0.

## What has been tested

- Tested in the game, by the player who rolls, in a mod based on FasterMP build 196 on Windows.
- The roll's own tests pass on FasterMP build 196 (commit `b26a6e4c`) and on commit `5ec36492` with `fastermp.patch`, and on commit `fbed1a4c` with `fastermp-main.patch`. Both newer commits are from 20 December 2026.
- Not checked in the game yet: the newer wall and ground checks, which look ahead before every step.
- Not confirmed in the game yet: how the roll looks to other players. They should see it through FasterMP's pose sharing.

## Adding it by hand

If `git apply` fails, try `git apply --3way`. If that fails too, copy the three files and make these edits in `mods/sixm/src`. The patch shows each one.

| File | Edit |
|---|---|
| `lib.rs` | Add `mod roll;`, call `roll::tick` every frame, call `roll::clear` on unload before `pose::unhook`, and add the `roll` command |
| `keys.rs` | Add the `Roll` action with **R** as its key, raise the count `N`, and add `Roll` to `ADDED`. Without the last one, players lose their saved keys |
| `pose.rs` | Call the roll in both hooks, learn your own body's bones, share the turned skeleton, and keep the last normal pose during a roll (`s.kept`, `KEPT_BEFORE`) |
| `gesture_pose.rs` | Add `mod tumble`, find the legs in any pose, and don't start a gesture during a roll |
| `pose/grapple.rs` | Don't start a grapple during a roll |
| `net.rs` | Keep telling other players you are aiming during an aimed roll |
| `puppets.rs` | Let a rolling copy of a player finish when it is hit, and lower its weapon once its owner turns away |
| `race.rs`, `world.rs` | Make `ground_under` and `AIM_REACH` visible to the roll, and add `clear_between`, which asks the game whether something stands in the way |

## Licence

[GPL-3.0-or-later](LICENSE), like FasterMP. If you give a mod with this code to others, you must offer them its source too.

Based on [FasterMP](https://github.com/traidy2222/FasterMP) by traidy2222 and contributors. The roll was added, and the files named in the patch were changed, in December 2026. The calls that ask the game about walls are the ones [Kerosene](https://github.com/ACDevkit/Kerosene) (MIT) uses. No game files are included. Not affiliated with Rockstar Games, Take-Two Interactive or the FasterMP project.
