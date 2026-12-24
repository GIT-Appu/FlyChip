# FlyChip

**Plug in the motors, scan the code, fly.** FlyChip is a design for a 26 × 26 mm drone board that needs no setup. Before anyone builds one, you can fly it here: the drone is on your computer screen and your phone is the remote.

### [▶ Play it now](https://git-appu.github.io/FlyChip/)

<a href="https://git-appu.github.io/FlyChip/"><img src="docs/flight.gif" width="720" alt="A small yellow drone flying through rings in a living room"></a>

## Play in 30 seconds

1. Open **[git-appu.github.io/FlyChip](https://git-appu.github.io/FlyChip/)** on a computer.
2. Choose 3 or 4 motors and plug them in.
3. Scan the QR code with your phone. There is no app and no sign-up.
4. Press **Take off**, fly the 8 rings and land on the yellow pad.

<img src="docs/phone.jpg" width="380" alt="The phone remote: two round sticks, Take off and STOP">

No phone nearby? Use the keyboard: `Space` takes off and lands, the arrows move, `W` `S` go up and down, `A` `D` turn, `X` stops the motors.

**Phone cannot connect?** Put both on the same Wi-Fi. Office and guest Wi-Fi often block this, so connect the computer to your phone's hotspot instead.

## Why it is more than a game

The drone in the game is flown by the chip's own flight code, [`flight/flight.c`](flight/flight.c), compiled for the browser. The phone shows the chip's own remote page, [`remote/remote.html`](remote/remote.html).

Every new drone is random: 28 to 140 g, uneven motors, weight off centre. The code is told none of this. It works the drone out during the first seconds of flight, which is what "no setup" means here. Try these:

- **Unplug a motor.** The chip refuses to start and says which one is missing.
- **Lights off.** The floor camera goes blind and the drone starts to drift.
- **Close the phone page in mid-air.** The drone lands itself.

## What is real and what is not

| Real | Simulated |
|---|---|
| Flight code and safety checks | The drone, its motors and battery |
| Phone remote and its packets | Sensors, with noise and errors added |
| | The room, breeze and collisions |

**FlyChip is at the design stage. No board has been built yet.** The game shows how the code should behave. It does not prove that a real drone will.

In simulation, 10,795 of 10,800 flights with random drones ended properly, with no crashes. The other 5 were hard landings on an empty battery. The flights include breeze, hard knocks, a lost phone, a flat battery and a dark room.

## Get the chip design

The circuit, parts list, board layout and chip firmware are not in this repository. Play first, and if you want the design, write to **[nscientist777@gmail.com](mailto:nscientist777@gmail.com?subject=FlyChip%20design)**.

## How it works

```
 computer browser                                    phone browser
┌──────────────────────────────┐   sticks, 50 × /s  ┌───────────────┐
│ room + drone physics         │ ◀───────────────── │ remote.html   │
│   ↕ noisy sensors, motors    │     direct link    │ (the chip's   │
│ flight.c, 1000 × /s          │ ─────────────────▶ │  own remote)  │
└──────────────────────────────┘   status, 5 × /s   └───────────────┘
```

The physics and the flight code run in your browser as WebAssembly. The phone talks to the computer directly over WebRTC. The free [PeerJS](https://peerjs.com) server introduces the two, and flight data does not pass through it. The link in the QR code is random, so only someone who sees your screen can join.

| Folder | What is in it |
|---|---|
| `flight/` | The flight code, plain C with no libraries |
| `remote/` | The phone remote |
| `game/` | The room, collisions, rings and breeze |
| `sim/` | Test flights: 9 situations, random drones |
| `web/` | 3D screen and the phone link |

## Run and test it yourself

```sh
sh sim/run.sh 400          # 3,600 random test flights, needs only a C compiler
sh tools/build.sh          # builds the site into dist/, needs Emscripten or Docker
node tools/test.js         # flies the built game round the course
```

Then serve `dist/` with any web server. Every push runs these checks before the game goes online.

## Using this code

You are welcome to play, read the code and report problems. No open-source licence is granted, so please ask before reusing it in your own project or product.
