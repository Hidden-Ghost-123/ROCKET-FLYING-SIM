# ROCKET-FLYING-SIM
Stardance project source code


# ASCENT

A little rocket-building and launch simulator that runs in a pygame window. Bolt together a multi-stage vehicle in the assembly bay, roll it out to the pad, and see if you can make orbit.

The flight model tries to be honest about the physics rather than faking it: gravity falls off with the square of distance, the atmosphere is layered like the real ISA and thins out with altitude, drag changes with Mach number, and engine thrust drops as you climb out of the thick air. Everything on screen is drawn with plain shapes, so there are no images, sounds, or extra files to download.

## Play it in the browser

**https://hidden-ghost-123.github.io/ROCKET-FLYING-SIM/**

Click once to start it, give it a few seconds to pull down the Python runtime, and
it runs the same `FINAL_CODE.PY` compiled to WebAssembly - nothing to install.
The browser build keeps designs and records only until you reload the page, since
it has no real disk to save them to.

## Download it for Windows

Grab `ASCENT.exe` from the [latest release](https://github.com/Hidden-Ghost-123/ROCKET-FLYING-SIM/releases/latest)
and double-click it. It's a single self-contained file with Python and pygame
already inside, so there's nothing to install. Windows may warn about an
unrecognised publisher the first time - that's just because the file isn't code
signed. Your save file lands next to the exe.

## Running it from source

You'll need Python 3.9 or newer and pygame 2.x.

```
pip install pygame
python FINAL_CODE.PY
```

## Rebuilding the web version

The page under `docs/` is generated. After changing the game, rebuild it with:

```
pip install pygbag
./build_web.sh
```

Then commit `docs/`. GitHub Pages serves it from the `main` branch, `/docs` folder.

## Rebuilding the Windows executable

Built with PyInstaller, on Windows, against a Python that already has pygame:

```
pip install pyinstaller
copy FINAL_CODE.PY ASCENT.py
pyinstaller --onefile --noconsole --name ASCENT ASCENT.py
```

The exe appears in `dist\ASCENT.exe` and gets attached to a GitHub release
rather than committed - it's 26 MB of bundled interpreter.

## How it plays

Start in the **assembly bay**, where you stack engines, tanks, payloads, and utility parts into stages. The panel on the right keeps a running tally of mass, thrust-to-weight, and delta-v, and it'll warn you if the design won't fly. There are a few ready-made rockets to load if you'd rather just launch something.

Then you **fly**. You can hand-fly it with the keyboard or hand the ascent over to the autopilot, which flies a gravity turn, eases off through max-Q, coasts up to apoapsis, and circularises for you. A map view shows your orbit; the flight report at the end plots altitude, speed, dynamic pressure, and mass over the whole flight, and you can dump the telemetry to CSV.

Press **F1** in flight for the full list of controls. The short version:

- `A` / `D` — steer
- `Shift` / `Ctrl` — throttle up / down (`Z` full, `X` cut)
- `Space` — stage separation
- `T` — cycle the autopilot
- `M` — map view
- `,` / `.` — time warp
- `Esc` — end the flight and see the report

Your designs, records, and completed objectives are saved to `ascent_save.json` next to the game.

## A tip

Don't yank it around. Climb straight up until you're a few hundred metres off the pad, then tip over gently and let the airflow do most of the turning for you. Fighting the air at high dynamic pressure is the fastest way to snap the rocket in half.
