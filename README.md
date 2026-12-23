# pHook Aim Profiler

By puredevboss. Do not reproduce, do not resell.

Measures how **your** hand aims in a first-person 3D scene, so pHook's human aim can move like you.

## Use it

1. Download `pHookAimProfiler.exe` and run it (Windows 10 or 11).
2. Pick **Bad Business** and enter your in-game sensitivity, aim sensitivity, FOV and your Roblox sensitivity. Aim then turns exactly like it does in game.
3. Run the tests: ADS flicks, ADS tracking and hipfire tracking.
4. Your profile is saved to `C:\matcha\workspace\phook_aim_profile.txt` (or next to the exe if that folder doesn't exist).

## Features

- 1:1 Bad Business sensitivity for ADS and hipfire
- Raw mouse input at your mouse's full rate
- Flick and strafe tracking tests
- NVIDIA Reflex support (On / On + Boost) for truer reaction times

## Build it yourself

The full source is here: `aimprofiler3d.cpp`. With MinGW g++ (WinLibs) installed, run `build.bat`. To check a build, run `pHookAimProfiler.exe --selftest`, which writes `aimprofiler_selftest.txt`.

## License

See [LICENSE](LICENSE). Free to use, not for resale or redistribution.
