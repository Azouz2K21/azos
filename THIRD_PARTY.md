# Third-party code and data

Code and data in this repository that come from others, and the online services the ground
station uses at run time. Each feature keeps its rows in its own block.

<!-- BEGIN controller-feedback: native game controller and feedback -->
## Native game controller and feedback

Not stored in the repository: `tools/get_sdl3.sh` downloads the pinned release into
`third_party/SDL3/` (gitignored) and checks its SHA-256. The simulator builds without it.

| Name | Version | Licence | URL | Use |
|---|---|---|---|---|
| SDL3 (Simple DirectMedia Layer), MinGW development release | 3.4.20 | zlib (`third_party/SDL3/LICENSE.txt`, shipped as `SDL3-LICENSE.txt` in the Windows release) | https://github.com/libsdl-org/SDL | `sim/pad_native.c` (built with `AZOS_HAVE_SDL`): reads the controller without a window, rumble, DualSense adaptive triggers, lightbar, player and mute LEDs; `SDL3.dll` next to `azos_sitl.exe` |

Used as a reference only, no code taken:

| Name | Version | Licence | URL | Use |
|---|---|---|---|---|
| DualSense trigger effect notes (Nielk1, `TriggerEffectGenerator`) | - | MIT | https://gist.github.com/Nielk1 | byte layout of the trigger effect modes "feedback" (0x21) and "vibration" (0x26), written anew in `sim/pad_haptics.c` with the constants in `sim/pad_params.h` |
<!-- END controller-feedback -->
