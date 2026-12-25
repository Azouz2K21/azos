# Pi Copilot

A Raspberry Pi that plans deliveries and flies them in the AZOS simulator. It has a phone page, live
gauges on its HDMI screen and a small cockpit panel (joystick, crew alert display, buzzer, off
button). The Pi decides where to go; AZOS flies.

![AZOS, the Pi's gauges and the phone page during one flight](../../docs/images/pi-copilot.jpg)

This is a demonstration for the simulator. It is outside the DO-178C data of AZOS and must not be used
to fly a real aircraft.

## Parts

- Raspberry Pi Zero 2 W (any Pi with Wi-Fi works) with Raspberry Pi OS Lite and SSH, user `pilot`
- Optional: a monitor on the Pi's HDMI port, for the gauges
- Optional: Arduino Nano, 16x2 LCD, joystick, 10 k potentiometer, 220 ohm resistor, button and an
  **active** buzzer, on two breadboards. No soldering if the Nano has its pins fitted.

## Run it

1. Build AZOS (`run.bat`, or `make sitl`).
2. On the PC, in this folder: `fly.cmd`, or `python fly.py`. It starts AZOS on port 8100, copies the
   program to the Pi and opens an SSH tunnel for it.
3. Open the address it prints on a phone on the same Wi-Fi and press **Start delivery**.

| Option | Use |
|---|---|
| `--pi pilot@ADDRESS` | the Pi is not at `dronepi.local` |
| `--pc` | no Pi: the PC plays the Pi, phone page on `http://localhost:8088` |

The phone page has no password. Use it on a home network that you trust.

An SSH key at `~/.ssh/dronepi_ed25519` is used when there is one; otherwise SSH asks for the password.
For the off button, run `setup/setup_off_button.cmd` once.

## How it works

```
phone --Wi-Fi--> Raspberry Pi --SSH tunnel--> AZOS on the PC
                   |  |
         HDMI gauges  USB: Arduino Nano (joystick, LCD, buzzer, off button)
```

- AZOS listens on the PC only. The tunnel keeps it that way.
- For each trip the Pi tries 25 landing directions with up to 5 ways in, drops the routes with sharp
  turns, sends the shortest with `route load` and presses the FMS button. AZOS checks the route again
  and can refuse it.
- After an engine failure the Pi slows down and goes to the best pad it knows.
- If the route is dropped in flight, the Pi plans again, up to three times. A person who moves the
  joystick has control until the next destination is chosen.
- The gauges show the simulator's true values. Height is above the ground, so it differs from the
  altitude above sea level on the primary flight display.

| File | Contents |
|---|---|
| `fly.py` | Runs on the PC: AZOS, the copy to the Pi, the tunnel |
| `pi_copilot.py` | Runs on the Pi: plan, deliver, divert, phone page server |
| `panel.html` | The phone page |
| `azos_link.py` | WebSocket client for the simulator, standard library only |
| `gauges.c`, `pi_screen.py` | Gauges drawn into the Linux framebuffer. Compiled on the Pi; text without a compiler |
| `cockpit.py`, `panel_link.py` | The Arduino panel, on the Pi's USB port or the PC's |
| `nano/panel/panel.ino`, `nano/flash_nano.py` | The Arduino program, and a tool that writes it from the Pi |
| `wiring/` | The wire list, its checker and the 3D wiring guide |

## Wiring

`wiring/wires.js` is the only wire list. The checker compares it with the pins in `panel.ino`, and the
3D guide is drawn from it:

```
cd wiring
node check.mjs
python build.py        # writes cockpit_panel_wiring.html
```

![The finished panel](../../docs/images/pi-copilot-panel.jpg)

If the LCD is lit but empty, turn the potentiometer slowly over its whole range.

## Tests

```
python test_flights.py                  # 21 flights against real simulators, about 25 minutes
python test_flights.py delivery storm   # only these
python test_joystick.py                 # take over by hand, and give back
```

Do not run the same case twice at the same time: both copies use the same ports.
