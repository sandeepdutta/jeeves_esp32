# Jeeves Commander

Firmware for the **Jeeves Commander**, a handheld robot controller built on the
**lcdwiki 4.0" ESP32-32E display module** (E32R40T / E32N40T) with an INMP441
mic, a thumb joystick and two push buttons. It takes over from the M5StickC
Plus2.

Two apps share the flash:

| App | Folder | Slot | Purpose |
|-----|--------|------|---------|
| **Robot control** | `apps/robot` | ota_0 | Boots by default. Joystick → `cmd_vel`, voice commands, status. |
| **Test & bring-up** | `apps/bringup` | ota_1 | One tab per peripheral; used when a Commander is built or tested. |

Both use the drivers in `components/jeeves_board`.

Module docs: <https://www.lcdwiki.com/4.0inch_ESP32-32E_Display>

## Hardware

| Part      | Detail |
|-----------|--------|
| MCU       | **ESP32-D0WD-V3** (original ESP32, not an S3), 240 MHz dual core, 4 MB flash, no PSRAM |
| LCD       | ST7796S 320x480, SPI (HSPI): SCLK 14, MOSI 13, MISO 12, CS 15, DC 2, RST = EN, backlight 27 (active high, PWM) |
| Touch     | XPT2046 resistive, same SPI bus: CS 33, IRQ 36 (not used, polled) |
| Audio     | DAC GPIO26 to FM8002E amplifier, amp enable GPIO4 (**low = on**) |
| RGB LED   | R 22, G 16, B 17 (common anode, low = on). The firmware turns it off. |
| Battery   | ADC IO34 |
| microSD   | CS 5, MOSI 23, SCLK 18, MISO 19. **Not used**: the bus pins go to the mic (see below) |
| Expansion | I2C header 25 / 32, SPI header 21 / 18 / 19 / 23, 2-pin header 35 / 39 (input only). See [Expansion wiring](#expansion-wiring) |

All pins are in [components/jeeves_board/board.h](components/jeeves_board/board.h).

## Build and flash

The project uses ESP-IDF 6.1, the same toolchain as `m5stick`. Build and flash
with the script, which puts each app in its own slot:

```sh
cd /workspaces/commander
tools/flash_all.sh            # both apps (default port /dev/ttyUSB0)
tools/flash_all.sh robot      # robot app only: ota_0, plus bootloader,
                              # partition table and otadata (robot boots next)
tools/flash_all.sh bringup    # test app only: ota_1, nothing else touched
idf.py -C apps/robot -p /dev/ttyUSB0 monitor
```

**Don't run `idf.py flash` in `apps/bringup`:** idf.py always writes the first
app slot, so it would overwrite the robot app. In `apps/robot` it's fine.

Each app has its own `build/` and `sdkconfig`, generated from the shared
`sdkconfig.defaults`. Wi-Fi credentials go in the git-ignored
`sdkconfig.local` (one file, used by both apps). Copy
`sdkconfig.local.example`, fill it in, then delete `apps/*/sdkconfig` so the
builds pick the values up. After changing a `Kconfig.projbuild`, run
`idf.py -C apps/<app> reconfigure`.

### Flash layout (`partitions.csv`)

| Partition | Offset | Size | Contents |
|-----------|--------|------|----------|
| nvs | 0x9000 | 24 KB | touch calibration, Wi-Fi (same place as before the split, so both survived) |
| otadata | 0xf000 | 8 KB | which app boots next |
| phy_init | 0x11000 | 4 KB | radio calibration |
| ota_0 | 0x20000 | 1.875 MB | robot app |
| ota_1 | 0x200000 | 1.875 MB | test & bring-up app |

Each app is about 1.27 MB, so each slot has about 600 KB spare.

### Switching apps

- **Robot → test app:** long-press the *Test & bring-up app* button on the
  robot screen, or hold **button 2** (top) at power-on. The power-on route
  works even if the robot app's screen is broken.
- **Test app → robot:** *Back to robot control app* on the Info tab, or any
  reset or power cycle. The test app is a one-session visit: as soon as it
  starts it points the next boot back at the robot app.
- **Deep sleep** wakes back into whichever app was running.

Apps are found by the project name in each image (`jeeves_robot`,
`jeeves_bringup`), not by slot position. The boot log lists both slots.

On the first build the component manager downloads `esp_lcd_st7796`,
`esp_lcd_touch_xpt2046`, `esp_lvgl_port` and LVGL 9.

## Robot control app

The joystick drives the robot over **micro-ROS**: node `jeeves_commander`
publishes `geometry_msgs/TwistStamped` (ROS 2 Jazzy convention; stamp = robot clock via agent time sync, frame `base_link`, `COMMANDER_CMD_VEL_FRAME`) on **`/cmd_vel`** at 20 Hz, best effort
(stick up = forward `linear.x`, stick right = turn right, negative
`angular.z`, ROS REP 103; 0.25 m/s and 0.375 rad/s at full stick (`TELEOP_MAX_LIN` / `_ANG` in teleop.h), progressive in between: an expo curve: `COMMANDER_STICK_EXPO` 70 % for forward/back gives 24 % at half stick, `COMMANDER_STICK_EXPO_TURN` 90 % for turning gives 16 %), **only
while the stick is pushed**. On release it sends 5 zero messages (250 ms)
and goes quiet. The robot should stop on its own if messages stop
mid-drive (a ~0.5 s command timeout in the base or `twist_mux`), since a
Wi-Fi drop means the zeros never arrive. The screen shows the
values being sent (with centre bars, left), the link state (waiting for Wi-Fi / discovering agent /
connected with the agent IP) in the top bar, voice status (right), the
Wi-Fi signal icon with the IP and the battery in the top bar, and **Home**,
**Locations** and **Status** buttons along the bottom that switch pages.

### Status and Locations pages

Agreed with the robot side (jeeves_diagnostics and the jeeves_gui
web_server); the Commander uses 2 of its 4 micro-ROS publishers and 3 of
its 4 subscriptions.

- **Status:** the robot's 8 status lights, the same as its web GUI, in
  the same order (Camera Back, Camera Front, Localization, Wheels, ToF
  Sensors, Battery, YOLO, Navigation). From `/jeeves_diagnostics/led_set`
  (`jeeves_msgs/LedSetMsg`, one message per light on change, all 8 again
  when a subscriber joins). Green / yellow / red as the GUI; grey while
  the link is down.
- **Locations:** the robot's saved places, 4 per page, with previous /
  next and "Page 1 of 3 - 11 places". From `/jeeves_gui/locations`
  (`std_msgs/String`, names joined by newlines, on change and every 2 s).
  A press publishes `go <name>` on `/jeeves_gui/command`, which runs the
  same code as the web GUI's location button; **Cancel** publishes
  `cancel`. The header shows the GUI status line from `/jeeves_gui/status`;
  the button of the place being driven to is blue, and Cancel is green
  while a task runs.
- **Task tones:** when that status line changes from running
  (`Going to …`, `Follow me: …`, `Task in progress`) to a result:
  `Task succeeded` plays the success tone, `Task aborted` the failure
  tone, `Follow me ended: …` a neutral two-note tone, `Task cancelled`
  nothing. Results seen at connect or in the 2 s resend stay silent.
  Covers Commander, web GUI and voice tasks alike.
- **Memory:** the robot app runs with about 30 kB of free heap. Pages
  only redraw widgets whose value changed, the LVGL buffers are 20 lines,
  the Wi-Fi buffers are trimmed (sdkconfig.defaults), and the app logs
  free heap and task stacks every 10 s. Running short showed up as a
  garbled screen, a lost agent and WPA3 logins failing (reason 202).

### Voice (push-to-talk)

Hold **button 2** (top) to talk, release to send. The protocol is
[tcp_voice_protocol.md](tcp_voice_protocol.md) (v1): one TCP connection per
utterance to port 8886 (`COMMANDER_VOICE_PORT`) on the robot, START / AUDIO /
END frames out, one RESULT (status, heard, reply) back. The robot's IP is the
micro-ROS agent's, found by discovery (see below), so nothing needs
configuring; `COMMANDER_VOICE_HOST` overrides it. Pressing before any agent
has been found shows "Robot not found yet".

Sounds: a short tick when the utterance has been sent, the **heard** chime
(hopeful, rising G–B–D–A) when the RESULT says it was a command (status 0),
the **pardon** chime (a questioning dip and upward slide) for "not a
command" or "no speech" (status 1, 2), a low buzz when the robot can't be
reached. **Success** and **failure**
chimes exist (`audio_play_cue`) but aren't triggered yet.

- Audio: 16 kHz s16le mono, top 16 of the mic's 24 bits, 120 Hz rumble
  high-pass, nothing else (no low-pass, gain or compression).
- Capture starts at the press into a 1 s buffer while connecting, so the
  first word isn't lost. Presses under 0.3 s are cancelled silently; 30 s
  is the limit; RESULT is awaited for 15 s.
- Screen: *Listening* with a mic level bar → *Thinking* → the result for
  6 s (heard text and reply, *Didn't catch that*, or the robot's error),
  or *Robot not reachable* / *Connection lost* / *No answer from robot*.
- Test without the robot's voice node: run
  `python3 tools/voice_test_server.py` (the spec's reference server) on any
  machine the voice host points at; it saves `utt_NN.wav` and answers
  *Protocol OK*. Verified on the robot: 2.2 s and 1.8 s utterances, nothing
  dropped, RESULT within 30 ms.

### micro-ROS

- **Library:** the shared `/workspaces/micro_ros_espidf_component`
  submodule (the jazzy fork, `sandeepdutta/micro_ros_espidf_component`),
  also used by `base_esp32`. The sources are shared; each app gets its own
  build in `micro_ros_build/` beside it, so here it is built for the ESP32
  with the UDP transport set in `apps/robot/app-colcon.meta`, while
  `base_esp32` keeps its ESP32-S3 serial build. Only the robot app includes
  it (+60 KB).
- **First build:** the first `idf.py build` of the robot app runs colcon to
  build `apps/robot/micro_ros_build/libmicroros.a` (about 2 minutes if
  `micro_ros_dev` and `micro_ros_src/src` are already there; otherwise it
  clones about 30 repos first). It survives `idf.py fullclean`. Changing
  `app-colcon.meta` rebuilds it on the next build;
  `idf.py -C apps/robot clean-microros` removes it.
- **Agent:** UDP, found by **discovery**. The robot runs its agent on UDP
  **8887** (8888 is the old M5Stick audio bridge) with discovery on:
  `ros2 run micro_ros_agent micro_ros_agent udp4 --port 8887 --discovery 7400`.
  The Commander multicasts a GET_INFO to 239.255.0.2:7400 and the agent
  answers once per network interface (loopback, Docker, USB, LAN); only the
  address on the Commander's own Wi-Fi subnet is used. If no agent answers,
  `CONFIG_MICRO_ROS_AGENT_IP` / `_PORT` in `sdkconfig.local` are tried
  instead (leave the IP empty for discovery only). The agent must be
  reachable from the Wi-Fi network: not a NAT-only VM or container address
  (a Parallels VM needs **Bridged** networking; a Docker agent needs
  `--net=host`, which also lets the multicast through).
  One agent serves any number of UDP clients; `base_esp32` uses serial, so
  it needs its own serial agent alongside.
- **Link handling** (`ros_link.c`): waits for a Wi-Fi IP, discovers the
  agent (about 1 s), pings it, then
  opens the session. While connected it pings every second; three misses
  end the session and it starts looking again, so stopping and restarting
  the agent needs no reset (it is discovered again, so it may also move to a
  new IP). Verified: connects about 1.5 s after the Wi-Fi IP,
  `/cmd_vel` follows the stick.

## Test & bring-up app

1. **First boot: touch calibration.** Tap and hold the centre of 4 crosses (3 for
   the fit, 1 to check it). The calibration is saved in NVS. To redo it, hold
   **BOOT** while you reset the board, or use *Touch > Calibrate*.
2. A three-note **start-up chime** (C–G–E) confirms the speaker works.
3. Test UI with four tabs:
   - **Screen**: Red, Green and Blue swatches (checks colour order), a
     full-screen colour test (R, G, B, white, black, grey ramp: tap to step
     through), a backlight slider, and a rotation selector (0/90/180/270).
   - **Touch**: draw with your finger, with live raw ADC values, pressure and
     screen coordinates.
   - **Sound**: volume, a 100 Hz–5 kHz tone slider, 1 kHz beep, a
     100 Hz–8 kHz sweep, scale, melody, white noise, the five chime cues
     (start-up, heard, pardon, success, failure) and stop.
   - **Info**: chip, heap, uptime, IO34 battery-pin voltage and touch
     calibration coefficients.

## Configuration (`idf.py menuconfig` > *Commander*)

| Option | Default | Notes |
|--------|---------|-------|
| LCD SPI clock | 40 MHz | IO_MUX pins, so up to 80 MHz. Lower it if pixels look corrupted. |
| Mirror X / Y, invert | X on | Change these if the image is mirrored or the colours are inverted |
| Default rotation | 90 (landscape, 480x320) | Can also be changed at run time on the Screen tab |
| Audio sample rate | 22050 Hz | The ESP32 DAC DMA clock can't go below about 19.6 kHz |
| Speaker amplitude ceiling | 35 % | See the power note below |
| Auto-sleep | 5 min | Deep sleep after this long without a touch. 0 = never. |
| Sleep battery check | 30 min | Timer wake interval for battery checks in deep sleep. 0 = off. |
| Low battery | 3400 mV | Below this, sleep checks stop and a warning shows on the next wake. |

## Wi-Fi

The board joins the network set in `sdkconfig.local` at boot. The Info tab
shows the SSID, IP address and signal, or the reconnect count and the last
disconnect reason.

Two limits keep it from browning out the board on USB power:

- **On USB power alone, Wi-Fi must start before the backlight turns on.**
  The radio's start-up surge plus the backlight put the board into a
  POWERON reset loop. With the LiPo connected this is no longer needed: the
  screen lights about 1.3 s after reset and Wi-Fi starts right after
  (6 reboots, no brown-out). For a board without a battery, turn on
  `COMMANDER_WIFI_BEFORE_BACKLIGHT`, which keeps the screen dark for about
  2 s while Wi-Fi starts. If auto-start is turned off
  (`COMMANDER_WIFI_AUTOSTART`), the Info tab's **Connect Wi-Fi** button
  dims the backlight while the radio starts.
- **Transmit power is capped at 14 dBm** (`CONFIG_ESP_PHY_MAX_WIFI_TX_POWER`,
  default 20). The cap alone didn't stop the resets, but it lowers the current
  peaks. 14 dBm booted cleanly 3 out of 3 times; raise it further only with a
  stronger supply.

Connection settings (`wifi.c`), tuned for a network with two access points
broadcasting the same SSID:

- Scan all channels and join the strongest access point, rather than the
  first one found.
- WPA3 key exchange allows H2E with hunt-and-peck as fallback. A
  zero-initialised config left it on hunt-and-peck only, and the first
  handshake timed out (reason 204).

With these settings, connect time dropped from 24–30 s to 5–16 s.

## Speaker and USB power (measured)

On USB power with no battery, driving the speaker hard **browns out the whole
board**. The USB-serial chip drops off too, and the ESP32 comes back with a
`POWERON_RESET`. Bench results with the backlight at 80–100 %:

- 1 kHz sine: 40 % of DAC full scale OK, 50 % resets
- 300 Hz at 35 % OK, 100 Hz at 35 % resets (bass draws the most current)

So the firmware:

- caps output at `COMMANDER_AUDIO_MAX_AMPLITUDE` (35 %). UI volume 0–100 %
  maps into that range.
- runs all audio through a 250 Hz high-pass filter. The speaker can't
  reproduce bass anyway.
- turns the amplifier on only while sound is playing.

The worst case (100 % backlight, 100 % volume, 100 Hz tone, full sweep, noise)
is stable with these limits. With a LiPo connected or a stronger 5 V supply you
can probably raise the ceiling.

## Sleep

The board has no software power-off. The lowest state is deep sleep.

Button 1 (bottom) is the power button, since BOOT is inside the case.

- **Go to sleep:** hold button 1 (or BOOT) for 1.5 s, tap *Sleep* on the
  test app's Info tab, or leave the board unused for the auto-sleep time
  (touches, stick movement and button presses all count as use).
- **Wake up:** press button 1 or BOOT. Waking restarts the firmware; the
  test app's Info tab shows "woke from sleep". The press that woke the board
  is ignored until released, so it can't send it straight back to sleep.
- **Battery watch while asleep:** every 30 minutes the timer wakes the chip,
  which reads the battery first thing in `power_early_init()`, with the sleep
  pin holds still in place (screen, backlight, amp and radio stay off), and
  sleeps again about 0.7 s after waking. Readings are kept in RTC memory; on
  the next button wake a box shows time asleep, number of checks and the
  battery before and after. Below 3.40 V the checks stop, only a button
  wakes the board, and the wake shows a red *Battery low, charge now*.
  Tested with a 1-minute interval; the low-battery path hasn't been tested
  on a really low battery yet.
- **Switched off before sleeping:** Wi-Fi, the amp (GPIO4 held high), the
  backlight (GPIO27 held low), the LCD controller (DISPOFF, SLPIN) and the
  red LED.
- **Green LED glows faintly in sleep:** GPIO16/17 (green/blue) are on the
  ESP32's VDD_SDIO rail, which deep sleep always switches off, so the pins
  can't be held high and the LED leaks current into the unpowered pad.
  Software can't fix this. Removing the green LED or its resistor stops
  the leak. The XPT2046 is put in power-down.
- **No wake on touch:** the touch IRQ line (IO36) never read high with the
  panel released, so it can't be used as a wake source. IO36 has no
  internal pull-up and the board seems to lack an external one; a
  10–100 kΩ resistor from IO36 to 3.3 V would probably fix it.
- **Still drawing from the battery:** the voltage regulator's quiescent
  current and the IO34 battery divider. Measure the sleep current with a
  meter in series with the battery; a few mA means the regulator dominates.
  For a true off, add a switch in the battery lead.

## Expansion wiring

Mic and joystick each get their own connectors, so their cables never share a
plug. The microSD card isn't used, which frees its bus pins on the SPI header.
With two buttons, the mic and the joystick, every free pin is used.

### Pin summary

| Part | Pins | Header | Wakes from sleep |
|------|------|--------|------------------|
| INMP441 mic | SCK IO18, WS IO19, SD IO23 | SPI | — |
| Joystick axes | VRx IO35, VRy IO39 | 2-pin | — |
| Joystick switch | IO32 | I2C | Can (RTC pin) |
| Button 1 | IO25 | I2C | Can (RTC pin) |
| Button 2 | IO21 | SPI | No |
| BOOT (on board) | IO0 | — | Yes (used now) |

Buttons and the joystick switch connect between the pin and GND; the firmware
enables the internal pull-ups. Mic and joystick run on **3.3 V**.

Deep sleep has two wake triggers: ext0 (one pin) and ext1 (several pins, but
on the original ESP32 only "all low" or "any high", which doesn't suit
active-low buttons). BOOT uses ext0 and **button 1 uses ext1** ("all low"
on a single pin, RTC pull-up kept powered in sleep). A wake button held
when sleep starts gets up to 3 s to be released; if it isn't, the board
sleeps 10 s on a timer instead.

### Microphone (INMP441) → SPI header

| INMP441 | Board | Notes |
|---------|-------|-------|
| SCK     | IO18  | I2S1 bit clock |
| WS      | IO19  | I2S1 word select |
| SD      | IO23  | I2S1 data in |
| L/R     | GND   | Left channel |
| VDD     | 3.3 V | The SPI header has no power pins. Use the serial header if it carries 3.3 V, otherwise splice from the I2C header |
| GND     | GND   | |

**Status: working.** The Mic tab shows level bars for both I2S slots and
has Record 3 s / Play. The serial log prints the levels every second.

- I2S1, 16 kHz, 32-bit stereo slots; the firmware uses whichever slot
  carries a signal. With this wiring the mic answers on the **second
  (right) slot**: the original ESP32 swaps the slot order.
- Recordings: optional 120 Hz high-pass (switch on the Mic tab, default
  on), 4th-order 3.4 kHz low-pass, then decimated to 8 kHz, 16-bit
  (3 s = 48 kB, allocated on the first take). Full scale maps to full
  scale, so a take only clips if the mic does.
- Playback is peak-normalised, but the boost is capped at what a take
  peaking at −20 dBFS would get (`PCM_NORM_FLOOR_DBFS` in `audio.c`).
  Speech (peaks −11 to −22 dBFS) plays at full level; a silent take stays
  near silent instead of turning room noise into a loud hiss. It is then
  compressed (-20 dB threshold, 3:1,
  120 ms release) so speech uses more of the DAC. Even so, with the 35 %
  ceiling speech averages only ~3 DAC steps (about 5-bit resolution):
  expect a gritty, small sound. TPDF dither was tried and removed, it
  added an obvious hiss. Clean audio would need an I2S amp (e.g. MAX98357A).
- The low byte of each 32-bit word reads `FF`: the INMP441 tri-states SD
  after its 24 data bits and the line floats high. The firmware drops those
  bits. A 100 kΩ pull-down on SD (datasheet) would tidy it.
- After each take the log prints a "take health" line: I2S overflows,
  blocks skipped for no signal, and sudden large sample jumps. All three
  should be 0; anything else points at a loose mic wire. Loose wiring
  shows as "no signal" with raw words reading `ffffffff` in both slots.
- Noise floor, quiet room with the air conditioner running: about −50 dBFS
  RMS unfiltered (swinging −40 to −66) and a steady −72 dBFS through the
  120 Hz high-pass. The excess was air-conditioner rumble below 120 Hz;
  −72 dBFS is about 48 dB SPL of room noise (spec self-noise: −87 dBFS).

The speaker's DAC stream uses I2S0, so the mic goes on **I2S1**. Mic data
stays off IO36/IO39: on the ESP32 those pins glitch low whenever the ADC runs.

### Joystick (KY-023 style, potentiometer) → 2-pin header + I2C header

| Joystick | Board  | Header |
|----------|--------|--------|
| VRx      | IO35   | 2-pin (ADC1_CH7) |
| VRy      | IO39   | 2-pin (ADC1_CH3) |
| SW       | IO32   | I2C (internal pull-up) |
| +5V      | **3.3 V** | I2C. Power the stick from 3.3 V, **never 5 V** |
| GND      | GND    | I2C |

**Status: working.** The Joy tab shows a dot that follows the stick (red
while pressed), raw and centred readings, the 8-way direction and a
Re-centre button. The serial log prints a line on every direction or button
change and once a second.

- The stick is mounted rotated and reversed: relative to the landscape
  screen, the pot on IO35 moves with **up/down** and the one on IO39 with
  **left/right**, both backwards. `SWAP_XY`, `INVERT_X` and `INVERT_Y` in
  `joystick.c` are all set to match.
- The centre is captured at boot, so leave the stick alone while it starts.
  Measured centre: IO35 ≈ 1736, IO39 ≈ 1857 raw; both axes reach 0–4095.
- 10 % dead zone; a direction is reported past 50 % deflection. The usable
  range per side starts at a guess and widens to what the stick reaches.
- The switch is debounced (3 polls at 50 Hz).
- ADC1 is shared with the battery reading through `adc1.c`, behind a mutex.

The "+5V" pin is only a label. A potentiometer joystick outputs a fraction of
its supply, so on 3.3 V the axes span 0–3.3 V and rest near 1.65 V. Powered
from 5 V, the axis outputs would exceed the ESP32's 3.6 V absolute maximum.
The axes use ADC1 because ADC2 is unavailable while Wi-Fi is on.

### Buttons

**Status: working.** The Btn tab shows each button (red while pressed),
its press count, bounce count and live pin level; the serial log prints
every press and release. Polled every 10 ms, debounced over 30 ms; no
bounces were seen in testing. With a 4-leg tactile switch, wire
diagonally opposite legs: same-side legs are joined inside, which shorts
the pin to GND permanently.

| Button   | Board        | Header | Notes |
|----------|--------------|--------|-------|
| Button 1 | IO25 to GND  | I2C    | Internal pull-up. Wakes the board from deep sleep. |
| Button 2 | IO21 to GND  | SPI    | Internal pull-up. Can't wake the board, so give it an awake-only function. |

### Before wiring

Use a multimeter to confirm which pins on the I2C and serial headers carry
3.3 V and GND. The lcdwiki page doesn't document the header power pins.

### Other notes

- Battery: the IO34 divider ratio isn't documented. The Info tab and serial
  log (every 10 s) assume 1:2. A LiPo read 3.99–4.05 V with that ratio,
  and 4.12–4.13 V while charging on USB, which is plausible, but confirm
  it with a multimeter (still to do).
- Battery indicator: top right of every screen, icon plus percentage from
  a single-cell LiPo curve (3.3 V = 0 %, 4.2 V = 100 %). Green at 50 % and
  up, yellow 20–49 %, red below 20 %, with 3 % hysteresis; updated every
  5 s and smoothed. While charging it reads 5–10 % high (charge voltage
  sits above resting voltage); the board gives no charging signal.

## Layout

```
partitions.csv          two app slots (see Flash layout)
sdkconfig.defaults      shared by both apps; sdkconfig.local adds Wi-Fi
tools/flash_all.sh      build + flash each app into its slot
tools/voice_test_server.py  reference voice server (from tcp_voice_protocol.md)
tcp_voice_protocol.md   voice protocol v1 (Commander ↔ robot)
components/jeeves_board/
  board.h               pin map
  jeeves_board.c/h      common start-up for every app, sleep report box
  appswitch.c/h         find, select and boot the other app
  battery_indicator.c/h top-right battery icon (green / yellow / red)
  wifi_icon.c/h         Wi-Fi signal icon: arcs lit by RSSI
  logo.c/h              the HR logo drawn with LVGL shapes, any scale
  display.c/h           SPI bus, ST7796 panel, XPT2046, backlight PWM, LVGL port
  touch_cal.c/h         3-point affine touch calibration (NVS), calibration screen
  audio.c/h             DAC streaming task: tones, sweeps, notes, noise, PCM
  battery.c/h           IO34 battery reading
  wifi.c/h              Wi-Fi station: connect, retry, status
  power.c/h             deep sleep: power button, auto-sleep, wake, battery watch
  mic.c/h               INMP441 on I2S1: levels, slot detection, 3 s record
  adc1.c/h              shared ADC1 (battery, joystick), calibrated, mutex
  joystick.c/h          joystick axes and switch: centre, dead zone, 8-way direction
  buttons.c/h           two push buttons: debounce, press and bounce counts
  Kconfig.projbuild     the Commander menu
apps/robot/main/
  main.c                start-up, button 2 → test app
  robot_ui.c/h          robot control screen
  teleop.c/h            joystick → cmd_vel at 20 Hz
  ros_link.c/h          micro-ROS session: agent discovery + ping, /cmd_vel publisher
  voice.c/h             push-to-talk on button 2, voice protocol v1 over TCP
  Kconfig.projbuild     voice host and port
apps/robot/app-colcon.meta  micro-ROS build options (UDP transport)
apps/robot/micro_ros_build/  this app's micro-ROS build (git-ignored)
apps/bringup/main/
  main.c                start-up, next boot → robot app
  ui.c/h                test tabs
```
