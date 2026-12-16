# gp7car_ble – ESP32-S3 Bluetooth remote for GP7WCAR toys

ESP-IDF firmware that connects to two Bluetooth LE toys (HiGoGo app) and drives them from text commands on the USB serial console.

- Dump truck: `GP7WCAR_1305AA972E08` (works best; current focus)
- Excavator: `GP7WCAR_1305AA28922B`

## Build / flash

`export.ps1` in the IDF folder is broken on this machine. In VS Code, open the **ESP-IDF** terminal profile (from the dropdown next to +): it loads the environment and works despite the execution policy. In a plain PowerShell window, run `Set-ExecutionPolicy -Scope Process Bypass`, then activate ESP-IDF v6.1.1 with the EIM profile:

```
. C:\Espressif\tools\Microsoft.v6.1.1.PowerShell_profile.ps1
idf.py build
idf.py -p COM6 flash monitor
```

Board: ESP32-S3 DevKitC-1U (external antenna on U.FL), console = native USB port, COM6. Console input uses the USB-Serial-JTAG driver (`usb_serial_jtag_read_bytes`).

## Protocol (verified on both toys)

Service FFF0: FFF2 = write (commands), FFF1 = notify (toy never sent anything so far). Characteristic layout is fixed: service at handles 12..17, FFF1 value 14, its CCCD 15, FFF2 value 17.

Frame: `5A 6B 02 00 04 02 b6 b7 b8 sum`, where sum = low byte of the sum of all previous bytes.

| b6 b7 b8 | Truck | Excavator |
|---|---|---|
| 01 00 00 | neutral (stop) | neutral |
| 01 01 01 | forward | forward |
| 01 02 02 | reverse | reverse |
| 01 04 03 | left | left |
| 01 08 04 | right | right |
| 01 10 05 | – | dig (bucket) |
| 01 40 07 | – | rotate right |
| 04 10 00 | demo | – |
| 08 20 00 | bed down | rotate left |
| 10 40 00 | bed up | rotate right |

- Drive group (b6 = 01): each bit of b7 is one function; b8 is ignored. Bits 20 and 80 do nothing.
- The app sends a command on press and neutral on release. The toy keeps moving until neutral arrives, so every timed command must end with neutral (the firmware does this).
- The toy acknowledges each write slowly. Wait for the acknowledgement before sending the next write (`write_wait`), or the NimBLE queue fills up (error 6) and writes are dropped.

## Hard-won lessons

- The board's Bluetooth reception is weak: about 25 dB below an iPhone at 20 cm. The excavator only connects reliably when it is upside down right above the board. The truck is more forgiving. Keep the toys close. TX power is set to +20 dBm in sdkconfig.
- The excavator ignores a GATT request sent while another one is pending. Connection setup is strictly sequential: MTU exchange → service discovery → known handle layout (skips characteristic discovery, which stalls on weak links).
- A watchdog restarts the scan after 30 s without a working link. The `reset` command restarts the board (the RST button resets it too, but idf.py monitor may not reconnect).
- Settled, don't redo: there is no "sound/music off" command over Bluetooth (the user dropped this goal), and the excavator cannot "empty bucket" over Bluetooth (all free bits tested). The nRF24 sniffer in ../nrf24_sniff was a dead end: the toys' physical remote uses an unidentified 2.4 GHz chip.

## Files

- `main/main.c` – the firmware (commands: fwd back left right bedup beddown demo dig rotleft rotright [ms], n, frame, meter, target, dc, reset, help)
- `extras/relay_and_search_tools_main.c` – the research version, not compiled: BLE relay that sits between the phone app and the toy and logs the app's commands, plus frame sweeps. Swap it in as main.c if a new toy's commands need decoding.

## Camera control (PC side, `tools/`)

Chosen approach: an overhead Microsoft LifeCam Studio on the PC, image processing in Python with OpenCV, and commands sent as console lines (`fwd 200`) over COM6. Open COM6 with DTR and RTS off so the ESP32 is not reset. COM6 and the camera can each be open in only one program at a time: close `idf.py monitor` and any open tracker window first.

Setup: `py -3.13 -m venv .venv` then `.venv\Scripts\python.exe -m pip install -r tools\requirements.txt`.

- `tools/make_marker.py` → `tools/aruco_markers.pdf`: ArUco markers, DICT_4X4_50. ID 0 = truck, ID 1 = excavator. The truck's marker is on the cab, with the marker's top edge toward the front.
- `tools/track.py`: live tracking window. Heading 0° = toward the image's right edge, 90° = toward its top.
- `tools/calibrate.py`: measures each command's movement while keeping the truck inside the box. The results are in `tools/calib.csv`.
- `tools/drive_to.py`: click points in the camera window and the truck drives through them in order. Points along the way need only be passed within 40 px; the last one within 25 px. Right click clears the path, `l` loops it, Space stops and Enter continues. `--path "x,y x,y ..." --headless` runs it without a window, for tests. A 5-point square in the box took 23–25 pulses. For each point, It turns on the spot until it faces the point, then drives with short pulses and corrects between them, reversing when the point is behind. It stops if the marker is lost or the board reports a problem. `--target x,y --headless` runs it without a window, for tests. Near the target it reverses whenever that needs the smaller turn.
- `tools/pulse_model.py`: learns from every pulse how far it went (per fwd/back pulse length) and how fast the truck turns (left/right), then saves it to `tools/pulse_model.json`, which is not in git. Delete that file to start again from the calibration values. Pulses are chosen so the expected travel plus half its spread does not overshoot. In 7 test drives the truck arrived within 10–24 px (1–2 cm) in 3–7 steps, without overshooting. A single pulse still varies a lot: 200 ms fwd moved 76–142 px. Turns are slower than calibrate.py measured: left about 62°/s, right about 38°/s, and an 800 ms right turn varied from 23° to 48°. A drive pulse that goes more than 2.5 times as far as expected is logged as an OUTLIER and not learned. Once, 80 ms went 177 px instead of 34.
- Why short pulses vary: the firmware starts the neutral timer when it sends the drive command, but the neutral can only go out after the toy acknowledges that command (`car_write_wait` waits for `writes_pending == 0`). With slow acknowledgements or resends, a 60–100 ms pulse can last several times longer. That would also make the worst-case box check (1.3 px/ms) too optimistic. Ideas for a fix: time the pulse from the acknowledgement, or test whether FFF2 accepts write-without-response.

Camera lessons:
- Use exposure −8 (about 4 ms), set manually. Automatic exposure picks long exposures that blur the moving truck: 0 of 74 frames found against 71 of 74 at −8. A shorter exposure needs good room light.
- The LifeCam takes about 20 frames to apply a new exposure, so discard the first 30 frames after opening it.
- The marker is small, about 27 px wide at 1280×720 from the current height. At full speed (about 14 px per frame), motion blur still loses it. Short pulses keep the speed low.
- The truck now drives in a matte cardboard box. It is better than the glossy plastic lid (glare) or the carpet (dark). The box limits for the marker centre are set in pixels at the top of `calibrate.py`.

Truck movement (measured, 2 runs each):
- `left`/`right` turn on the spot (tank steering) and move the truck under 1 cm. 150/300/600 ms gives about +14/+23/+46° turning left and −10/−21/−33° turning right; right turns are slower.
- 100 ms of `fwd`/`back` moves the truck 3–6 cm and 200 ms moves it 12–17 cm; acceleration and coasting make distance grow faster than time. Each forward pulse turns the truck about 2° left, and each back pulse about 2° right.
- Forward or back combined with a turn bit (b7 = 05, 09, 06, 0A, sent as raw frames) drives slow, gentle curves.
- The board currently runs the research firmware (`extras/`). It accepts the same `fwd`/`back`/`left`/`right [ms]` and `n` commands as `main/main.c`.
