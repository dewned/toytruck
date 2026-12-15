# gp7car_ble – ESP32-S3 Bluetooth remote for GP7WCAR toys

ESP-IDF firmware that connects to two Bluetooth LE toys (HiGoGo app) and drives them from text commands on the USB serial console.

- Dump truck: `GP7WCAR_1305AA972E08` (works best; current focus)
- Excavator: `GP7WCAR_1305AA28922B`

## Build / flash

`export.ps1` in the IDF folder is broken on this machine. Activate ESP-IDF v6.1.1 in PowerShell with the EIM profile:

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

## Next goal

Control the truck's path with a camera. The approach has not been decided yet: which camera, where image processing runs (ESP32 or PC), and how a PC would send commands. The console's line commands, such as `fwd 300`, can be driven by a PC program over COM6.
