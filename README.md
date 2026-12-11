# PS4 Adaptive Fan Control (Standalone Payload for GoldHEN / elfldr)

A standalone, lightweight PS4 fan controller payload (**`ps4-fan-control.elf`** & **`ps4-fan-control.bin`**) extracted from **MaxHEN**, designed to run cleanly alongside **GoldHEN**.

## Features
- **True 28-byte `/dev/icc_fan` `GET-modify-SET` Syscon Servo:** Preserves Sony's internal Syscon PID/ramp bytes instead of turning the fan into an aggressive 0% ↔ 100% switch.
- **Smooth Adaptive Curve:** EMA temperature filtering + `dT/dt` thermal velocity prediction + 4-zone adaptive bands + 2°C hysteresis + acoustic slew-rate limiter (no jet-engine pulsing).
- **Built-In Web UI (`http://<PS4_IP>:9095/`):** Adjust Target Temp (`45°C–85°C`), switch between **Adaptive / Fixed / Stock Sony (79°C)**, or pick **Silent / Balanced / Cool** presets from your phone or PC browser.
- **Persistent Config:** Automatically saves settings to `/data/ps4_fan.cfg`.
- **Single-Instance Guard:** Re-sending the payload notifies cleanly without spawning duplicate daemons.

## Usage with GoldHEN
1. Download **`ps4-fan-control.bin`** (or **`ps4-fan-control.elf`**) from [Releases](https://github.com/EzioRamesha/ps4-fan-control/releases).
2. Enable **BinLoader Server (:9090)** in GoldHEN Settings (or copy to `/data/payloads/` for GoldHEN's Payload Menu).
3. Send `ps4-fan-control.bin` to port `9090` (or `ps4-fan-control.elf` to `9021`).
4. A PS4 notification confirms it is active and shows your WebUI URL: `http://<PS4_IP>:9095/`.

## Credits
- **EzioRamesha** ([MaxHEN](https://github.com/EzioRamesha/MaxHEN))
- **ItsJokerZz** ([nexHEN](https://github.com/ItsJokerZz/nexHEN))
- **ps4-payload-dev** ([ps4-payload-sdk](https://github.com/ps4-payload-dev/sdk))
- **SiSTRo** ([GoldHEN](https://github.com/GoldHEN/GoldHEN))
