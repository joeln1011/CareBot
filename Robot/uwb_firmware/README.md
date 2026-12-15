# CareBot UWB firmware (PlatformIO)

This firmware is for the Makerfabs ESP32 UWB Pro (ESP32 + DW1000). All four boards run the same code. The PlatformIO build environment you flash decides each board's role:

| Env | Role |
|---|---|
| `anchor1`, `anchor2` | Wall anchors at known positions (`anchor3` is optional) |
| `tag_robot` | Rides on the robot. Prints `R,<anchor>,<metres>,<dBm>` over USB to the Pi |
| `tag_patient` | Worn by the patient. Sends the same lines over Wi-Fi (UDP port 4210) to the robot |

## Flash

1. Install PlatformIO (VS Code extension or `pip install platformio`).
2. Before flashing `tag_patient`, put your Wi-Fi name and password in `src/wifi_config.h`.
3. Flash one board per role:
   ```
   pio run -e anchor1 -t upload
   pio run -e anchor2 -t upload
   pio run -e tag_robot -t upload
   pio run -e tag_patient -t upload
   ```
4. Check a board with `pio device monitor` (115200 baud).

## Files

- `src/main.cpp`: anchor and tag logic.
- `src/wifi_config.h`: Wi-Fi settings for the patient tag only.
- `lib/DW1000`: the DW1000 library, with the CareBot changes listed in `lib/DW1000/SOURCE.txt`.

The robot turns these distances into a position in `uwb.py` (CareBot-MDS) and in `uwb_pi.py` (setup tools). Small distance errors are corrected there, not in the firmware.
