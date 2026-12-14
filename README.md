# thermistor-reader

An 8-channel temperature monitor for 10 kΩ NTC thermistors. A Wemos D1 mini (ESP8266) reads them through a 24-bit ADS1256 ADC. It shows all eight on a 1.3" OLED and serves them over Wi-Fi as a web page and as JSON, so other devices on the network, such as a PID controller, can read them directly.

Part of the [Vortex Cooler](https://github.com/swalker2600/vortex-cooler) project.

![license](https://img.shields.io/badge/license-GPLv3-blue)

| | |
|---|---|
| ![Finished monitor](images/photo-front.jpg) | ![Inside the enclosure](images/photo-inside.jpg) |
| **Finished monitor** showing channels 0 to 6 and channel 7 unplugged. | **Inside**: D1 mini and OLED in the lid, ADS1256 and the divider board in the base. |
| ![ADS1256 module](images/photo-ads1256-front.jpg) | ![ADS1256 module, back](images/photo-ads1256-back.jpg) |
| **LC Tech ADS1256 module.** | **Back of the module** with the pin names. Each AIN has its own GND pin. |
| ![VREF wire on ADR03 pin 6](images/photo-ads1256-vref-tap.jpg) | ![Divider board](images/photo-divider-board.jpg) |
| **VREF tap**: a wire soldered to pin 6 of the ADR03 reference (U1). | **Divider board**: eight 39 kΩ resistors and a header for each thermistor. |
| ![Thermistor in a brass tee](images/photo-probe.jpg) | |
| **A thermistor sealed into a brass tee** in a coolant line. | |

## How it works

Each channel is a voltage divider: VREF → 39 kΩ → AINx → NTC → GND. The 2.5 V VREF comes from the module's own ADR03 reference. Because the ADC measures against that same reference, the reading is ratiometric and the reference voltage cancels out:

R<sub>NTC</sub> = 39 kΩ × code / (2²² − code)

The sketch turns that resistance into a temperature with the Beta equation. The 39 kΩ resistors put the divider's best resolution below 0 °C. The ADC's input buffer is on, so the divider's source resistance doesn't load the reading.

Each channel is oversampled. The ADC takes 12 back-to-back conversions at 60 SPS and averages them. That 200 ms window cancels both 50 Hz and 60 Hz mains hum. A full scan of all eight channels takes about 1.7 s.

## Wiring

![Wiring diagram](images/wiring.svg)

The diagram is drawn by [`tools/wiring.py`](tools/wiring.py) (`python3 tools/wiring.py images/wiring.svg`, needs schemdraw).

VREF isn't on the module's header. Solder a thin wire to pin 6 of U1 (the ADR03) and check that it reads about 2.50 V with the module powered. Hold it down with Kapton tape or hot glue so a tug can't lift the pad. Run it to the top of all eight 39 kΩ resistors.

Power comes in through the XT60 on the back and goes to a Mini560 buck converter (5 V version). Its 5 V output feeds both the ADS1256 module's 5V pin and the D1 mini's VBUS pin, so neither board powers the other. The module's onboard regulator makes 3.3 V for the SPI side, so it connects straight to the D1 mini. The ADS1256 needs its 5 V for the analog side, and the ADR03 needs about 4.5 V or more to make 2.5 V.

The Mini560's 5 V version is usually rated for 7 to 20 V in. It needs about 1.5 to 2 V of headroom above its output. It works at 6 V here because the whole circuit draws well under half an amp, but use 7 V or more for margin. Stay under 20 V.

### Pins

The D1 mini v4 clone is labelled with GPIO numbers, so they're used here.

| ADS1256 | D1 mini | Notes |
|---|---|---|
| 5V | VBUS (5 V) | Both fed from the Mini560 5 V output |
| GND | GND | |
| SCLK | GPIO14 | Hardware SPI clock |
| DIN | GPIO13 | Hardware SPI MOSI |
| DOUT | GPIO12 | Hardware SPI MISO |
| CS | GPIO15 | |
| DRDY | GPIO16 | Polled |
| PDWN | 3V3 | Or GPIO2, if you set `PIN_ADS_PDWN = 2` |

| SH1106 | D1 mini |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO4 |
| SCL | GPIO5 |

GPIO0, GPIO2 and GPIO15 are boot strapping pins. GPIO15 must be low at boot. The D1 mini pulls it down and the ADS1256's CS input doesn't drive it, so it's safe there. DRDY is an output from the ADC, so it goes on GPIO16, which isn't a boot pin.

## Enclosure

The case is a hinged box made with [HDHingeBox](https://github.com/swalker2600/HDHingeBox), with magnet closure, a window for the 1.3" OLED, an XT60 power inlet and cable holes on the back, and standoffs in the base.

| | |
|---|---|
| ![Closed](images/render-closed.png) | ![Print layout](images/render-print.png) |
| Closed | Laid out for printing |

- [`scad/thermistor-reader.scad`](scad/thermistor-reader.scad) is the OpenSCAD source. It needs HDHingeBox in your OpenSCAD library folder.
- [`stl/thermistor-reader.stl`](stl/thermistor-reader.stl) is ready to print.

## Parts

- Wemos D1 mini v4 (ESP8266)
- LC Technology ADS1256 module
- SH1106 1.3" 128x64 I2C OLED
- 8 × 39 kΩ 1% resistors
- 8 × 10 kΩ NTC thermistors (B 3950)
- Mini560 buck converter, 5 V output version
- XT60 male connector and a 7 to 20 V supply
- Small perfboard and 2-pin headers for the thermistors
- 4 × 6 mm magnets and M3 screws for the hinges (see HDHingeBox)

## Software

The sketch is in [`arduino/thermistor-reader`](arduino/thermistor-reader).

1. Install the ESP8266 board package in the Arduino IDE.
2. Install **U8g2** from the Library Manager.
3. Copy `secrets.h.example` to `secrets.h` and fill in your Wi-Fi network.
4. At the top of the sketch, check the static IP. The default is `192.168.8.51` (gateway and DNS `192.168.8.1`); set `USE_STATIC_IP` to 0 for DHCP. Also set the thermistor B value, each 39 kΩ resistor's measured value, and any per-channel offsets.
5. Select **LOLIN(WEMOS) D1 R2 & mini** and upload.

`ADS_DRATE` and `OVERSAMPLE` trade noise against scan time, and a table in the sketch lists good pairs. `FILTER_ALPHA` adds smoothing on top: 1.0 turns it off.

The serial monitor (115200 baud) prints the ADC's registers at boot. Then for each scan it prints the scan number, the time it took, the effective samples per second, and the eight temperatures:

```
scan 94  1.682 s  57.1 SPS: 22.64 22.06 22.18 22.24 22.48 22.25 22.23 open
```

## Using it

The OLED shows channels 0 to 3 in the left column and 4 to 7 in the right. `OPEN` means no thermistor, `SHRT` a short, and `ERR` an ADC fault. A blinking dot in the top right corner means Wi-Fi is down. The sketch keeps reconnecting until it's back.

| Endpoint | Returns |
|---|---|
| `GET /` | Web page with live readings and a graph of all channels |
| `GET /api/temps` | JSON with every channel |
| `GET /api/temp?ch=N` | One channel's temperature in °C as plain text, or `nan` |
| `GET /api/history` | The graph's history: one point per channel every 5 s, oldest first, `null` where there was no reading |
| `GET /chart.umd.js` | Chart.js, served from the device's flash |

The web page graphs every channel with [Chart.js](https://www.chartjs.org). The device keeps the last 50 minutes (600 points at 5 s, set by `HISTORY_POINTS` and `HISTORY_INTERVAL_S`), so the graph is full as soon as the page opens. Chart.js is stored gzipped in `chart_js.h` and served by the device itself, so the page works on a network with no internet. To update Chart.js, run `tools/embed_chartjs.py chart.umd.js` with a new build from `https://cdn.jsdelivr.net/npm/chart.js@4/dist/chart.umd.js`. Click a channel in the legend to hide or show it.

The device also answers at `http://thermistors.local` where mDNS works. Example `/api/temps` output:

```json
{"device":"thermistors","uptime_s":312,"oversample":12,"scan":389,"rssi":-58,"channels":[
 {"ch":0,"name":"T0 CT","temp_c":-12.347,"ohms":66669.8,"raw":2646294,"status":"ok","age_ms":412},
 ...]}
```

`status` is `ok`, `open`, `short`, `nodata` or `adc_error`. When it isn't `ok`, `temp_c` is `null`. Check `age_ms` to make sure a reading is fresh.

## License

GPL v3. See [LICENSE](LICENSE).
