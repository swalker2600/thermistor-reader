"""Draws the thermistor reader wiring diagram with schemdraw.

usage: python3 wiring.py out.svg
"""
import sys
import schemdraw
import schemdraw.elements as elm

H = 11.0          # height of the three boards, so facing pins line up
GAP = 6.0         # space between boards for the wire labels and the regulator

# (ADS1256 pin, D1 mini pin, wire label), top to bottom
SPI = [
    ("5V", "VBUS (5V)", ""),
    ("GND", "GND", ""),
    ("SCLK", "GPIO14", "SCK"),
    ("DIN", "GPIO13", "MOSI"),
    ("DOUT", "GPIO12", "MISO"),
    ("DRDY", "GPIO16", "data ready"),
    ("CS", "GPIO15", "chip select"),
    ("PDWN", "3V3", "keep high"),
]
# (D1 mini pin, OLED pin), top to bottom
I2C = [("3V3", "VCC"), ("GND", "GND"), ("GPIO4", "SDA"), ("GPIO5", "SCL")]

ADS_LEFT = ["VREF*", "AIN0", "AIN1", "AIN2", "AIN3", "AIN4", "AIN5", "AIN6", "AIN7", "GND"]


def pins(names, side, prefix):
    # IcPin lists run bottom to top; reverse so the first name is at the top
    return [elm.IcPin(name=n, anchorname=f"{prefix}{i}", side=side)
            for i, n in reversed(list(enumerate(names)))]


def draw(out):
    with schemdraw.Drawing(file=out, show=False, transparent=False, margin=1.5) as d:
        d.config(fontsize=11, unit=2.0, bgcolor="white")

        ads = elm.Ic(pins=pins([a for a, _, _ in SPI], "right", "r") + pins(ADS_LEFT, "left", "l"),
                     size=(5, H), edgepadH=0.6).label("ADS1256\nmodule\n(LC Tech)", loc="center", fontsize=13)
        d.add(ads)

        mcu = elm.Ic(pins=pins([m for _, m, _ in SPI], "left", "l") + pins([m for m, _ in I2C], "right", "r"),
                     size=(5, H), edgepadH=0.6).at((ads.r0[0] + GAP, ads.r0[1])).anchor("l0") \
            .label("Wemos\nD1 mini v4\n(ESP8266)", loc="center", fontsize=13)
        d.add(mcu)

        oled = elm.Ic(pins=pins([o for _, o in I2C], "left", "l"), size=(3.5, H), edgepadH=0.6) \
            .at((mcu.r0[0] + GAP - 1, mcu.r0[1])).anchor("l0") \
            .label("SH1106\n128x64\nI2C OLED", loc="center", fontsize=13)
        d.add(oled)

        for i, (_, _, lbl) in enumerate(SPI):
            d.add(elm.Line().at(getattr(ads, f"r{i}")).to(getattr(mcu, f"l{i}"))
                  .label(lbl, loc="top", fontsize=9))

        # Mini560 buck converter: XT60 in, 5 V out to both the ADS1256 module and the D1 mini
        v5, gnd_line = ads.r0, ads.r1
        mid = v5[0] + GAP / 2
        reg = elm.Ic(pins=[elm.IcPin(name="OUT−", side="bottom", anchorname="om"),
                           elm.IcPin(name="OUT+", side="bottom", anchorname="op"),
                           elm.IcPin(name="IN−", side="left", anchorname="im"),
                           elm.IcPin(name="IN+", side="left", anchorname="ip")],
                     size=(3.6, 3.0), pinspacing=1.4) \
            .at((mid + 0.4, v5[1] + 3.6)).anchor("center") \
            .label("Mini560 5 V buck", loc="top", fontsize=11)
        d.add(reg)
        d.add(elm.Line().at(reg.op).to((reg.op[0], v5[1])))
        d.add(elm.Dot().at((reg.op[0], v5[1])))
        d.add(elm.Line().at(reg.om).to((reg.om[0], gnd_line[1])))
        d.add(elm.Dot().at((reg.om[0], gnd_line[1])))
        for anchor, name in (("ip", "+"), ("im", "−")):
            p = getattr(reg, anchor)
            d.add(elm.Line().at(p).left(1.6))
            d.add(elm.Dot(open=True))
            d.add(elm.Label().label(f"XT60 {name}", loc="left", halign="right", fontsize=10))
        d.add(elm.Label().at((reg.ip[0] - 2.6, reg.ip[1] + 0.5))
              .label("6–20 V in", loc="top", halign="center", fontsize=10))
        for i in range(len(I2C)):
            d.add(elm.Line().at(getattr(mcu, f"r{i}")).to(getattr(oled, f"l{i}")))

        # One thermistor divider, on AIN0. AIN1 to AIN7 are wired the same way.
        vref, ain0, gnd = ads.l0, ads.l1, ads.l9
        x = vref[0] - 3.0
        d.add(elm.Line().at(vref).to((x, vref[1])))
        d.add(elm.Dot().at((x, vref[1])))
        d.add(elm.Resistor().endpoints((x, vref[1]), (x, ain0[1])).label("39kΩ 1%", loc="bottom"))
        d.add(elm.Dot().at((x, ain0[1])))
        d.add(elm.Line().at((x, ain0[1])).to(ain0))
        d.add(elm.Thermistor().at((x, ain0[1])).down(3.0).label("NTC\n10kΩ\nB3950", loc="bottom"))
        d.add(elm.Line().down(0.3))
        d.add(elm.Ground())
        d.add(elm.Line().at(gnd).left(0.8))
        d.add(elm.Ground())
        d.add(elm.Label().at((x + 1.2, vref[1] + 0.5))
              .label("2.5 V from ADR03 (U1) pin 6", loc="top", halign="center", fontsize=10))
        d.add(elm.Label().at((ads.l5[0] - 0.4, ads.l5[1]))
              .label("AIN1–AIN7: same divider\nas AIN0, one per channel", loc="left", halign="right", fontsize=10))

        bb = d.get_bbox()
        cx = (bb.xmin + bb.xmax) / 2
        d.add(elm.Label().at((cx, bb.ymax + 0.8))
              .label("8-channel thermistor reader: Wemos D1 mini + ADS1256", fontsize=15))
        d.add(elm.Label().at((cx, bb.ymin - 0.9)).label(
            "* VREF is not on the module's header: solder a wire to pin 6 of the ADR03 reference (U1).\n"
            "Each thermistor goes between its AIN pin and the GND pin beside it.\n"
            "The Mini560 powers both the ADS1256 module and the D1 mini from 5 V. The module makes its own 3.3 V for SPI.\n"
            "All grounds are common.",
            fontsize=10))


if __name__ == "__main__":
    draw(sys.argv[1])
