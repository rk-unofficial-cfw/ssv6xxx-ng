# ssv6xxx-ng — Linux driver for the SSV6051 SDIO Wi-Fi chip

> **Warning — this driver was written with the help of a large language model
> (LLM).** It is not a vendor-supported product and carries no warranty: read
> the code and verify it on your own hardware before relying on it, especially
> where it programs the radio (regulatory limits, TX power, calibration).

Out-of-tree Linux driver for the **SSV6xxx / SSV6051** 2.4 GHz SDIO Wi-Fi chip
found on Rockchip RK322x / RK3128 TV boxes and similar ARM boards.

It is a **mac80211 soft-MAC** driver in **station (infrastructure) mode**:
the kernel handles the 802.11 stack, the chip handles the radio, the hardware
crypto engine and TX aggregation.

## Hardware

| Item | Value |
|---|---|
| Chip | SSV6051 (SSV6xxx family), SDIO 2.0 interface, 1x1 2.4 GHz |
| Revisions | SSV6051Q (Q, Q step 1 and step 2), SSV6051Z, SSV6051P — detected at runtime from the chip identity in the efuse |
| Firmware | `ssv6051-sw.bin` (V7.6.0, 2017-11-06, ~80 KB), loaded at every interface-up and version-checked |
| Bus | SDIO, one function, interrupt on DAT1 |

## Features

* **802.11b/g/n**, 2.4 GHz channels 1–14, HT20 single stream (MCS0–7, long and
  short guard interval), PHY rate up to 72 Mbit/s. Measured throughput is in the
  order of tens of Mbit/s (≈18 Mbit/s uplink on an RK322x).
* **WPA2-PSK / WPA-PSK / open networks** through `wpa_supplicant`; CCMP and
  TKIP. Received data frames are decrypted **in hardware** by the chip's
  security engine, so the CPU does not pay for RX crypto; transmit crypto stays
  in software (mac80211).
* **A-MPDU TX aggregation** and one RX block-ack session (64-frame window),
  rate control by mac80211 `minstrel_ht`.
* **TX power control**: `iw dev wlan0 set txpower` works, the regulatory domain
  is respected, and channels the regdomain disables are refused by the driver
  itself instead of only by the stack.
* **Suspend/resume**: the interface is taken down and brought back up around a
  system suspend.

## Requirements

* A Linux kernel with `mac80211`, `cfg80211` and MMC/SDIO support, and the
  kernel build tree for it.
* A board whose device tree describes the SDIO slot properly:
  `non-removable`, `cap-sdio-irq`, an `mmc-pwrseq` node for the chip's power
  sequence, and a `max-frequency` the wiring tolerates. The driver never touches
  the bus clock or the board power — that belongs to the MMC stack.
* The firmware image `ssv6051-sw.bin`, installed as
  `/lib/firmware/ssv6051-sw.bin`.

## Build

The driver is a normal out-of-tree kbuild module:

```bash
make                          # builds ssv6xxx-ng.ko against the running kernel
make KDIR=/path/to/build-tree # ...or against another kernel build tree
make -f Makefile.test test    # userspace unit tests (util.c, rate.c)
```

`make clean` removes the artefacts. `make install` installs the module into the
kernel tree it was built against.

## Install and use

```bash
sudo cp ssv6xxx-ng.ko /lib/modules/$(uname -r)/extra/
sudo cp ssv6051-sw.bin /lib/firmware/
sudo depmod -a

# load
sudo modprobe ssv6xxx-ng
ip link                     # wlan0 appears

# associate with WPA2
wpa_passphrase MyNetwork MyPassphrase | sudo tee /etc/wpa_supplicant.conf
sudo wpa_supplicant -i wlan0 -c /etc/wpa_supplicant.conf -B
sudo dhcpcd wlan0
```

On a board with a blank efuse, pass the address explicitly:
`modprobe ssv6xxx-ng mac=02:11:22:33:44:55`.

## Module parameters

All of them are set at load time (`modprobe ssv6xxx-ng param=value`), except
`regs_trace`, which is also writable at runtime through
`/sys/module/ssv6xxx_ng/parameters/`.

| Parameter | Default | Meaning |
|---|---|---|
| `firmware_name` | `ssv6051-sw.bin` | image passed to `request_firmware()` |
| `mac` | *(efuse)* | MAC address override, `aa:bb:cc:dd:ee:ff`; a malformed address is refused at load |
| `crystal_type` | `24` | crystal frequency in MHz: 24, 26 or 40 |
| `volt_regulator` | `1` | board regulator: `0` = DCDC, `1` = LDO |
| `def_chan` | `6` | channel the chip is tuned to at probe, before the first real channel change |
| `tx_max_eirp_dbm` | `18` | EIRP the module radiates at TX gain level 0 (conducted power + antenna gain, a datasheet estimate). Declared to cfg80211 and used as the anchor of the power scale |
| `tx_gain_gn` | `0` | table row for 11g/n (`0` = chip default); can only make the output quieter than the regulatory level, one step ≈ 0.5 dB |
| `tx_gain_b` | `0` | same, for 11b |
| `tx_id_threshold` | `63` | frames a single TX drain round may hand to the chip before waiting for the firmware to free space. Lowering it under loss hurts throughput |
| `max_aggr_num` | `24` | MPDUs per A-MPDU. Lower means less per-aggregate overhead but room for fewer aggregates in flight |
| `tx_burst_pages` | `64` | page budget of one drain round (`0` = unlimited). The default keeps one round at one maximum-size aggregate, which is what the firmware tolerates |
| `ampdu` | `1` | A-MPDU TX aggregation and RX block-ack. A **TX-side** knob: with `0` the peer still aggregates and receive throughput collapses |
| `hw_decrypt` | `1` | hardware decryption of received CCMP/TKIP data frames; `0` moves RX crypto back to software |
| `regs_trace` | `0` | trace every register access at debug level. Off by default because one of those accesses is on the frame path |

## Diagnostics

With nothing enabled, `dmesg` shows seven lines per load → up → down cycle
(chip identity and revision, efuse contents, MAC address and where it came
from, PHY/TX-power setup, firmware version and checksum, the interface-up
result, the interface-down channel). That is usually enough to tell a board
problem from a driver problem.

Deeper tracing is dynamic debug, one switch for the whole driver:

```bash
echo 'module ssv6xxx_ng +p' | sudo tee /proc/dynamic_debug/control
```

Counters (SDIO requests and bytes, frames, bus errors, A-MPDU outcomes, time
spent in each work item) are in debugfs, read-only:

```bash
sudo cat /sys/kernel/debug/ieee80211/phy0/stats
```

## License

GPL-2.0-or-later.

Copyright (c) 2026 ilmich
