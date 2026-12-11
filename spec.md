# ssv6xxx-ng - implemented driver specification

Status of the new mac80211 soft-MAC driver in `ssv6xxx-ng/`: what runs, in what
order, and where it deliberately departs from the vendor driver in
`reference/ssv6xxx/`. Kept up to date with the code; see `todo.md` for what is
*not* implemented.

Scope of this drop: **station (infrastructure) mode only**, 2.4 GHz channels
1–14, 11b/g legacy and 802.11n HT20 single stream (MCS0–7, LGI + SGI20, no
greenfield), **A-MPDU TX aggregation and one RX block-ack session** (gated by
the `ampdu` parameter, §5.7), **hardware decryption of received data frames**
CCMP/TKIP (gated by `hw_decrypt`, §5.8; TX stays mac80211 software), rate
control by mac80211 `minstrel_ht`.

## 1. Build

| Item | Value |
|---|---|
| Module | `ssv6xxx-ng.ko`, kbuild via `ssv6xxx-ng/Makefile` |
| Objects | `main sdio hci firmware init efuse tx rx ampdu sec util rate ssv6051q_p1 ssv6051q_p2 ssv6051z ssv6051p phy_tables` |
| Headers | `util.h` (pure: vendor constants, firmware/efuse/A-MPDU arithmetic), `rate.h` (pure: rate index spaces, rate mapping, header length, frame timing), `ssv6xxx_ng.h` (core), `local_defs.h` (vendor `ssv_cfg.h`/`drv_comm.h` equivalents), `ops.h`, `phy_tables.h`, `{sdio,hci,firmware,init,efuse,tx,rx,ampdu,sec}.h` |
| Vendor headers | `regs/ssv6200_reg.h`, `regs/ssv6200_aux.h`, `regs/ssv6200_common.h`, `regs/ssv6200_configuration.h`, `regs/cabrio.h` — copies of `reference/ssv6xxx/include/`, with two additive local changes (see §7) |
| No `.cfg`/`genconf.sh` | every runtime knob is a module parameter (§3) |
| Tests | `ssv6xxx-ng/Makefile.test` → `tests/test_util` (host gcc, `util.c` + `rate.c`) |
| Post-build gate | `ssv6xxx-ng/check_writable.sh` (run by `./build.sh check`) |

`CONFIG_SSV_CABRIO_E` is pinned to 1 in `util.h` before the vendor headers are
included: it is the only variant any shipped vendor build compiled (it is set
in both `config.mak` and `platform-config.mak`).

## 2. Init flow: probe → interface up

Every step names the function and file that implements it.

### 2.1 Probe (`sdio.c: ssv6xxx_ng_probe()`)

| # | Step | Function |
|---|---|---|
| 1 | `ieee80211_alloc_hw()` with `sizeof(struct ssv6xxx_ng_dev)`; init mutexes/locks/queues; `sdio_set_drvdata()` | `ssv6xxx_ng_probe()` |
| 2 | Card quirks `MMC_QUIRK_LENIENT_FN0 \| MMC_QUIRK_BLKSZ_FOR_BYTE_MODE`; then one PMU wakeup pulse on `REG_PMU_WAKEUP` (0x01, 10 ms, 0x00) before the function is enabled, **unconditionally**. Deliberate deviation: the vendor probe (`hwif/sdio/sdio.c:1312`) compiles `ssv6xxx_do_sdio_wakeup()` only under `CONFIG_PM` because its PM block lives there, but the pulse is a chip wakeup, and the vendor's own `interface_reset()` sends the same one regardless of the kernel configuration — gating it on `CONFIG_PM` would silently drop a probe step on a `CONFIG_PM=n` build. A failure is only a warning | `ssv6xxx_ng_probe()`, `ssv6xxx_ng_sdio_pmu_wakeup()` |
| 3 | `sdio_enable_func()`, `sdio_set_block_size(128)` | `ssv6xxx_ng_probe()` |
| 4 | Read the data/register I/O windows from FBR 0x00–0x02 / 0x70–0x72 | `ssv6xxx_ng_read_ports()` |
| 5 | Output timing = 3, Fn1 status cleared. No `REG_INT_MASK` write: the vendor writes raw 0xff (all sources masked) at this point, but nothing can assert before ->start (chip in reset during the download, `sdio_claim_irq()` only in `hci_start()`, which programs the real mask right after the claim); writing the enabled mask 0xff through the ng wrapper would instead clear the register (1 = masked) and enable every source — the opposite of the vendor's intent | `ssv6xxx_ng_probe()` → `ssv6xxx_ng_sdio_writeb()` |
| 6 | Allocate the three physically contiguous buffers (SDIO DMA 2 KiB, firmware bounce 32 KiB, RX frame 8 KiB) and the per-device copies of the four patched PHY/RF tables (§7.20) | `ssv6xxx_ng_alloc_buffers()`, `ssv6xxx_ng_tables_alloc()` |
| 7 | Chip identity: `ADR_CHIP_ID_3..0` (`LONGSWAP` per word) → 16-char tag; `ADR_IC_TIME_TAG_0/1` → 64-bit tag | `ssv6xxx_ng_read_chip_info()` (in `efuse.c`) |
| 8 | Efuse map: access enable `0xC0000328=0x11`, ID read `0xC2000128`, raw map walk `0xC200012C`/`0xC2000150`, restore `0x1800000a`; decode (every map read is bounds-checked against the length the card returned, `rd16(p, avail)`, so a short map cannot be read past the RX buffer) → chip identity, MAC, r-cal, SAR, crystal offset, TX power 1/2 (kept in `cfg.r_calbration_result`/`sar_result`, the vendor's `ssv_cfg.h` fields); the raw map is `print_hex_dump_debug()`d, i.e. only with dynamic debug on. A blank map is logged at info level | `ssv6xxx_ng_efuse_read()` |
| 9 | Revision ops lookup from the efuse chip identity; unknown → `dev_err` + `-ENODEV`. On success, the two info-level identity lines (`chip:` with the revision, 16-char id and IC tag, then `efuse:` with the decoded fields), §8 | `ssv6xxx_ng_ops_by_identity()` (in `main.c`) |
| 10 | MAC policy, then derive the secondary address; logs the address in use and where it came from at info level | `ssv6xxx_ng_efuse_select_mac()` |
| 11 | Static config from the module parameters (`hw_caps`, `def_chan`, `crystal_type`, `volt_regulator`, TX gain levels) | `ssv6xxx_ng_config_init()` (in `main.c`) |
| 12 | `init_hw` (ends with the info-level `phy:` summary: crystal, regulator, TX gain level and the four `TX_SCALE` bytes of `ADR_TX_GAIN_FACTOR`, `def_chan`): descriptor lengths, `rx_pinfo_pad=4`, `tx_page_available=126`, `tx_page_free=126`, `ampdu_divider=2`; install the revision's `ch_cfg` rows; copy Z's PHY info head; apply the revision RF patch; crystal type, crystal offset, TX gain, regulator patches (all on the device's own copy of the tables, §7.20); write the RF table; `ADR_PHY_EN_1=0`; PLL reset; write the PHY table; bus sanity write/read `0xEAAAAAAA`; GPIO/pin/clock registers; tune `def_chan`; enable the PHY engines | `ssv6xxx_ng_init_hw()` (in `init.c`) |
| 13 | `init_mac`: A-MPDU delimiter CRC auto-check (`ADR_MTX_MISC_EN` bit 5, read back, only with `SSV6200_HW_CAP_AMPDU_TX`), MAC soft reset (bounded 10 000 reads), AIFSN, `ADR_HCI_TX_RX_INFO_SIZE`, MMU/MRX watchdog/ID thresholds, TSF enable, packet buffers for `SSV_RC_MAX_STA` WSIDs (+ the 8×256-byte allocator probe), zero the per-WSID security blocks, `ADR_SCRT_SET` PN ID, PHY info tables 39/39/8 with read-back confirmation, `ADR_INFO_*`, `ADR_GLBLE_SET`, STA MAC/BSSID, trap reasons, WSID0/1, RX flow routes, replay-ignore, decision table (16+9 entries, confirmed), `OP_MODE_STA`, `ADR_SDIO_MASK=0xfffe1fff`, TX low-threshold trigger | `ssv6xxx_ng_init_mac()` (in `init.c`) |
| 14 | Three workqueues: the ordered `d->wq` (`alloc_ordered_workqueue` — every mac80211 delivery runs here one item at a time), the RX read `d->rx_wq` (`WQ_UNBOUND \| WQ_HIGHPRI`, max_active 1 — measured wake-up latency, §5.5) and the TX drain `d->tx_wq` (`WQ_UNBOUND`, max_active 1) — the SDIO-side stages, which overlap the delivery and each other instead of queuing behind either; HCI queues, TX queues, RX stages, A-MPDU state (`ampdu_mutex`, `ampdu_work` unarmed) | `ssv6xxx_ng_hci_alloc()`, `ssv6xxx_ng_tx_alloc()`, `ssv6xxx_ng_rx_alloc()`, `ssv6xxx_ng_ampdu_init()` |
| 15 | Band/rate/HT tables and `ieee80211_register_hw()`, **last**: nothing in userspace can raise the interface before this returns | `ssv6xxx_ng_mac80211_alloc()` (in `main.c`) |

As in the vendor (`ssv6xxx_init_device()`: `ssv6xxx_init_hw()` then
`ssv6xxx_init_mac()`), the radio and the MAC are brought up in probe: the RF and
PHY tables are written, `def_chan` is tuned and the MAC soft reset plus the whole
MAC register state are programmed while the interface does not exist yet. Only
the firmware download waits for `->start`.

Probe is where the part identifies itself, so it emits exactly four info-level
lines and nothing else at that level: `chip:` (revision, 16-char factory id, IC
tag), `efuse:` (MAC and calibration fields as programmed), `mac:` (the address
the interface uses and whether it came from the efuse, the `mac` parameter or the
vendor default) and `phy:` (crystal, regulator, TX gain, `def_chan`). The efuse
line reads `cfg.maddr[0]` after the decode and before `select_mac()`, which is
why it shows the factory address even when a module parameter overrides it. §8
lists the whole set and why it is an exception to the dynamic-debug-only rule.

**`ieee80211_register_hw()` is the last probe step, unlike in the vendor.** It is
what publishes the netdev, so everything that `->start`/`->tx` touch — the three
workqueues, the HCI queues, the TX/RX state, the AC-to-hardware-queue mapping —
must exist before it returns. Registering earlier left a window in which an
`ip link set up` from userspace reached `queue_work()` on a `NULL` `d->wq` and a
descriptor filled from an all-zero `hw_txqid[]`.

The WSID packet buffers belong to the interface instance, not to the device:
`->start` runs `ssv6xxx_ng_deinit_mac()` (which releases the previous set, and
any partial set a failed `init_mac()` left behind) and then `init_mac()` again on
every start, exactly like `ssv6200_start()`. `->stop`/`mac_teardown()` leaves
them alone (the interface it tears down is still programmed against them) and
`->remove` releases the last set. Because `init_mac()` re-runs, the MAC soft
reset and the key-table wipe happen per ifup, and the station slots that survive
an `ieee80211_restart_hw()` are re-programmed with `ssv6xxx_ng_sta_wsid_program()`
right after it.

### 2.2 `->start` (`main.c: ssv6xxx_ng_start()`)

| # | Step | Function |
|---|---|---|
| 1 | `deinit_mac()` (release the previous instance's WSID packet buffers and any partial set) then `init_mac()` **on every start**, as `ssv6200_start()` does: MAC soft reset + full MAC re-programming + fresh WSID packet buffers; the stations that survived a restart get their hardware WSID re-programmed | `ssv6xxx_ng_deinit_mac()`, `ssv6xxx_ng_init_mac()`, `ssv6xxx_ng_sta_wsid_program()` |
| 2 | Firmware download + self-check (3 attempts); on success one info-level line with the image name, the identification it carries (`V7.6.0`, build date/time) and the checksum | `ssv6xxx_ng_fw_download()` (`firmware.c`) |
| 3 | `ADR_TX_SEG == SSV6XXX_NG_FW_VERSION` (16380) version gate; mismatch is fatal | `ssv6xxx_ng_fw_check_version()` |
| 4 | `ADR_PHY_EN_1` macro-engine bit — the vendor's "firmware version OK" step, which it also does before calibrating | `ssv6xxx_ng_reg_set_bits()` |
| 5 | TX power for `hw->conf.power_level` (see §4), so the calibration below is handed the level that is really on the air | `ssv6xxx_ng_apply_tx_power()` |
| 6 | `INIT_CALI` host command: `init_iqk_cfg` (with the TX_SCALE bytes just programmed) + PHY/RF tables, then `msleep(50)`. The only `INIT_CALI` of the session — a later power change just reprograms the register (§4) | `ssv6xxx_ng_do_iq_calib()` |
| 7 | Z/P only: latch `ch_cfg[].ch1_12_value` from the calibrated registers | `ssv6xxx_ng_start()` |
| 8 | Tune the current channel (or `def_chan`), which ends with its own TX power apply for that channel | `ssv6xxx_ng_set_channel()` |
| 9 | HCI start (claim the IRQ, RX + resource-low mask, IRQ trigger), `rf_enable()`, `ieee80211_wake_queues()`, one `schedule_work(rx_work)` to drain the frames queued during `->start`; then the single info-level `ifup: done` line (firmware version, channel, TX power level, bus clock) | `ssv6xxx_ng_hci_start()`, `ssv6xxx_ng_rf_enable()`, `ssv6xxx_ng_rx_queue()` |

A plain `ifdown`/`ifup` therefore re-runs the whole MAC bring-up: `init_mac()`
resets the MAC, zeroes every WSID key block and allocates a fresh set of packet
buffers (the previous set is freed by the preceding `deinit_mac()`), and the
firmware is booted on top of that state — the vendor's order. Two consequences
worth knowing: the WSID registers `ADR_WSID0/1` come back cleared, so the slots
of a restart are re-programmed right after `init_mac()`; and `ADR_BSSID_*` is
written from `d->bssid`, which `mac_teardown()` zeroed, so the station's BSSID
filter is re-armed by mac80211's `bss_info_changed()` when the connection is
re-established.

There is **no host-side watchdog**: see §5.6 and `todo.md`.

### 2.3 `->stop` (`main.c: ssv6xxx_ng_stop()`)

`cancel_delayed_work_sync(ampdu_work)` → stop every station's TIDs and
complete the MPDUs they still hold (window, retry/early queues, half-built
aggregate) → disable the hardware BA block
(`ADR_BA_CTRL = 0`) → `rf_disable` → HCI stop (mask all interrupts — the
register takes the complement, so `hci_stop()` passes 0 and writes 0xff —
release the SDIO IRQ) → `cancel_work_sync(tx_work, rx_work,
rx_deliver_work)` + drain `rx_pending` →
flush the
software and hardware TX queues → clear `vif`, `bssid`, `assoc`, `aid`. This is
`ssv6xxx_ng_mac_teardown()`, also called from `->start` when
`ieee80211_reconfig()` restarts the device without an intervening `->stop`, so
the HCI is never left armed. It does **not** free the WSID packet buffers (the
next `->start` releases and re-allocates them, see §2.1) and it leaves the PHY/RF
state written by `init_hw()` alone: a start/stop cycle re-runs the whole MAC init
but not the RF table. The two callers differ in what happens to the station
slots: `->stop` frees them (the deauth has already run `sta_remove()`), while the
restart path keeps them valid — mac80211 still holds those stations and, for a
station-mode interface, never calls `->sta_add()` again
(`ieee80211_reconfig_stations()` runs for AP/AP_VLAN only). Each slot's
`has_hw_decrypt` is cleared in both cases: the key SRAM is gone with the MAC
state, so the frames go to mac80211's software crypto until `set_key()` runs
again.

Clearing `d->vif` here is what makes a restart survive: `ieee80211_reconfig()`
re-adds running interfaces with `drv_add_interface()` **without** calling
`->remove_interface()` first, and `->add_interface` refuses with `-EOPNOTSUPP`
while `d->vif` is set (`main.c`). Keeping it would trip
`WARN_ON(res)` in `net/mac80211/util.c:2012` and take the interface down on
every `ieee80211_reconfig()`.

`->stop` closes the info-level pair: `ssv6xxx_ng: ifdown: done, channel N`, where
`N` is read from `d->hw_chan` before the teardown (the teardown leaves the radio
where it was and does not report it back). `->remove` and every other teardown
step stay at debug level.

### 2.4 Remove (`sdio.c: ssv6xxx_ng_remove()`)

the debugfs entry (`ssv6xxx_ng_debugfs_exit()`, before the wiphy goes: §7.22) →
`ieee80211_unregister_hw()` (which calls `->stop`) → HCI stop (which
masks every source with a final 0xff register write) → release the
SDIO IRQ → free RX/TX/HCI state → release the WSID packet buffers from
`init_mac()` → free the buffers and the per-device table copies →
`sdio_disable_func()` → `ieee80211_free_hw()`
(the device struct lives inside the hw private area, so it is the last thing
freed). No further `REG_INT_MASK` write: the vendor's raw 0xff at this point
is the state `hci_stop()` has already left behind, and writing the enabled
mask 0xff through the ng wrapper would clear the register instead (1 = masked).

### 2.5 System suspend/resume (`sdio.c`, under `CONFIG_PM`)

`.drv.pm` on the SDIO driver (`ssv6xxx_ng_pm_ops`, built by
`DEFINE_SIMPLE_DEV_PM_OPS` only when the kernel has `CONFIG_PM`), with the
vendor's `ssv6xxx_sdio_suspend()`/`ssv6xxx_sdio_resume()`
(`hwif/sdio/sdio.c:1367`, `:1459`) reduced to what this driver needs. No
WoWLAN, so cfg80211 leaves every interface and `__ieee80211_suspend()` calls
`->stop()`, i.e. `ieee80211_stop_device()`: by the time `.suspend` runs the HCI
is stopped, the SDIO IRQ is released and every work item is cancelled, and the
resume's `ieee80211_reconfig()` calls `->start()` again (§2.2), which re-runs
`init_mac()` and re-downloads the firmware. Nothing is rebuilt in the PM
callbacks.

| Step | Suspend | Resume |
|---|---|---|
| 1 | `ssv6xxx_ng_sdio_trigger_pmu()`: the three RX flows to the trash can, then `SSV6XXX_HOST_CMD_PS` with dummy 0 — the firmware is told the host is going away. Under `drain_mutex` + `rx_mutex`, as `interface_reset()` runs it (§5.1) | `ssv6xxx_ng_sdio_pmu_wakeup()`: the `REG_PMU_WAKEUP` pulse 0x01 – 10 ms – 0x00, under the same two mutexes |
| 2 | `sdio_get_host_pm_caps()`; when `MMC_PM_KEEP_POWER` is advertised, `sdio_set_host_pm_flags(MMC_PM_KEEP_POWER)` keeps the card powered and the firmware resident | if the previous suspend could not keep power, a warning says the chip was reset and `->start()` reloads the firmware |

The `->stop(hw, suspend)` flag is logged (`ifdown: stop (system suspend)`), so a
suspend cycle is visible in `dmesg` without dynamic debug. `MMC_PM_KEEP_POWER`
comes from the device tree (`keep-power-in-suspend`,
`drivers/mmc/core/host.c:374`; `rk322x-tvbox.dtsi:165` sets it) — a host that
does not advertise it power-cycles the card, which is exactly the case §7.30
describes.

## 3. Module parameters

| Parameter | Type | Default | Meaning |
|---|---|---|---|
| `firmware_name` | charp | `ssv6051-sw.bin` | name passed to `request_firmware()` |
| `mac` | charp | NULL | `aa:bb:cc:dd:ee:ff`, overrides the efuse MAC; validated by its own setter (a malformed address is refused at load) and echoed back via sysfs |
| `crystal_type` | uint | 24 | 24/26/40 MHz, selects the `vt_tbl` row |
| `volt_regulator` | uint | 1 | 0 = DCDC, 1 = LDO |
| `def_chan` | uint | 6 | channel programmed by `init_hw()` in probe, before the first `set_channel()` |
| `tx_max_eirp_dbm` | uint | 18 | EIRP in dBm the module radiates at TX gain level 0: declared as every channel's `max_power` **and** the anchor of the dBm→gain-level mapping (§4). A **datasheet estimate**, not a measurement: conducted output plus antenna gain. Clamped to 1-30 (no 2.4 GHz domain allows more, 0 would declare a radio that transmits nothing) with a `pr_warn`. cfg80211 keeps `chan->max_power = min(this, the domain's max_reg_power)`, so the domain still wins; this parameter only stops the driver from overstating the hardware |
| `tx_gain_gn` | uint | 0 | index into `wifi_tx_gain[]` (0 = loudest row, one step ≈ **-0.5 dB**), 0 = chip default. Can only make the power **quieter** than the regulatory level: the driver programs `max(regulatory level, this)` (§4) |
| `tx_gain_b` | uint | 0 | as above for 11b |
| `tx_id_threshold` | uint | 63 | max TX IDs in flight (`ADR_TRX_ID_THRESHOLD`, 8-bit field, clamped 1-127; vendor 63). 19 stalls TCP under loss at MCS 7 where 63/64 sustain 18.1 Mbit/s uplink |
| `max_aggr_num` | uint | 24 | max MPDUs per TX A-MPDU (clamped 1-24; vendor `volatile int max_aggr_num`, a runtime knob there too). Sets the per-TID `agg_num_max` and the aggregation fill limit. With the 64-slot BA window only 64/24 ≈ 2.67 aggregates fit in flight: a third parked aggregate waits for BA completions and increments `ba_win_full` (`flush_early()` refuses to send an aggregate that does not fit the window, vendor parity) — lowering it trades per-aggregate overhead for window room and faster ACK turnaround |
| `tx_burst_pages` | uint | 64 | page budget of a single HCI drain round (0 = unlimited, vendor behaviour). The 2025-11 bidir wedge showed the firmware dying when the drain handed it 2-3 back-to-back ~16 KB aggregates (63 pages each on the 126-page pool). The default caps one round at one max-size aggregate; the remainder waits for the next RESOURCE_LOW/enqueue kick |
| `ampdu` | bool | **true** | A-MPDU TX aggregation and RX BA session; `0` gives no caps (`SSV6200_HW_CAP_AMPDU_TX` **and** `SSV6200_HW_CAP_AMPDU_RX`), no `AMPDU_AGGREGATION`, no sessions in either direction and no delayed work — the driver behaves exactly as before the A-MPDU port. Validated on hardware: aggregates on air, BlockAcks processed, window draining, DHCP completing. **With `0` an aggregating AP still aggregates**: the A-MPDU parameters are part of the association's HT capabilities and mac80211 sends them regardless of the flag, so the peer has no way to learn that this end has no BA agreement; it keeps sending A-MPDUs, the hardware ACKs only the first subframe and the rest is lost (measured 2026-12 on an RK322x: RX ≈1 Mbit/s in 128 KB bursts with whole seconds of no progress, against tens of Mbit/s with `ampdu=1`). The parameter is therefore a **TX-side** A/B knob; a real "no aggregation" receive mode would have to drop 11n from the association (todo.md) |
| `hw_decrypt` | bool | **true** | Hardware decryption of received data frames (CCMP/TKIP, §5.8); `0` gives the pre-offload behaviour (mac80211 software crypto both ways): no `SSV6200_HW_CAP_SECURITY`, no `WSID_OP` host commands, `ADR_RX_FLOW_DATA` without the security engine |
| `regs_trace` | bool | **false** | per-access trace of the register window: `read_reg()`/`write_reg()` log address, value and size at debug level. Writable at runtime (`0644`), unlike the knobs above: it is meant to be flipped with one `echo` mid-session. Off by default because **one of those accesses is on the frame path** — the RX drain reads `ADR_SYSTEM_INFORMATION_REG` (`rx_peek_status()`) once per received frame plus once per drain pass (§5.1, 54 132 snapshots in one measured session) — so this single line rate is what turns dynamic debug into a throughput cliff (§8.3: 33 → 3.7 Mbit/s). Enable it for bring-up and for a stalled drain, where the access rate is low and the sequence of addresses *is* the evidence. Failures log at `dev_err_ratelimited` regardless of this parameter |

Fixed at the RK322x vendor values (not knobs): SDIO block size 128, output
timing 3, ID/page thresholds 63/63/126/126 (the
non-`SSV6200_ECO` branch of `ssv6200.h`), TX low
threshold `0x80000000 | 2<<16 | 63`, generic decision table, hw caps (HT, 2
GHz, SGI20, A-MPDU RX).

MAC resolution order: `mac` parameter → efuse → vendor default
`00:33:33:33:33:33`; the secondary address is always derived with
`addr_increase_copy()`.

## 4. mac80211 capabilities

* `hw->flags`: `IEEE80211_HW_SIGNAL_DBM`, and `IEEE80211_HW_AMPDU_AGGREGATION`
  only when `SSV6200_HW_CAP_AMPDU_RX` is set (i.e. `ampdu=1`).
* `hw->queues = 4`, `max_rates = 4`, `max_rate_tries = 7`,
  `max_listen_interval = 1`,
  `extra_tx_headroom = TXPB_OFFSET + max(sizeof(struct ssv6xxx_ng_skb_info),
  sizeof(struct ssv6xxx_ng_ampdu_hdr))` (the two live at `skb->head` but never
  on the same skb), `max_tx_aggregation_subframes = 64`,
  `max_rx_aggregation_subframes = SSV6XXX_NG_BA_WINDOW` (64: the hardware BA
  bitmap `ADR_BA_SB0/SB1` width and mac80211's HT maximum — `net/mac80211/rx.c`
  warns above it; the vendor clamps nothing, `smac/dev.c` takes
  `params->buf_size` as-is. mac80211 sizes both the aggregate the peer may
  send and its software reorder window from this value, `agg-rx.c:363`, so
  anything below 64 is a self-imposed cap; the previous 16 halved the
  negotiated RX window).
* `interface_modes = BIT(NL80211_IFTYPE_STATION)`; one address.
* 2.4 GHz band, channels 2412–2484 MHz (1–14), the vendor's 12 legacy rates.
  `max_power` is the `tx_max_eirp_dbm` parameter (default 18 dBm, a datasheet
  estimate — conducted output plus antenna gain, §3) patched into the channel
  copy at probe time; the band table itself declares no power. It must be what
  TX gain level 0 really radiates, because cfg80211 turns it into the ceiling
  the rest of the stack works against: `chan->max_power = min(orig_mpwr, the
  regdomain's max_reg_power)` (`net/wireless/reg.c`), and mac80211 derives
  `hw->conf.power_level` from it. Declaring more than the PA delivers would
  just make `iw phy` lie. It is also the anchor of the dBm to gain-level mapping:
  `ssv6xxx_ng_tx_level_for_dbm()` turns the target into an index into
  `wifi_tx_gain[]` (level 0 = this EIRP, one step ≈ −0.5 dB, 14 = quietest) and
  `ssv6xxx_ng_apply_tx_power()` (in `init.c`) rewrites `ADR_TX_GAIN_FACTOR`.
  The target is the minimum of the two values mac80211 itself takes the minimum
  of: `hw->conf.power_level` (channel ceiling + user setting) and the vif's own
  `bss_conf.txpower`. The second one matters because with
  `NL80211_FEATURE_VIF_TXPOWER` (which mac80211 sets) `iw dev wlan0 set txpower`
  updates only the vif level and notifies `BSS_CHANGED_TXPOWER`, deferring
  `hw->conf.power_level` to the next channel change — so power is applied from
  `bss_info_changed()` on that notification too, and `->config` handles
  `IEEE80211_CONF_CHANGE_POWER` for the hw-wide path. A software scan runs one
  `set_channel()` per probe, so a power change arriving meanwhile is left to the
  tuning that closes the scan (`d->scanning`) instead of poking the radio
  between channels. `get_txpower()` reports the last target programmed (nominal,
  from the anchor) so `iw dev info` agrees with the hardware.
  Note `iw` takes **mBm**: `fixed 1500` is 15 dBm; mac80211 refuses anything
  that is not a multiple of 100 with `-EOPNOTSUPP`
  (`net/mac80211/cfg.c:3740`). Level 0 restores the revision default bit-exactly
  (`ops->def_tx_gain`, or the `tx_gain_gn`/`tx_gain_b` rows when set): Z's
  `0x60606060` is not a table row and Q programs 2 for 11b and 5 for 11g/n, so
  the driver rebuilds the value from that baseline instead of assuming one row.
  The two parameters can only make the level quieter (`max(level, param)`).
  Range covered: 14 steps × 0.5 dB = 7 dB below the anchor; below that the
  quietest row is used.
  **`INIT_CALI` is sent once per `->start()` and never at runtime.** Measured
  2026-12-11 on an RK322x: re-sending it on a live link (2.2 KB host command +
  `msleep(50)`) left the radio receiving and barely transmitting — `iw link`
  reported 5602 RX packets against 39 TX with `-32 dBm` signal and no bus error
  anywhere, and DHCP never completed. `->start` applies the level *before*
  `do_iq_calib()`, so the one calibration always carries the level in force;
  a change made afterwards only reprograms the register, and the PHY image is
  updated so the next ifup calibrates for the new power.
* A channel the regulatory domain marks `IEEE80211_CHAN_DISABLED` is **refused
  by the driver**, not only by the stack: `->config` returns `-EINVAL` on a
  `CHANGE_CHANNEL` for such a chandef and `->start` refuses to bring the radio
  up on one (both log `dev_err`). cfg80211 and mac80211 should never ask — with
  `country IT` the 14 is already `(disabled)` in `iw phy` — so this only makes
  the "never radiate there" invariant the driver's own. mac80211 tolerates a
  failing `->config` (`net/mac80211/main.c:202-219`, the `WARN_ON(ret)` is
  commented out), so the refusal cannot wedge the stack.
* `ht_cap`: `SM_PS`, RX STBC one stream, `SGI_20`, no greenfield, no 40 MHz,
  `ampdu_factor = 32K`, `ampdu_density = 8`, `rx_mask[0] = 0xff`,
  `tx_params = TX_DEFINED`, `rx_highest = 72`.
* No `cipher_suites` of its own: mac80211's default set applies. CCMP/TKIP
  received data frames are additionally decrypted by the hardware security
  engine when `hw_decrypt` is on (§5.8); WEP, WAPI and all transmit-side
  crypto stay in mac80211 software.
* Ops implemented: `tx`, `wake_tx_queue` (`ieee80211_handle_wake_tx_queue`),
  `start`, `stop`, `add_interface`, `remove_interface`, `config`,
  `prepare_multicast`, `configure_filter`, `bss_info_changed`, `conf_tx`,
  `sw_scan_start`, `sw_scan_complete`, `sta_add`, `sta_remove`, `set_key`
  (hardware decryption only; always `-EOPNOTSUPP`, §5.8), `get_tsf`,
  `get_txpower` (the last target programmed, so `iw dev info` reflects it),
  `ampdu_action` (always installed; every action whose capability is missing
  returns `-EOPNOTSUPP`), plus the `ieee80211_emulate_*_chanctx` quartet.
* Deliberately absent: `set_tim`, `sta_notify`, `sta_state`,
  `get_survey`, `flush`, real chanctx. System suspend/resume is not a mac80211
  op here: the SDIO device carries it (§2.5), because with no WoWLAN support
  `__ieee80211_suspend()` takes the interface down through `->stop()` and
  resumes it through `->start()`, leaving nothing for `->suspend` to do.

## 5. Data paths

### 5.1 SDIO (`sdio.c`)

| Operation | Implementation |
|---|---|
| register read | CMD53 write the little-endian address to the register window, CMD53 read 4 bytes back |
| register write | one 8-byte CMD53 `{addr, val}` to the register window |
| register block write | `ssv6xxx_ng_write_zero_block()`: the same 8-byte CMD53 per word, but under **one** host claim. Used by `init_mac()` to wipe the 560-byte security block of each WSID (8 × 140 words): one outermost claim is not free (`pm_runtime_get_sync()` on the 0→1 transition, `pm_runtime_put_autosuspend()` on the way back), and since `init_mac()` runs on every `->start` that was 1120 claim/release round trips per ifup. Logging is one line per block at debug level, not per word |
| SRAM write | `0xc0000860 = addr`, `REG_Fn1_STATUS = 2`, CMD53 payload to the data window, `REG_Fn1_STATUS = 0` |
| frame write | `sdio_align_size()` then CMD53 to the data window; `-EILSEQ`/`-ETIMEDOUT` retried once. The transfer moves the *aligned* size, so frames go through `ssv6xxx_ng_bus_write_skb()`: the tailroom is zero-filled to that size and trimmed back afterwards, instead of letting the DMA read up to one block past `skb->data` (the card takes the length from the descriptor and discards the pad). The vendor transfers the aligned size straight from the caller's buffer (`hwif/sdio/sdio.c:727-758`) and only bounces when the pointer is not 4-byte aligned: **that 4-byte bounce (`CONFIG_FW_ALIGNMENT_CHECK`) is deliberately not ported** — mac80211 hands frames over at `2 mod 4`, the driver works on hardware with them, and the bounce would copy every single MPDU (≤2048 bytes in the vendor's `dmaSkb`). Revisit if TX starts returning `-EILSEQ` |
| frame read | peek: the gate and the 2-byte staged length in one atomic 32-bit register read, `ADR_SYSTEM_INFORMATION_REG` (does not consume the staged frame), `ssv6xxx_ng_rx_peek_status()`, `sdio_align_size()`; then `ssv6xxx_ng_bus_read_frame()` CMD53s the aligned size **straight into the caller's buffer** — a freshly allocated skb for data frames, so the SDIO transfer is the only copy. Both inputs - the gate and the staged length - come from **one 32-bit read of
`ADR_SYSTEM_INFORMATION_REG`** through the register window (bits 0-15 length, bit
16 gate): an address write plus a data read, so 2 requests instead of the 3 CMD52s
the vendor spends on `INT_STATUS` plus `CARD_PKT_LEN_0/1` (§5.1 has the measurement
and why the one-CMD53 forms are impossible on this part). Both length bytes are always read: a zero low byte is ambiguous (no staged frame, **or** a frame of exactly 256·k bytes — a conditional second read would stall the queue on those). Frames larger than the RX buffer are consumed into a scratch buffer and discarded (`ssv6xxx_ng_bus_read_discard()`) |
| interrupt | `sdio_claim_irq(ssv6xxx_ng_sdio_isr)` in `hci_start()`, `sdio_release_irq()` in `hci_stop()`. The handler runs in the SDIO IRQ thread (host claimed, SDIO I/O may sleep, as the vendor ISR which drains both sources inline): it reads `REG_INT_STATUS` once and routes the enabled sources — `INT_RX` queues `rx_work`, `RESOURCE_LOW` queues `hci_kick_work` on `d->tx_wq` (the TX drain for resource-starved leftovers; the vendor runs `_do_tx()` inline in the ISR thread, the shipped build has no `ENABLE_WAKE_IO_ISR_WHEN_HCI_ENQUEUE` so there the firmware assert is the only TX kick, while here every `hci_enqueue()` kicks its own drain too). No mac80211 call and no SDIO write in IRQ context. Without the TX routing a latched `RESOURCE_LOW` keeps DAT1 asserted and the ISR re-fires (~30 ms cadence) doing nothing — seen on hardware, 2025. `REG_INT_MASK` writes are cached: an idempotent write (the register already holds the value) is skipped. The resource-low bit is now decided **once** per drain round, in `hci_do_tx()`'s tail: armed when the round leaves frames queued (the firmware then asserts as it frees pages) and masked off when the queues are empty. `hci_work()` no longer re-arms it before draining, which used to cost a second cached write plus a second `hci_mutex` acquisition per TX kick. Arming after the drain is not too late: the firmware's assert is latched in `REG_INT_STATUS` and lands as soon as the mask allows it. The cache is invalidated in `hci_start()` (after a firmware download the Fn1 registers may have been reset) and in `interface_reset()`, both under `hci_mutex` like every other accessor. Like the vendor, the HCI-level `int_mask` bookkeeping counts **enabled** bits; the complement (register bit 1 = masked) is applied exactly once, in `ssv6xxx_ng_irq_mask_to_reg()`, so HCI-level writers pass `d->int_mask`, not `~d->int_mask` as the vendor's `ssv_hci.c` does into its `irq_setmask` (a first fix removed a double complement that inverted the mask written at `hci_start()`: RX/RESOURCE_LOW ended up masked and everything else enabled) |
| interface reset | vendor `interface_reset` (`ssv6xxx_sdio_reset()`, ported verbatim): the three RX flows to `M_ENG_MACRX\|(M_ENG_TRASH_CAN<<4)`, then `SSV6XXX_HOST_CMD_PS` (dummy 0), then the PMU wakeup (`REG_PMU_WAKEUP` 1, 10 ms, 0); used by probe (as the vendor does). The firmware-hung recovery that also called it was removed (todo.md) |
| bus clock | never set by the driver: the SDIO stack owns it (DT `max-frequency` / mmc host config, §7.25); `ssv6xxx_ng_bus_clock()` only reads `host->ios.clock` back for the `ifup: done` line |

**Per-request accounting.** The five transfer counters in `stats` (`cmd52`,
`cmd53_reg`, `cmd53_sram`, `cmd53_tx`, `cmd53_rx`) count the **requests the mmc
core is asked to emit**, not semantic operations: `read_reg()` adds two (the
address write and the data read are two CMD53s), `write_reg()` and each word of
`write_zero_block()` one, an SRAM payload one, a frame one, and a frame write
that is retried one more per attempt. Their sum is the `sdio_req` line, the
quantity `/proc/interrupts` counts and the one a frame's cost is made of: three
requests per RX frame (the snapshot's register access, two CMD53s, plus the
payload) plus the ISR's own status read, and four per TX drain round
(`ADR_TX_ID_ALL_INFO` and `_INFO2`, two CMD53s each). No transfer of this driver
splits into more than one request - the largest is a 32 KiB firmware block, 256
blocks of 128, under the 511-block cap of IO_RW_EXTENDED - which is what makes
the counters comparable with the interrupt count. Every byte access goes through the counted
primitive (`ssv6xxx_ng_sdio_readb_nc()`); the RX snapshot used to call
`sdio_readb()` directly, which bypassed the accounting and made every drain look
three requests cheaper than it was. The two CMD52s of the probe-time PMU wakeup stay outside, on
purpose: they belong to probe, not to the running interface.

**The RX snapshot, and where the requests go.** Measured 2026-12 on an
RK322x with `iperf3 -R` (50 MHz bus): the byte path this replaced cost 218 µs of
stage 1 per frame, of which the payload was 65 µs (1625 bytes at 25 MB/s) and the
remaining ~153 µs was 4.35 requests at ~35 µs of round trip each. Three of those
were the snapshot: `INT_STATUS` at 0x08 and the two `CARD_PKT_LEN` bytes at
0x10/0x11, each a separate CMD52 — **70 % of every request the driver issued**.
They are 8 bytes apart, so a single-transfer form would have been one 10-byte
CMD53 over 0x08..0x11, not the "4 bytes at 0x08" an earlier plan assumed; that
would not reach the length at all. No CMD53 form works on those registers. Four shapes were measured on an RK322x,
each validated against the byte path:

| shape | result |
|---|---|
| 10 bytes at 0x08, incrementing (`sdio_memcpy_fromio`) | `-ETIMEDOUT` (-110) |
| 10 bytes at 0x08, fixed address (`sdio_readsb`) | `-ETIMEDOUT` (-110) |
| 2 bytes at 0x10, incrementing | `-ETIMEDOUT` (-110) |
| 1 byte at 0x08, fixed address | `-ETIMEDOUT` (-110) |

So it is neither the incrementing form nor the transfer length: this function
answers no IO_RW_EXTENDED for its byte registers at all, which is why every
shipped vendor build addresses them one CMD52 at a time. Each attempt burns the
mmc core's ~336 ms timeout and the link survives it (21087 frames later, 0
`frame_err_rx`, `bus_err_streak` 0), so the 2025 wedge came from *using* a length
out of a torn read, not from the timeout itself. Three CMD52s would be the floor
of the *byte* path on this chip, which is why the drain does not use it: see
below. The experiment's code was removed once measured (`byte_err` records any
recurrence).

The RX drain inputs come from `ADR_SYSTEM_INFORMATION_REG` (`SD_REG_BASE + 0x1c`)
through the register window: bits 0-15 are `GET_RX_PACKET_LENGTH2` (the staged
length) and bit 16 `RX_INT1` (the gate). A register access is an address write
plus a data read, so **2 requests instead of the 3 CMD52s** of the byte path, and
the gate comes from the same 32-bit read as the length. This is the driver's only
path (`ssv6xxx_ng_rx_peek_status()` is that read and nothing else). The vendor's
generated headers define both fields but no vendor code ever reads them, so they
were proven before being adopted: on a measured session every snapshot was taken
both ways and compared, length and gate — 54132 snapshots, zero disagreements,
exactly one per frame plus one per drain run.

**Measured 2026-12.** Total requests per frame went 4.55 -> 3.48 and `cmd52`
collapsed from ~3.4 per frame to 0.19 (only the ISR status read), yet stage 1 went
only 218 -> 207 us. A register access is two CMD53s and on this host a CMD53 costs
~41 us against ~35 us for a CMD52, so trading 3x35 for 2x41 saves ~23 us of request
time, not 35: the transfer *count*
fell by one, the transfer *cost* fell less. What remains per frame is the register
read (2 requests) plus the payload (65 us of the 207), and there is no fixed
address port to drop the address write.

Every buffer handed to `sdio_memcpy_*io()` is `kmalloc()`'d (skb data or an
explicit bounce buffer): `request_firmware()` returns a `vmalloc()` region,
which must never reach SDIO. The register-window payloads (`read_reg()`,
`write_reg()`, `write_zero_block()`, 4 or 8 bytes) and the `SSV6XXX_HOST_CMD_PS`
command of `interface_reset()` live in the device struct (`io_buf`,
`reset_cmd`) rather than on the stack for the same reason: the stack is not
guaranteed physically contiguous under `CONFIG_VMAP_STACK`. The host claim
serialises access, so one buffer serves every caller.

All register/SRAM/frame accesses log address, value, length at `dev_dbg` and
failures at `dev_err`, rate-limited on the per-transfer lines: a link that
fails every transfer would otherwise bury, under one line per attempt, the
phase-level `dev_err` that says which step died. Every failure also bumps the
counter of its transfer class and `bus_err_streak` (`debugfs.h`), which the next
successful transfer clears. That count is the question a `-EILSEQ` in `dmesg`
raises — a handful of isolated errors is a marginal clock, a stream is a dead
link — and it cannot be answered from a log somebody has to keep watching.

The staged-frame length is a 16-bit wire field but travels as an
`unsigned int` (`ssv6xxx_ng_bus_read_frame()`/`bus_read_discard()` take
`unsigned int readsize`, and `rx_work()`'s local is `unsigned int`): narrowing
it to `u16` on the way would turn a 65536-byte transfer into 0, which the RX
path reads as "no frame staged".

### 5.2 Firmware download (`firmware.c`)

Verbatim port of `ssv6xxx_sdio_load_firmware_request()`:

```
request_firmware()
checksum = 0x12345678 + Σ u32 over the image, tail padded to 1 KiB with 0xA5,
           folded ((c>>24)+(c>>16)+(c>>8)+c) & 0xFF, << 16
block_count = ceil(size / 1024)
per attempt (3):
  ADR_BRG_SW_RST = 0 → ADR_BOOT = 1 → clock-enable bit 2
  write size/0x8000 blocks of 32 KiB through the kmalloc'd bounce buffer
  write the tail as ((res/1024)+1)*1024 bytes
  ADR_TX_SEG = block_count << 16 → read it back (vendor prints it too) →
  ADR_BRG_SW_RST = 1 → msleep(50)
  read ADR_TX_SEG, mask 0x00FF0000, compare; on match write ~checksum,
  msleep(50) (the firmware publishes its version in ADR_TX_SEG only once it
  runs — the vendor has no version gate, so this sleep before the gate in
  `fw_check_version()` has no vendor counterpart), return immediately
```

`util.c` (with the rate/timing arithmetic in `rate.c`) holds the pure
arithmetic (`ssv6xxx_ng_fw_checksum()`,
`ssv6xxx_ng_fw_block_count()`, `ssv6xxx_ng_fw_tail_len()`,
`ssv6xxx_ng_fw_ident()`), unit tested against the real
`firmware/ssv6051-sw.bin` (81176 bytes, 80 status blocks, 16384-byte tail,
checksum `0x0d0000`, identification `V7.6.0` / `Nov  6 2017` / `09:17:27`).

**Identification the image carries.** `ssv6xxx_ng_fw_ident()` recovers the
version and build stamp from the image itself: `"OS version: %s\n"` followed by
`V7.6.0`, and `"%s FW built at %s %s\n"` followed by `SSV6200`, `Nov  6 2017`
and `09:17:27` (blob offsets `0x11030`-`0x1106d`). They are the argument strings of two
`soc_printf()` calls of the firmware, found by anchoring on the two literals
and reading the next printable C-strings — never by fixed offset, so a new blob
only changes what gets printed. It is best effort (a stripped image just logs
the size and checksum), and it is **cosmetic**: the gate stays the numeric
`ADR_TX_SEG` compare, exactly as in the vendor, which has no equivalent read at
all. Nothing else exposes the strings: the firmware has no host command that
returns them (`todo.md`) and its rodata cannot be read back out of SRAM (there
is no SRAM read path in this driver or in the vendor's). The image dump is
`print_hex_dump_debug()`, so it only appears with dynamic debug on.

**Version gate.** After the self-check `ADR_TX_SEG` must read
`SSV6XXX_NG_FW_VERSION` = **16380** (`0x3FFC`). That is the version the shipped
image publishes: `firmware/ssv6051-sw.bin` is firmware V7.6.0, built
2017-11-06 (see `ssv6xxx_ng_fw_ident()` above), and its boot code stores that
literal into `0xc0000a10` (blob
offset `0x1F40`, literal at `0x2050`). The vendor reference expects **12978**
(`reference/ssv6xxx/include/ssv_firmware_version.h`, driver
`include/ssv_version.h` = 13696, a different value: the driver's own build
number), i.e. the older 2016-09-07 `6051.Q0.1009.15.000000` build; 12978
appears nowhere in the shipped blob, in any encoding. Typing 12978 here makes
every `->start` fail with `-EPROTO` on a perfectly healthy boot, so the unit
test pins the constant to the literal found in the image.

### 5.3 TX (`tx.c`, `hci.c`)

* `.tx` runs in atomic context: capture the `d->sta[]` slot index of
  `control->sta` (valid only during this call — mac80211 zeroes `drv_priv` and
  RCU-frees the station later, so no pointer is kept), queue on
  `tx_pending`, `queue_work(&tx_work)`. Nothing sleeps in `.tx`.
* `tx_work` prepends the 80-byte descriptor (`skb_push`), fills it
  (`ssv6xxx_ng_tx_update_desc()`, a port of `ssv6xxx_update_txinfo()` without
  aggregation):

| Descriptor field | Value |
|---|---|
| queue | mgmt/nullfunc → 4, else `hw_txqid[ac]` (VO 3, VI 2, BE 1, BK 0) |
| `wsid` | `sta->hw_wsid`, `0x0F` when unknown |
| `hdr_offset` / `hdr_len` / `payload_offset` | 80 / `ssv6xxx_ng_frame_hdrlen()` / sum |
| `fCmd` | `((hw_txqid + M_ENG_TX_EDCA0) << 4) \| M_ENG_HWHCI` (no `M_ENG_ENCRYPT`) |
| `drate_idx` / `crate_idx` | mapped rates (§5.4) |
| `rts_cts_nav`, `frame_consume_time`, `dl_length` | `ssv6xxx_ng_set_frame_duration()`: same ACK/RTS/CTS arithmetic and `>>5 + 1` quantisation as the vendor |
| `aggregation` | always 0 |

* Then `ssv6xxx_ng_hci_enqueue()` puts it on the hardware queue and queues
  the drain itself (`hci_kick_work` on the dedicated `d->tx_wq`,
  `WQ_UNBOUND` max_active 1 — every producer kicks, so TX never depends on RX
  activity, and the drain is SDIO I/O only so it must not wait behind a
  mac80211 delivery on the ordered queue; the serialisation it does need,
  `tx.drain_mutex` + `hci_mutex`, is explicit); the drain reads `ADR_TX_ID_ALL_INFO`
  (queues 0–3) / `ADR_TX_ID_ALL_INFO2`
  (queue 4) for free pages, free IDs and per-queue room; a frame that does
  not fit is put back at the head and the queue stops. 5 hardware queues,
  64-deep software limit, resume at 48. The EDCA resource register is read
  **once per drain** and the accounting is shared across queues 0–3 (the
  register carries all four queues' room at once, and the firmware updates
  it only as it drains its own queues; `hci_xmit()` subtracts what it sends
  locally, so a queue later in the round sees what the earlier ones
  consumed). Only the management queue reads its own register. The drain
  holds the SDIO host for its whole duration (one claim instead of one per
  frame — the callees' nested claims are just counter bumps); the hold is
  bounded by the queued frames, and an RX burst waits for the drain instead
  of interleaving frame by frame.
* A-MPDU: with `IEEE80211_TX_CTL_AMPDU` set on an operational TID and an HT
  rate, the frame goes to `ssv6xxx_ng_ampdu_tx_handler()` instead (§5.7);
  otherwise the flag is cleared and the frame takes the path above.
* Completion (`ssv6xxx_ng_tx_status_done()`): an aggregate releases only its
  container (its MPDUs are completed by the BA path), every single MPDU —
  `tx_report`-marked ones included — is completed as `skb_pull(80)`,
  `ieee80211_tx_info_clear_status()`, one ACKed attempt (`count = 1`,
  `IEEE80211_TX_STAT_ACK`) — then parked on `d->tx_status`: the HCI drain is
  reachable from the RX read stage (`d->rx_wq`) as well as from the ordered
  workqueue, and mac80211 delivery may only happen on the latter, so
  `ssv6xxx_ng_tx_done_work()` delivers the parked frames there. This is the
  vendor's completion semantics exactly (`_process_tx_done()`,
  smac/dev.c:2116): no frame is ever parked for its firmware report.
* **Every completion path with a known outcome fills the rate chain
  honestly** (perf-plan.md item 1):
  * an MPDU acked by a BlockAck: one attempt at the queued rate
    (`rates[0].count = 1`, `IEEE80211_TX_STAT_ACK`) — the firmware's internal
    retries before the BlockAck are not visible per MPDU;
  * an MPDU failed with a NO-BA event: the ladder the firmware says it
    actually tried (`notify->tried_rates`, stashed per MPDU by the no-BA
    handler and consumed by `ssv6xxx_ng_ampdu_fill_tried_rates()`) — minstrel_ht
    charges the real attempts with no success, which is what moves the rate
    down. The firmware rate index maps to the tx status chain through
    `ssv6xxx_ng_rate_hw_to_tx()`, which emits the `IEEE80211_TX_RC_*` flags
    (an earlier revision wrote the RX-flag encoding there: HT became
    `USE_RTS_CTS` and `MCS` was lost, so minstrel_ht charged the attempts to
    the wrong, legacy group — audit 2025-12, B2);
  * every single MPDU: one ACKed attempt (`count = 1`) when the SDIO write
    succeeded — an optimistic approximation; the SOC_EVT_RC_MPDU_REPORT of
    the marked frame is diagnostic-only (§5.7) and honest per-single feedback
    for minstrel_ht is pending a proper consumer (todo.md);
  * frames flushed from the BA window at session stop / `->stop`
    (`ssv6xxx_ng_tx_done_work()`, outcome unknown): `count = 0` so minstrel_ht
    ignores them rather than charging a failed attempt.
  `ieee80211_tx_info_clear_status()` wipes only the rate counts (idx/flags
  survive) and `minstrel_ht_txstat_valid()` treats `count == 0` as invalid:
  with an empty count the per-rate statistics never update and minstrel_ht
  stays at the initial rate — measured on hardware: MCS 0 (6.5 Mbit/s) at
  -25 dBm, uplink capped at 4.7 Mbit/s regardless of the TX ID threshold.
* Flow control: two layers. Hardware-side per queue via
  `ssv6xxx_ng_tx_flow_control()` (`tx.flow_ctrl_status`, spinlock-protected —
  the producers run on three different workqueues); software watermark per AC
  (perf-plan.md item 3): at 64 frames on `tx_pending` the AC of the crossing
  frame is stopped (`ieee80211_stop_queue()`), resumed at 32 — a bulk burst on
  BE no longer stops VO/VI, so ping and management latency survive bulk
  traffic. `ssv6xxx_ng_tx_wake_check()` also runs at the end of every drain,
  so a drain whose every enqueue failed cannot leave queues stopped forever.
  Both resume paths iterate `soft_stopped` (the queues this driver actually
  stopped) instead of `ieee80211_wake_queues()`: `tx_flow_control()` runs once
  per frame handed to SDIO, and the blanket wake took
  `local->queue_stop_reason_lock` and walked all four queues every time even
  with nothing stopped (perf-plan.md item D). The per-queue resume test is the
  plain queue-length comparison in `hci_xmit()` (`skb_queue_len(&qhead) <
  resum_thres`); the `tx_flags` copy the queue struct used to carry was a
  second source for the same fact and is gone.
* **TX burst pacing** (`tx_burst_pages`, default 64): one drain round hands
  the firmware at most one max-size aggregate's worth of pages; anything
  beyond is put back at the queue head and waits for the next kick (with
  frames queued the RESOURCE_LOW mask stays armed, so the firmware re-kicks
  the drain as it releases pages). Motivation: the 2025-11 bidir wedge —
  `ba_win_full` 22 092 in one session, then a burst of 2-3 aggregates, a
  latched RESOURCE_LOW the drain could never satisfy, and finally the card
  stopped answering entirely (beacons included) until a power cycle.
* **TX stall probe** (`tx_stalls` counter): when a queue stays non-empty and a
  drain round writes nothing, the drain tail arms `d->stall_probe`, a delayed
  work that samples the firmware's resource registers once per second and
  re-arms itself, up to `SSV6XXX_NG_STALL_PROBES` (10) samples per stall; the
  first round that moves a frame clears the state and cancels it. Each sample
  logs `pages/ids/txq0..4` decoded from `ADR_TX_ID_ALL_INFO`/`_INFO2` plus the
  per-queue backlog — the distinction between a page leak and an ID leak, and
  whether the counters still move while the firmware is otherwise dead, is
  exactly what the 2025-11 wedge left unanswered, and it needs more than one
  point in time. **The probe exists because the tail cannot do the reporting
  itself**: it only runs when something kicks it (an enqueue or a RESOURCE_LOW
  assert), and the state worth reporting is the one where the firmware has
  stopped asserting. On hardware (2026-12, `iperf3 --bidir`) 18 MPDUs sat
  queued with 0 frames written, the card sent neither beacon nor BA for the
  following 800 ms, and `tx_stalls` stayed 0 — the dump never fired.
  `hci_xmit()` also logs *why* it stops while a stall is in progress (pages,
  IDs, queue space or the `tx_burst_pages` budget); the budget case is the
  normal pacing path, so it is logged only once the drain is already making no
  progress. The probe does not recover on its own (no auto interface-reset):
  recovery is a manual module reload + card power cycle, pending the first
  stall dumps. **What it bought**: the very first captured stall (2026-12)
  showed the resource counters healthy and the *pages* exhausted by
  over-sized aggregates, which is what §7.23 fixed and what ended the bidir
  wedge; the probe stays as the diagnostic for the next unexpected silence,
  and on a healthy card it never fires.
* Page accounting (`ssv6xxx_ng_pbuf_alloc()`, `init.c`): a successful
  TX-buffer allocation (`type == 1`) subtracts its pages from
  `tx_page_available` and records them in `page_count[]` for the release in
  `pbuf_free()`. A failed allocation (`regval == 0`) touches neither — all
  current call sites pass `type = 0` (RX/security buffers), so the accounting
  branch is only live for a future TX-buffer user.

### 5.4 Rate mapping (`rate.c`)

The vendor smuggles the hardware rate index through `rates[2]/[3].count` for
its own rate-control algorithm. This driver uses `minstrel_ht`, so
`rates[0].idx` + `IEEE80211_TX_RC_*` is mapped directly:

| mac80211 rate | firmware index |
|---|---|
| legacy idx 0–3 (CCK), long preamble | 0–3 |
| legacy idx 1–3 with `USE_SHORT_PREAMBLE` | 4–6 |
| legacy idx 4–11 (OFDM) | 7–14 |
| HT MCS0–7, LGI | 15–22 |
| HT MCS0–7, SGI | 23–30 |

RX maps back with `ssv6xxx_ng_rate_hw_to_mac()` (firmware index →
`rate_idx` + `RX_ENC_HT`/`SHORT_GI`/`SHORTPRE`), with a safe CCK 1 Mbps
fallback for out-of-range indices. Vendor parity: `SHORTPRE` is reported for
the duplicate entries 4–6 only — entries 0–3 are the long-preamble CCK rates
and carry no short-preamble flag (`RC_FLAG_SHORT_PREAMBLE` is set on 4–6
alone in `ssv_11bgn_rate_table[]`, which is what
`ssv6xxx_rc_mac8011_rate_idx()` reports).

**Control rate.** The rate the ACK/RTS/CTS go out at is the vendor's
`ctrl_rate_idx` column of `ssv_11bgn_rate_table[]` (`smac/ssv_rc.c`), looked
up from the data rate (`ssv6xxx_ng_ctrl_rate_of_hw()` via
`ssv6xxx_ng_tx_control_rate_hw()`): CCK 1M → 1M, CCK 2–11M → 2M,
short-preamble CCK → short 2M, OFDM 6/9M → 6M, 12/18M → 12M, 24M+ → 24M,
MCS0 → 6M, MCS1–2 → 12M, MCS3+ → 24M (LGI/SGI/GF alike). The vendor rate
controller filled `rates[2]` with exactly this value; minstrel_ht fills
`rates[1]` with an unrelated basic rate, so the retry chain is not consulted.
`BSS_CHANGED_BASIC_RATES` additionally reprograms the ACK-rate field (bits
4–9) of the CCK entries 0–3 (long preamble) and 4–6 (short preamble) of the
per-rate PHY info table to the lowest basic rate at or below each entry
(`ssv6xxx_ng_rc_update_basic_rate()`, vendor
`ssv6xxx_rc_update_basic_rate()`).

### 5.5 RX (`rx.c`)

Three contexts: the two RX stages sit on different workqueues so that they
**overlap** instead of alternating. Stage 1 (`rx_work`, on the dedicated
`d->rx_wq` — `WQ_UNBOUND`, max_active 1) is pure bus I/O with no mac80211
call; stage 2 (`rx_deliver_work`) runs on the ordered `d->wq`, one item at a
time with the TX-status completion — which is what keeps the mac80211
delivery serialised. The consequence is throughput, not just latency: the
bus reads the next batch while mac80211 processes the previous one (the card
stages frames in between), where the single-workqueue model made bus reads
wait behind every delivery.

* **stage 1 — `rx_work`** (queued from the SDIO IRQ) is pure bus I/O: it
  runs under **one `sdio_claim_host()` for the whole batch** (perf-plan.md
  item 4a; the callees' nested claims are only counter bumps, and skb
  allocations inside the hold are `GFP_ATOMIC` — a `GFP_KERNEL` reclaim
  could recurse into the same mmc host and self-deadlock on the claim),
  snapshots `INT_STATUS` and the staged length
  (`ssv6xxx_ng_rx_peek_status()`, CMD52 only, one claim for the whole
  three-register snapshot — item 4b; see 5.1),
  allocates an skb of the aligned transfer size and
  reads each frame **straight into the skb's data area** (the SDIO transfer
  is the only copy — no intermediate staging buffer), up to 32 frames per
  pass into `d->rx_pending` — and the pass **stops when `d->rx_pending`
  reaches `SSV6XXX_NG_RX_PENDING_MAX` (64)**: stage 2 overlaps stage 1, so a
  delivery that cannot keep up (software crypto under load) must not let the
  list grow without bound. The frames stay staged on the card and the next
  ISR kick resumes the drain. Stage 2 is queued only when the pass actually
  read at least one frame — a pass that exits on a gap with an empty list
  spends no work item on the ordered queue. The drain is **gated on `REG_INT_STATUS`
  (`INT_RX`), read together with the next staged length in the same
  snapshot, at entry and re-read after every frame** (the shared
  `ssv6xxx_ng_rx_next_snapshot()` — including the two consume-and-drop paths,
  short descriptor and failed skb allocation, which in an earlier revision
  continued on the stale snapshot and issued an un-gated read; audit 2025-12,
  B1) — a constraint
  measured the hard way: a CMD53 issued while the frame is only mid-staging
  (observed while the firmware retunes during a scan channel change) times
  out and leaves `CARD_PKT_LEN` stuck at the staged length forever; every
  subsequent read fails, the doorbell cannot revive the card and the next
  firmware download fails too. The announcement is the firmware's "this
  frame is ready", not a hint (an experiment that dropped the gate was
  reverted, 2024). Parsing, software crypto and delivery never run inline,
  and with stage 1 on its own workqueue the bus no longer idles behind
  mac80211's processing at all: the card can stage new frames while the host
  delivers the previous batch and reads the ones behind it in parallel.
  Unknown
  descriptor types are dropped after the read (splitting the allocation on
  `c_type` would need a partial SDIO read, whose consume
  semantics the firmware does not define); if the skb allocation fails the
  still-staged frame is consumed into `d->rx_buf` and dropped, so the queue
  cannot wedge.
* **stage 2 — `rx_deliver_work`** dequeues `d->rx_pending` and dispatches by
  descriptor type:

* `HOST_EVENT`: every event is logged first, whatever its id, with the symbolic
  name from `regs/ssv6200_common.h`, the firmware sequence number and the
  length (`rx: host event N (NAME) seq S len L`); then dispatched:
  `SOC_EVT_WATCHDOG_TRIGGER` is recognised and ignored (`rx.c`);
  `SOC_EVT_RESET_HOST` calls `ieee80211_restart_hw()`; `SOC_EVT_NO_BA` goes to
  the A-MPDU no-BA handler, `SOC_EVT_RC_MPDU_REPORT` is logged only (§5.7 —
  the frame was already completed on its SDIO write), as is
  `SOC_EVT_RC_AMPDU_REPORT` (the BA path already reported the outcomes),
  `SDIO_TEST_COMMAND` and unknown events are logged and freed.
* data/mgmt frames: parse `struct ssv6200_rx_desc` + `ssv6200_rxphy_info` +
  the trailing `ssv6200_rxphy_info_padding`, fill `ieee80211_rx_status`
  (`mactime` from offset 28 with `RX_FLAG_MACTIME_START`, HT/SGI/short
  preamble encoding, `rate_idx`, band/freq from the current channel, antenna
  1), signal from `rpci` (padding copy for rates below OFDM, `rxphy_info`
  otherwise, with the vendor's 6-bit beacon smoothing clamped at 88 dBm:
  `signal = -min_t(u8, rpci, 88)` in both branches, so a `rpci` above the
  clamp cannot wrap negative and a beacon's `-(int)` conversion cannot turn a
  large value into a huge negative one),
  `skb_pull(SSV6XXX_RX_DESC_LEN)`, `skb_trim(len - rx_pinfo_pad)`,
  `ieee80211_rx_ni()` (process context: BH must be disabled, per
  `WARN_ON_ONCE(softirq_count() == 0)` in `net/mac80211/rx.c:5574`).
* Hardware decryption (§5.8): a *data* frame the security engine decrypted
  arrives with the IV and the MIC stripped; for those the driver clears
  `IEEE80211_FCTL_PROTECTED` and sets `RX_FLAG_DECRYPTED | RX_FLAG_IV_STRIPPED`
  (vendor `_proc_data_rx_skb`), and mac80211's `ieee80211_rx_h_decrypt()`
  returns `RX_CONTINUE` without touching the frame (no second decryption, no
  software replay check — the engine is programmed with `SCRT_RPLY_IGNORE`, as
  the vendor does). The driver only claims that when the RX descriptor says so
  (`ssv6xxx_ng_rx_desc_decrypted()`): the key bookkeeping (`has_hw_decrypt`)
  says what the *station* is configured for, not what the engine did with this
  frame. Frames it did not touch keep the protected bit and go to mac80211's
  software crypto, counted in `rx_hw_dec_gated` (engine had the key and did not
  use it) or `rx_prot_sw` (no hardware claim to make). The group decision uses
  `is_multicast_ether_addr()`, not broadcast only: 224.x/`33:33` frames are
  keyed with the GTK while addressed to a multicast address.
  Nothing is dropped for address reasons: a protected frame whose `addr2` has no
  station keeps the protected bit and reaches mac80211, which applies its own
  filtering and counters (`rx_no_sta` counts what this driver used to drop
  silently — the vendor's `goto drop_rx`, a deliberate deviation).
  Everything else — WEP, `hw_decrypt=0`, management frames — keeps the
  protected bit and mac80211's software crypto decrypts it.
* `rxphy->aggregate` sets `RX_FLAG_NO_SIGNAL_VAL` (vendor parity). No
  `RX_FLAG_AMPDU_DETAILS`: the descriptor carries no A-MPDU reference number,
  and mac80211's reorder buffer works without it.
* Block acks are no longer dropped: a BA response is parsed for the TX window
  and consumed, a BAR is parsed *and* handed to `ieee80211_rx_ni()` so mac80211
  releases its reorder buffer (§5.7, deviation 5).
* Frames shorter than the RX descriptor, or shorter than descriptor + PHY
  info, and non-RX descriptor types are dropped with `dev_dbg`, never read
  past `skb->len`. A frame that cannot be queued because `__dev_alloc_skb()`
  fails is logged (`dev_err_ratelimited`) and skipped - it was already
  consumed from the card, and the drain of the remaining frames continues.
* The RX buffer is 8 KiB (`SSV6XXX_NG_MAX_FRAME_SIZE`), sized for the largest
  frame the firmware can stage: descriptor + PHY info + the HT maximum A-MSDU
  (7935 B; mac80211 advertises A-MSDU reception) + the trailing PHY padding.
  A frame longer than the read capacity is never parseable, but the card keeps
  a staged frame queued until it has been read in full, so
  `ssv6xxx_ng_bus_read_discard()` consumes it in one transfer of the usual
  shape into a kmalloc'd scratch buffer (allocated with the SDIO host
  released, so the sleeping
  allocation cannot stall the IRQ thread) and discards it (rate-limited
  `dev_err`) instead of refusing it: refusing used to wedge the whole RX
  path on that one packet forever (CARD_PKT_LEN never cleared, every
  subsequent read failed identically, and the doorbell stays silent because
  INT_RX reads as asserted). The same discard path covers the edge where the
  frame fits but its block-aligned read does not; the vendor reads oversized
  frames into its 2304 B buffer instead - i.e. it corrupts memory and keeps
  going.
* Delivered beacons/probe responses are logged (`dev_dbg`) with source, length
  and signal: the mac80211 beacon monitor resets only on those, so the log
  distinguishes "frame never reached the driver" from "mac80211 dropped it".

**Firmware doze: no host-side supervision (removed 2026-12).** The firmware
dozes: it stops asserting DAT1 for staged frames — TX-completion HOST_EVENTs
included — *independently of the host mask*. Measured over a session (2025):
1341 of 1807 staged checks found `INT_RX` clear, so the doze is the normal state
between completions, not a rare event. (The earlier belief that the
non-assertion was caused by the RX interrupt being masked — the double
complement in the HCI mask write, see the interrupt table — was wrong: the
mask bug did mask RX at the card, but the dozing persists with a correct mask
too.) The driver used to answer with a 25 ms `rx_poll` delayed work that rang
the doorbell (`REG_INT_TRIGGER`, the same kick `hci_start()` uses) whenever a
frame sat staged without `INT_RX`; after the ring the firmware asserts DAT1
itself and keeps asserting. Instrumented: of 35215 staged-but-unasserted gaps,
83% resolved by the firmware's own assert within 10 ms (`rx_gap_fast` <2 ms,
`rx_gap_slow` 2-10 ms) and 2% were real dozes needing the doorbell
(`rx_gap_doze`); an earlier event-driven variant that rang at the gap itself
measured 4000 almost-all-superfluous rings per session.

That supervision has been **removed, together with its doorbell, the
`rx_gap_fast/slow/doze` classification and the `REG_INT_MASK` read-back guard
(`mask_lost`) that lived in it**: the vendor driver has no equivalent — it
drains only inside its ISR, in a loop gated on `INT_RX` (`_do_rx()`,
`hci/ssv_hci.c:424`) and rings `REG_INT_TRIGGER` exactly once, at HCI start
(`hci/ssv_hci.c:78`) — and RX is ISR-driven here too: the SDIO ISR queues
`rx_work` on an `INT_RX` assert, `rx_work` drains while the gate is set and
stops when it clears (`rx_work` still gates every read on `INT_RX`: a
mid-staging read wedges the card, an experiment that dropped the gate was
reverted, 2024). A dozed frame therefore waits for the next assert the firmware
makes by itself — the next frame it stages, the next completion — instead of
for a 25 ms timer. The measured cost of that trade is the 2% of gaps above:
extra latency on those frames, bounded by the firmware's next assert. If a run
stalls with `rx_work` idle and `rx_wq_lat` flat, the firmware's doze is the
first thing to look at, not the bus.

The mask-cache hazard the removed guard covered is unchanged and now
undiagnosed: the mask write is cached (an idempotent write is skipped) and only
`hci_start()`/`interface_reset()` invalidate that cache, so a firmware Fn1
reset mid-run would leave `INT_RX` masked with no write left to reprogram it.
Measured `mask_lost 0` across runs before the removal, i.e. never observed.
Recorded here as a known risk (todo.md) rather than as a timer: the vendor is
immune by construction (it writes `REG_INT_MASK` unconditionally on every event
and ORs the pending status into its mask on every interrupt).

**Firmware-hung recovery: removed (2025-06).** The doze has a fatal variant
on paper: a staged frame that *no* doorbell ever revives (the 2025-11
wedges: 66 000 doorbells, 23 950 unresolved doze gaps, the card polling a
corpse silently until a power cycle), or a silent death with nothing staged
and the BA window full. A recovery (doze strikes + TX liveness watchdog →
PMU wakeup + firmware reload + `ieee80211_restart_hw()`, one attempt per
30 s) was shipped to cover both and then **removed**: on hardware it was
self-defeating — the strike fuse (20 x 25 ms = 500 ms) sat inside the 811 ms
BA timeout and killed dozes the poll-forever design rides out with a
doorbell, its `interface_reset()` was not vendor-parity, the post-restart
`->start()` skipped `init_mac()`, and the restart leaked the station slots
(WARN `mac80211 util.c:1745`, deauth every cycle) — both of those are fixed
now (`->start` runs `init_mac()` on every call and the restart keeps the slots,
§2.2/§2.3) — a full reload every
1-6 s, including during idle. With the recovery disabled
(`rx_doze_strikes=0`) the card did not wedge at all: the doorbell supervision
then in the tree kept it alive, so the machinery was deleted outright. That
supervision has since been removed as well (§5.5): RX is ISR-driven again
and nothing on the host side wakes a dozing firmware.
The pieces worth keeping from that experiment are in the tree: the
vendor-parity `interface_reset()` (used by probe), the station-slot release
in `mac_teardown()` (correct for any `ieee80211_restart_hw()`, and the
2025-11 silent-death signature is documented here for a future approach —
see todo.md, "Firmware-hung recovery (removed, to revisit differently)":
trigger only on the deep wedge (SDIO alive, MAC dead, no self-resolution on
any timescale), with a time fuse far beyond every firmware timeout, or
prefer mac80211's own watchdog/netdev tx_timeout instead of reloading.

**RX scatter: removed (measured verdict, 2025).** The vendor ships the bus
machinery (`ssv6xxx_sdio_rw_scatter()`, `hwif/sdio/sdio.c:1028` — a raw
`mmc_request`: CMD53 block basis, fixed address, `blksz` 128, up to 8 sg
entries) but never wires it — no caller in HCI/SMAC (todo.md). It was ported
and probed on hardware anyway (gated first frame no-copy, continuation
sinks over-read and split via the RX descriptor's `len` field at 128-byte
boundaries). The probe measured: the card **does** stream consecutive
staged frames into the over-read when it has them (1.30 frames per group,
319 sink frames in one session) and `desc.len == CARD_PKT_LEN` held on every
gated frame — but when its staging FIFO runs dry the card answers with
stale idle tokens (`0f ac 04 01` / `d8 3a 70 07` repeated) and sometimes
underruns: data CRC error (`-EILSEQ`), after which the SDIO slave controller
wedges and **every** access — CMD52 CCCR included — times out
(`-ETIMEDOUT`) until a power cycle. That is a bus death, not the known
firmware doze (there the registers still answer), and no doorbell can reach
it. An over-read is thus inherently unsafe on this firmware — and the byte
economics were negative anyway (~3.3× the useful bytes to save ~22% of the
CMD53s, on a bus where data time dominates). The per-frame CMD52 gate +
CMD53 read stands; the full verdict with the log evidence is in todo.md and
the code in the git history.

### 5.6 Watchdog: not implemented

The vendor arms a 10 s `timer_list` that expects the firmware to send
`SOC_EVT_WATCHDOG_TRIGGER` and calls `ieee80211_restart_hw()` when it does not.
That is **not ported**. Two reasons, both verified against the shipped image:

1. On this firmware the keepalive is not driven by the host: the newer vendor
driver calls `ssv6xxx_watchdog_controller(sh, HOST_CMD_WATCHDOG_START)` after
`init_mac()`, but the shipped `firmware/ssv6051-sw.bin` has no handler for it.
Its `CmdEngine_Task` dispatch accepts `h_cmd` 1..8 only (ids 1–2 init-cali and
rtbl-load, 3–6 rtbl-*, 7–8 tk-*), and anything else is answered with
`"# got a invalid cmd"`. The enumeration this driver carries
(`SSV6XXX_HOST_CMD_*`) does not match that dispatch, so sending the command
would land on an RF-table handler and interpret the 8-byte command as a 512-byte
register table.
2. Without a working arming command the flag is never set, so the timer would
restart the interface every period forever — which is exactly what was observed
before this was removed (`firmware missed the watchdog, restarting` every 20 s).

`SOC_EVT_WATCHDOG_TRIGGER` is still recognised (`rx.c`) and ignored with a
comment. To port the watchdog: obtain a driver/firmware pair that matches, match
the `HOST_CMD`/`SOC_EVT` enumerations to it, then re-add the timer with the
newer state machine (`jiffies + 20*HZ` first expiry, one `WD_BARKING` grace
tick, `WD_SLEEP` after `remove_interface`). Tracked in `todo.md`.

### 5.7 A-MPDU (`ampdu.c`)

Port of `reference/ssv6xxx/smac/ampdu.c` (delimiter + CRC, 64-slot SSN/BA
window, incremental aggregation, BA/NO-BA release, retry ladder, 800 ms BA
timeout), gated by the `ampdu` module parameter and the
`SSV6200_HW_CAP_AMPDU_{TX,RX}` caps. Execution model: the aggregation runs in
the driver's work items on the ordered workqueue (`tx_work`, `rx_deliver_work`)
and one per-device `delayed_work` (`ampdu_work`, 25 ms while at least one TID
is operational) does the periodic part. No tasklet, no kthread.

**TX.** `tx_drain()` has already assigned the sequence number; for a frame with
`IEEE80211_TX_CTL_AMPDU`, an operational TID, an HT data rate and a contiguous
SSN, `ssv6xxx_ng_ampdu_tx_handler()`:

1. builds the 3/2/2 firmware ladder (`rc_params[]`): HT data rate in all three
   slots, the same legacy control rate as the single-MPDU path
   (`ssv6xxx_ng_ampdu_build_ladder()`). A legacy rate in a slot would be 0 in
   `ampdu_max_transmit_length[]` and would disable aggregation;
2. adds the 4-byte delimiter (NAV 48 us, `skb_padto()` to a 4-byte boundary
   plus 4 FCS bytes, `length = orig_len + 4`, `signature = 0x4e`,
   `crc = ssv6xxx_ng_ampdu_delm_crc()`);
3. queues it on the TID and runs the vendor `_aggr_ampdu_tx_q()`: fill
   `cur_ampdu_pkt` up to 24 MPDUs / `max_size`
   (`min(ampdu_max_transmit_length[rate], max_container)`), move it to
   `early_aggr_ampdu_q`, then `_flush_early_ampdu_q()`
   sends it only while `64 - aggr_pkt_num >= mpdu_num`, installing every MPDU
   in `aggr_pkts[ssn % 64]` (`_sync_ampdu_pkt_arr()`);
   **`max_container`** is `ssv6xxx_ng_ampdu_max_container()` (§7.23): the
   smaller of `tx_page_available / ampdu_divider` and the free page count the
   drain last read from the firmware, floored at `SSV6XXX_NG_AMPDU_MIN_PAGES`
   (16 pages). The vendor's `SSV_GET_MAX_AMPDU_SIZE()` divides a pool counter
   it also spends per host-side TX pbuf allocation; here that counter is
   static, and sizing on it alone produced aggregates of half the MMU
   (62 of 126 pages) that then could not be written until a completion freed
   room — the drain wrote one aggregate per round with an empty queue behind
   it (measured 2026-12, ~31 Mbit/s up, "have pages 47" against "need 62").
4. the container gets the shared descriptor plus the aggregate forcing
   (`aggregation = 1`, `RSVD_1 = 1`, `ack_policy = 0x01`, `tx_report = 1`,
   `rc_params[]` with per-slot `rts_cts_nav`/`frame_consume_time`/`dl_length`)
   and is enqueued with `SSV6XXX_NG_HCI_FLAGS_NO_FLOWCTRL` (tail; head for
   retries).

`ssv6xxx_ng_tx_status_done()` frees only the container of an aggregate after
`ssv6xxx_ng_ampdu_sent()` marked its MPDUs `SENT` with a timestamp.

**Session stop completes every MPDU exactly once.** The frames of an in-flight
aggregate (synced into the window, sitting on a hardware queue when the session
stops) are owned by the BA window: `tx_stop()` completes them from the window
loop and `ampdu_sent()` — which runs later, from the HCI drain, on a now
non-operational TID — must not complete them again from the container's
`mpdu_q`. It completes only what the window still owns (pointer check against
the window slot, never dereferencing an skb the window no longer holds).
The retry queue is the same trap from the other side: `collect_retry()` leaves
its frames installed in the window, so `tx_stop()` unlinks the retry queue
without completing it and lets the window loop do the single completion; only
a frame the window no longer holds (a past-head frame the retry aggregation
already dequeued and released) is completed there. Skipping either check
double-completed skbs through `ieee80211_tx_status_ni()` — the double free that
shows up as a crash in a later `skb_dequeue()`. Two deviations from the vendor
keep the retry queue consistent in the first place (both are fixes of vendor
bugs in `_aggr_retry_mpdu()`/`_release_frames()`, verified against
`reference/ssv6xxx/smac/ampdu.c`):

* `aggr_retry()` **dequeues** a past-head frame (window head already moved
  past its SSN) and completes it as `DROPPED` instead of the vendor's
  `skb_peek()` + mark-only: the vendor leaves it at the head of the retry
  queue, where it blocks every later `send_retry()` for the TID and — once the
  window has released it — turns the queue head into a freed skb;
* `release_frames()` unlinks a released frame from the retry queue
  (`ssv6xxx_ng_ampdu_retry_unlink()`): a frame parked there by
  `collect_retry()` can still be walked to DONE/DROPPED by a later BA and
  freed through the window; without the unlink the retry queue keeps a
  dangling pointer.

The invariant that falls out: everything in the retry queue is always an
owned, live skb — and linked **at most once**. That second half needed its
own fix: `collect_retry()` copies frames into the retry queue without
removing them from the BA window, so a frame that `send_retry()` left queued
(aggregate full, no memory, no tailroom) is still in both, and tailing it
again on a later round would link the same skb twice and cycle the queue —
`skb_queue_len()`/`skb_dequeue()` then never terminate, under the queue lock.
`collect_retry()` now skips frames `retry_linked()` finds already queued
(the vendor's `_collect_retry_frames()` has the same latent bug; its own
`_aggr_retry_mpdu()` masked it by leaving past-head frames stuck at the
queue head forever).

The vendor never completes window
frames on stop (`ssv6200_ampdu_tx_stop()` clears the queues only) and leaks
them instead; the vendor's `ssv6xxx_ampdu_sent()` returns early on a
non-operational TID, which is what this fallback degrades to when the window
is empty.

**`put_mpdu()` never orphans a frame.** Both aggregation loops dequeue the
MPDU *before* handing it to `put_mpdu()`, whose tailroom check can bail
(the vendor BUG_ONs there). The bail now returns false and the caller
completes the MPDU as DROPPED through the release list — dequeued and
delimited, it is owned by nobody else; leaving it unlinked anywhere meant
a leaked skb that was never completed (`aggr_retry()` also undoes the byte
total so the next frame is not measured against space it never took).

**`_aggr` cannot spin on a frame that never fits.** `ssv6xxx_ng_ampdu_aggr()`
fills `cur_ampdu_pkt` and then flushes it in the `full` branch of the inner
`do/while`. If the *head* MPDU alone exceeds `max_size`, `put_mpdu()` fails
every round, nothing is enqueued, `aggr_len` stays 0 and the vendor's loop
retries it forever with `drain_mutex` held — a livelock reachable with a
small `ampdu_max_transmit_length[]` (low rate) or a nearly drained
`tx_page_available`. It is now detected (`full && !aggr_len`): the head MPDU
is dequeued, reported as DROPPED (one `dev_err_ratelimited`, `mib_discard_counter`,
release list) and the container is kept, so the next round starts on the
following frame.

**`SOC_EVT_NO_BA`'s length gate includes the QoS control field.** The event
payload is `struct ampdu_no_ba_notify_data` + listed SSNs; the frame check is
`sizeof(*hdr) + 2` (the 2-byte QoS control a QoS data header carries), not
`sizeof(*hdr)`, or a truncation at exactly the header length slipped past the
gate and the SSN walk read past `skb->len`.

**Control-frame routing is part of the A-MPDU.** `ADR_RX_FLOW_CTRL` must be
`M_ENG_MACRX | (M_ENG_CPU << 4) | (M_ENG_HWHCI << 8)`, i.e. BlockAck/BlockAckReq
go through the **firmware** before reaching the host. The vendor writes exactly
this in `ssv6xxx_init_mac()` under `Enable_AMPDU_FW_Retry` (set in its
`ampdu.h`), which is the configuration `smac/ampdu.c` is written for.
Routing control frames straight to HWHCI (`MACRX | HWHCI << 4`, the value this
driver had for the no-A-MPDU case) leaves them unprocessed by the firmware: it
never updates the BA window, `SOC_EVT_RC_AMPDU_REPORT` never fires, and the only
observable behaviour is a BA timeout plus `NO BA` every 800 ms with TX stalled.
`ADR_RX_FLOW_DATA`/`ADR_RX_FLOW_MNG` stay `MACRX | HWHCI << 4` because there is
no hardware crypto here (with `hw_decrypt` on, `ADR_RX_FLOW_DATA` instead
takes the vendor default `MACRX | ENCRYPT_SEC << 4 | HWHCI << 8`, §5.8; MNG
always stays direct).

**Every station slot is initialised at probe, not at `sta_add`.** The device
struct is zeroed by `ieee80211_alloc_hw()`, so an unoccupied slot has an
all-NULL `sk_buff_head`: `skb_dequeue()` dereferences `next == NULL` and writes
to `0x4`. `rx_work` and the delayed work reach the queues by slot index and by
`wsid`, not only through a live station (`SOC_EVT_RC_MPDU_REPORT` can name a
`wsid` before `sta_add` published the slot), so `ssv6xxx_ng_ampdu_init()` primes
all `SSV_RC_MAX_STA` slots and `ssv6xxx_ng_ampdu_sta_init()` only re-primes the
one being added. The publish point is `->valid`, set **last** in `sta_add()`:
everything the RX path reads (`addr`, `hw_wsid`, the queues) is complete before
the slot becomes reachable from another CPU.

**`release_priv()` completes only the aggregate side.**
`->sta_remove()`/`mac_teardown()` must never hand a frame to
`ieee80211_tx_status()` here that a hardware queue also holds: the second
delivery in the chain walked a freed skb (`skb_dequeue()` on offset `0x4`).
Only what `tx_stop()` finds in the TID windows/queues is completed there;
the singles complete on their SDIO write as they always did. (The report FIFO
this section once described unlinking is gone entirely — see below.)

`->sta_remove()` also resolves its slot by address instead of trusting
`sta->drv_priv->idx`: mac80211 tears a station down from the cfg80211 wiphy work
during disassociation, and a stale/zeroed `idx` used to hand `release_priv()` a
slot that was never primed. `release_priv()` itself refuses anything that is not
one of `d->sta[]`.

**A frame has exactly one owner.** The (now removed) park mechanism put the
same skb on two lists — `tx_report_park()` linked it into the station's report
FIFO *before* `hci_enqueue()`, so a failed enqueue, an ifdown flush or a full
FIFO could free a frame the FIFO still referenced, and the next
`SOC_EVT_RC_MPDU_REPORT` then walked a freed skb (`skb_dequeue()` writing to
offset `0x4`). With parking gone (§5.7: frames complete on their SDIO write,
the report is diagnostic-only) the ownership is single again by construction.
The report FIFO machinery itself was **pruned** (no parker, no consumer, no
fallback): `tx_flush()` no longer calls `forget_reports()`, `release_priv()`
no longer purges, and `ampdu_work()` re-arms only on operational TIDs. What
stays of the hardening:

* **every TID re-initialisation takes `d->ampdu_mutex` — including the slot
  re-initialisation** (`sta_fini()`) and, since the 2025-12 audit (B3),
  `ampdu_tx_start()`/`ampdu_tx_operation()`: `ampdu_action()` runs in
  mac80211's context while `ampdu_work` and the TX drain may be walking the
  same TID's queues under the mutex — an unlocked `skb_queue_head_init()`/
  window reset raced exactly that window (today the mac80211 state machine
  saves it: a START only follows a STOP; the mutex makes that true by
  construction);
* `rc_mpdu_report()` is logging-only: it never touches station state beyond
  the read-only `addr`.

A slot is **never `memset()` to zero**. `->sta_remove()` used to do exactly that
after `release_priv()` had primed the queues, which put the NULL list heads
back: the next `SOC_EVT_RC_MPDU_REPORT` naming that wsid (events can be queued
before the station is removed) crashed in `skb_dequeue()` writing to `0x4`.
Every transition - probe (`ampdu_init()`), `sta_add()`, `sta_remove()` - now
goes through `ssv6xxx_ng_ampdu_sta_fini()`, which leaves every queue a valid
empty `sk_buff_head` and every TID `STOP`; removal additionally clears `->valid`
and `->addr`. `release_priv()` re-initialises the queues it drained for the same
reason, and `rc_mpdu_report()` refuses to touch a slot with no station.

**`ampdu_work` needs no explicit HCI kick.** Everything the delayed work does
only enqueues (`ssv6xxx_ng_ampdu_flush()` pushes aggregates, the retry path
pushes re-sent MPDUs, both with `NO_FLOWCTRL`). Historically the work item
ended with `ssv6xxx_ng_hci_work(d)` because without an explicit kick those
frames sat on the hardware queue until an unrelated interrupt — with light
traffic the link looked dead. Since the TX drain is now kicked by
`ssv6xxx_ng_hci_enqueue()` itself (every producer), the trailing kick was
removed; the timer remains for the BA-timeout/expiry bookkeeping.

**`expire()` walks the whole window; a non-`SENT` frame must not stop it.**
The walk used to `break` on the first frame that was not `SENT`
(RETRY, AGGREGATED, DONE...), which is a livelock: a frame re-sent and marked
`SENT` again with a fresh timestamp, or one sitting in `RETRY`, kept every
frame behind it from ever expiring. The observable symptom was exactly
`mark 1 MPDUs SENT` repeating every 800 ms for the *same* SSN while the AMPDU
hardware counters stayed frozen - the same aggregate was re-queued forever and
never dropped, because `_mark_skb_retry()` is only ever reached from `SENT`.
It now `continue`s past non-`SENT` frames and lets `_release_frames()` decide
what leaves the window.

**`ampdu_hw_init()` runs after the MAC soft reset.** It programs
`ADR_MTX_MISC_EN` (delimiter CRC auto-check) and the soft reset clears that
register, so programming it first left the bit at 0.

The AMPDU block counters (`ADR_MIB_AMPDU` at `0xc6001008`,
`ADR_MIB_DELIMITER` at `0xc6001010`) are **not cumulative traffic counters**:
they are the engine's per-aggregate working state and are reset/overwritten as
it runs (the delimiter one was observed going 25 → 0 → 3). The vendor never
reads them. They are deliberately not used for diagnostics: the proof that
aggregation works is the peer's own `BA ssn N: X MPDUs, Y acked` line.

**One collect+send pass per round, never two.** `_collect_retry_frames()` does
not remove the MPDU from the BA window — the vendor leaves it there and
`_sync_ampdu_pkt_arr(retry = true)` re-installs it under its own SSN — so a
second pass in the same round picks the *same* skbs (still marked `RETRY`) out
of the window again and builds a second aggregate carrying the same sequence
numbers. The peer drops the duplicates, no BlockAck comes back, everything times
out and the window ends up empty (`bad window head 65535`). The vendor calls the
collect+send pair exactly once per situation (`_check_timeout()` **or**
`_postprocess_BA()`); `ssv6xxx_ng_ampdu_postprocess()` now does the same:
`expire()` if asked, then a single `collect_retry()` + `send_retry()` +
`flush_early()`.

**The BA window is never flushed behind the peer's back.** The legacy-rate /
non-contiguous-SSN fallback (`ssv6xxx_ng_ampdu_flush_tid_singles()`, port of the
vendor `_flush_mpdu()`) empties **only** what has not been aggregated yet — the
early queue and the container being filled. `aggr_pkts[]` is left untouched:
those MPDUs are already on air inside an aggregate and own the sequence numbers
the peer has been promised, so re-sending them as single MPDUs outside the
BlockAck agreement makes the receiver drop or mis-sequence everything that
follows — which is exactly the observed "aggregate sent, no BA ever comes back".
The vendor never touches the window there either; it lets the BA or the 800 ms
timeout retire those frames.

**Same rule for the retry queue.** `ssv6xxx_ng_ampdu_send_retry()` falls into a
non-aggregating branch when `ampdu_max_transmit_length[]` is 0 for the TID's
lowest rate. The vendor re-sends those MPDUs one at a time; here they are marked
`DROPPED` instead, because `collect_retry()` leaves them in the window and a
single MPDU completed through `tx_status_done()` is freed by mac80211, leaving
the window slot pointing at freed memory for the next `ba_walk()`/`expire()`/
`release_frames()`. `DROPPED` retires them at the window head through the one
path that owns the skb, exactly like an MPDU past the retry limit. The branch is
unreachable today: `lowest_rate` is only ever set from an HT rate, since
`ssv6xxx_ng_ampdu_tx_handler()` refuses anything else.

**Two descriptor flavours.** `skb->head` holds `struct ssv6xxx_ng_skb_info` on
a single MPDU and `struct ssv6xxx_ng_ampdu_hdr` on an aggregate — different
layouts, never on the same skb. The descriptor filler therefore takes the
header offset, the station and an `is_ampdu` flag from the caller instead of
reading `skb->head` itself (`ssv6xxx_ng_tx_update_desc()` vs
`ssv6xxx_ng_tx_update_desc_ampdu()`, mirroring the vendor's
`if (info->flags & IEEE80211_TX_CTL_AMPDU)` branch in
`ssv6xxx_update_txinfo()`). Reading the wrong layout makes `->sta` alias
`first_sn` and crashes in the WSID lookup — a crash that only shows up once
traffic actually aggregates, so it is not covered by association tests.

Aggregates additionally skip the `duration_id` write (`is_ampdu`, the vendor's
`tx_desc->aggregation == 0` guard) and are refused by
`ssv6xxx_ng_ampdu_add_txinfo()` when the container has no station or no MPDU;
such a container is completed through `ssv6xxx_ng_ampdu_drop_container()`
rather than turned into a descriptor.

**RX BA / NO-BA.** A BA response is parsed at
`skb->data + SSV6XXX_RX_DESC_LEN` (`struct ssv6xxx_ng_ampdu_blockack`) plus the
trailing `struct ampdu_ba_notify_data`, which is still inside `skb->len` because
`rx.c` parses before trimming. Vendor parity on the length rule: `skb->len`
still includes the RX descriptor here, and a frame of `AMPDU_BA_FRAME_LEN`
(68) bytes or less carries no notification block — a bare BA response
(descriptor + 34-byte frame = 50 bytes) is dropped instead of reading the
"notify" from inside the frame itself (bitmap tail + FCS).
`_ba_map_walker()` walks the listed SSNs with
`ssn_to_bit_idx()`/`inc_bit_idx()`, marking each MPDU `DONE` (bit set) or
`RETRY`. The vendor's "idx error" guard is ported: `inc_bit_idx()` normalises
with a single subtraction, so an SSN listed outside the BA window (distance
>= 64) returns with `bit_idx >= 32` or `word_idx == 2`; the walker invalidates
`found` instead of indexing `sn_bit_map[2]` out of bounds or shifting UB
(vendor `_ba_map_walker()`, "idx error 2"). The window head is then released
(`_release_frames()`) and every released MPDU reported with `skb_pull(4)`,
`IEEE80211_TX_STAT_AMPDU` + `ACK` (only when `DONE`), `ampdu_len = 1`,
`ampdu_ack_len = 1/0`. `SOC_EVT_NO_BA` marks every listed `SENT` MPDU `RETRY`
(first retry sets `IEEE80211_FCTL_RETRY`) or `DROPPED` past 3 retries, releases
and re-sends them (head of the hardware queue).

**Timeout / flush.** `ampdu_work` runs `ssv6xxx_ng_ampdu_flush()` (cur_ampdu_pkt
into the early queue, then send) and `ssv6xxx_ng_ampdu_check_timeout()`
(`BA_WAIT_TIMEOUT_MS = 800` → `RETRY` → collect → send; the parked
single-MPDU reports older than 20 ms). It is armed by
`ampdu_action(TX_OPERATIONAL/RX_START)`, cancelled in `mac_teardown()` and in
`->remove`, and stops re-arming itself when no TID is operational.

**Single-MPDU firmware report: marked, diagnostic-only (perf-plan.md item 1,
revised).** `ssv6xxx_ng_tx_report_wanted()` marks one single data MPDU per
station per `SSV6XXX_NG_RC_REPORT_INTERVAL_MS` (40 ms, the vendor
`ssv6xxx_rc_hw_rate_update_check()` throttle) with `tx_report` +
`tx_desc->RSVD_0 = SSV6XXX_RC_REPORT` (the vendor sets the pair together,
smac/dev.c:2202-2204), hardware WSIDs only (vendor gate
`tx_desc->wsid < SSV_RC_MAX_HARDWARE_SUPPORT`) and **data frames only** (the
vendor gate at smac/dev.c:2194, `ieee80211_is_data(_qos)`).

The marked frame is **completed on its SDIO write like any other single** —
the vendor does exactly that (`_process_tx_done()`, smac/dev.c:2116) and
feeds the report only to its RC PID (ssv_rc.c, never ported). `rc_mpdu_report()`
therefore only logs the firmware's interval counters
(`ampdu: RC report wsid N (mac): M MPDUs, A acked, T attempts at rate R,
ack_signal 0x…`).

**The report carries interval counters, not a single MPDU (measured 2026-12).**
Each event is 23 bytes — the 8-byte `cfg_host_event` header plus the 15-byte
packed report — and decodes as: `wsid`; `rates[0] = {hw rate index,
transmissions}`; `rates[1] = {-1, 0}` and `rates[2] = {0, 0x80}` as unused
sentinels; `ampdu_len` = MPDUs in the interval; `ampdu_ack_len` = those acked;
`ack_signal` undecoded. Over 48 reports in 2.385 s of `ampdu=0` uplink on one
station:

| field | value |
|---|---|
| `rates[0].data_rate` | 30 = MCS7 SGI, constant (the rate the interval used) |
| `ampdu_len` = `ampdu_ack_len` | 24…55 per report (all acked), mean 37.5 |
| `rates[0].count` | 0…8 above `ampdu_len` → the retransmissions, 8% of transmissions |
| totals | 1798 MPDUs, 754 frames/s, ~10 Mbit/s at the 1662 B/frame the bus counters give for the same session |
| cadence | one report every ~51 ms (min 22, max 77) = the 40 ms marking throttle plus scheduling |
| traffic stops | the same fields collapse to the keepalive's 1–2 frames every 10 s, and the fourth tail byte switches `0x24` → `0x06` with the load |

The vendor reads the same bytes as a per-MPDU sample and cannot arbitrate:
`ssv_rc.c:774-786` takes `rates[0].count` as attempts and `ampdu_ack_len` as
acked, `ssv_ht_rc.c:563-604` does `attempts += count * ampdu_len` — but first
**overwrites `report_data->ampdu_len = 1`** for a MPDU report
(`ssv_ht_rc.c:561`), i.e. it assumes one MPDU per event. Under that arithmetic
this capture would be 48 frames in 2.4 s, i.e. 0.27 Mbit/s, two orders of
magnitude below what the bus measured for the same period. Neither consumer
reads `ack_signal`, and the vendor's own `tx_info->status.ack_signal` is the
hardcoded 100 (`smac/dev.c:2139`), so nothing arbitrates that field either: it
is not a dBm under any encoding, and its bytes are constant or load-dependent
(§ above). The firmware is V7.6.0 (2017-11-06), newer than the 12978 build the
vendor targets: the semantics changed under the vendor's PID.

Consequence for this driver: the report stays diagnostic-only and cannot become
the "honest per-single feedback" sketched in todo.md without splitting the
interval per rate first — it does not identify the marked MPDU's outcome.
minstrel_ht keeps being fed from the driver's own tx status (BA walk for
aggregates, `tried_rates` for no-BA, completion on the SDIO write for singles).
By its `h_event == 2` the event also proves the `SOC_EVT_*` enumeration is not
shifted (§5.5).

An earlier revision parked the marked frame on the station's report FIFO and
completed it from `SOC_EVT_RC_MPDU_REPORT` (or a 20 ms fallback). That made
the skb owned by the FIFO **and** the hardware queue at once; the ownership
handover (`report_drained`) raced the newly-concurrent TX drain (perf-plan.md
item 2) and produced the freed-skb-on-FIFO crash
(`rc_mpdu_report`, `skb_dequeue()` writing to 0x4, 2025-06, right after the
first data frame of a fresh association). Two omissions against the vendor
contributed and were fixed in passing: the missing data-only gate (marked
auth/assoc frames are never reported by the firmware — this alone broke
association) and the missing `RSVD_0` pairing. The park machinery was then
removed, and the now orphans-free FIFO (never parked on, never consumed) was
pruned outright in the 2025-12 audit: `report_pending`, `report_drained`,
`tx_report_pending`, the 20 ms fallback in `ampdu_work` and
`ssv6xxx_ng_ampdu_forget_reports()` are gone; only the 40 ms throttle
(`last_report`) and the diagnostic log in `rc_mpdu_report()` remain.

Consequence for minstrel_ht: non-aggregated traffic is still reported as one
ACKed attempt per SDIO write (the 100%-success bias for singles remains);
the honest feedback comes through the **BA path** for aggregated traffic,
including the NO-BA tried-rates ladder (§5.3). A per-single consumer needs
the vendor PID or another mechanism — todo.md. It is unrelated to hardware
encryption: that needs `set_key` + a key-sync queue before the enqueue (the
vendor's only `tx_report` near `M_ENG_ENCRYPT` sits inside an `#if 0`).

**RX BA hardware.** `ampdu_action(RX_START)` programs the single BA block:
`ADR_BA_TA_0/1`, `ADR_BA_TID`, `ADR_BA_ST_SEQ`, `ADR_BA_SB0/1`,
`ADR_BA_CTRL = 0xb`; `RX_STOP` and the station/device teardown write
`ADR_BA_CTRL = 0`. A second concurrent session on another station is refused
with `-EBUSY` (the vendor's `SSV6200_RX_BA_MAX_SESSIONS == 1`). `params.ssn`
and `params.buf_size` are written back on `RX_START` — note that without
`IEEE80211_HW_SUPPORTS_REORDERING_BUFFER` mac80211 does not read
`params.buf_size` back in this kernel (`agg-rx.c:428` allocates the reorder
buffer from the clamped request, `agg-rx.c:437` stores it): the effective
window is `max_rx_aggregation_subframes`.

**Locking.** `d->ampdu_mutex` protects the TID state, the window array and the
retry/early/report queues. Lock order: `tx.drain_mutex` → `ampdu_mutex` →
`hci_mutex` (the HCI drain reports an aggregate with `ampdu_sent()` under
`drain_mutex`, and an aggregate is enqueued under `ampdu_mutex`); no path takes
`drain_mutex` under `ampdu_mutex`. `ieee80211_tx_status*()`,
`ieee80211_free_txskb()`, `ieee80211_rx_ni()` and the BA callbacks are never
called with it held: released MPDUs move to a local `sk_buff_head` first —
including the dropped-container path, whose MPDUs are detached into a
caller-provided release list and delivered after the unlock, and the station
slot teardown, which completes from its own release list outside the mutex.

**Delivery context.** mac80211 forbids concurrent delivery on one hw
(`mac80211.h`: `ieee80211_rx*()` "must not run concurrently with
`ieee80211_tx_status_skb()`/`ieee80211_tx_status_ni()`"). The rule is
enforced structurally, not with ad-hoc locks. Three workqueues exist:

* `d->wq`, ordered — every mac80211 delivery runs here, one item at a time:
  `rx_deliver_work` (stage 2, `ieee80211_rx_ni()`), `tx_done_work`
  (`ieee80211_tx_status_ni()`, for both of its lists), `ampdu_work`'s
  releases.
* `d->rx_wq`, unbound with max_active 1 and `WQ_HIGHPRI` — the mac80211-free
  bus side: `rx_work` (stage 1). It runs concurrently with `d->wq`, so
  the bus reads the next batch while mac80211 processes the previous one.
  The high priority is measured, not stylistic: without it `rx_work` waited
  927 µs on average between `queue_work()` and its first read
  (`rx_wq_lat_ns / rx_wq_lat_n`, 2026-12-11, 1.93 s of a 10 s run), all of it
  worker wake-up latency on a dedicated queue. The TX drain is left at normal
  priority: its rounds are mostly the firmware's resource doorbell and their
  1.4 ms is spent waiting for the RX claim, so raising it would only invert
  the wait (mt76 instead runs one low-priority RT kthread for tx+rx).
* `d->tx_wq`, unbound with max_active 1 — the HCI TX drain
  (`hci_kick_work`): also mac80211-free, also SDIO I/O only. It runs
  concurrently with `d->wq` and `d->rx_wq`, so a drain never waits behind a
  mac80211 delivery or behind the other direction's bus transfers
  (perf-plan.md item 2) — the cross-stage serialisation it needs is explicit
  (`drain_mutex`, `ampdu_mutex`, `hci_mutex`).

No work item on `d->rx_wq` or `d->tx_wq` calls a mac80211 delivery API. The
RX path never kicks TX and the drain never delivers:
MPDUs are parked on `d->tx_status` by `ssv6xxx_ng_tx_status_done()` and
delivered by `tx_done_work()` on the ordered queue; its aggregate path
(`ampdu_sent()`) only takes `ampdu_mutex`.
`ampdu_action()` and the `->stop` teardown run in mac80211's own context and
must NOT deliver there: `ampdu_tx_stop()` parks its release list on
`d->tx_done` via `ssv6xxx_ng_tx_complete_defer()` and the `tx_done_work` item
completes it on the workqueue. `rx_mutex` serialises the (single-runner)
drain against future callers; `drain_mutex` serialises the HCI drains that
now do run concurrently from the two workqueues, and the `INT_MASK` write
cache is updated under `hci_mutex` for the same reason — every mask writer
holds it (probe/remove/`hci_stop()` are quiescent against the workqueues:
`hci_stop()` clears `hci_start`, cancels the kick work and only then programs
the final mask, so a drain in flight cannot re-arm `RESOURCE_LOW` behind it).
`interface_reset()` holds `drain_mutex` + `rx_mutex` for its register/PS/PMU
sequence, and invalidates the mask cache under `hci_mutex`. The drain delivers
nothing and completes nothing while it owns the host: the frames of a round are
parked on a local list and `ssv6xxx_ng_tx_status_done()` runs after
`sdio_release_host()` — its aggregate path takes `ampdu_mutex`, which must
never end up below the SDIO host claim in the lock order.

---

### 5.8 Hardware decryption (`sec.c`)

The SSV6051 security engine sits in the RX data path between MACRX and HWHCI
(`ADR_RX_FLOW_DATA = MACRX | ENCRYPT_SEC << 4 | HWHCI << 8`, the vendor default
from `ssv6xxx_init_mac()`) and decrypts data frames against per-WSID key blocks
in SRAM; decrypted frames reach the host with the IV, the MIC and the protected
bit stripped. TX is not offloaded (§7.3): `set_key` always returns
`-EOPNOTSUPP`, mac80211 keeps its software key and encrypts every transmitted
frame itself. Gated by `hw_decrypt` (default on), which main.c translates into
`SSV6200_HW_CAP_SECURITY` at probe time.

The pieces (vendor source named per item):

* **Key tables.** The per-WSID SRAM blocks `init_mac()` already allocated and
  zeroed are the key storage: CCMP/TKIP pairwise keys (keyidx 0) go to
  `hw_sec_key[0] + 0x10000·wsid + 3·48 + wsid·52`, group keys (keyidx 1–3) to
  `hw_sec_key[0] + 0x10000·wsid + (keyidx−1)·48`, written as 32-bit register
  writes (`_write_pairwise_key_to_hw`, `_set_aes_tkip_hw_crypto_group_key`,
  `smac/dev.c:1122-1260`, `SSV6200_ECO` branch). `init_mac()` warns if the
  packet-buffer allocations drift from the 0x10000-per-WSID layout the single
  `SCRT_PKT_ID` base implies. Unit-tested layout/address arithmetic:
  `tests/test_main.c:test_sec_layout()`.
* **Cipher selectors.** `ADR_SCRT_SET` bits [2:0] (pairwise) and [5:3] (group)
  take `ME_NONE/TKIP/CCMP`; `SSV6XXX_HOST_CMD_WSID_OP` (= 8, firmware ABI —
  §7.14) tells the firmware's WSID watch list which side (SW/HW) a WSID is on:
  SW at `sta_add` (`ssv6xxx_ng_sta_sec_add`), HW when a key installs
  (`hw_update_watch_wsid` parity, retry 20). `sta_add` re-propagates a group
  key installed before the station existed (the vendor needs this only for
  WEP; here the sta/key order is not guaranteed).
* **`set_key` (§7.3).** Pairwise: key + index nibbles into the station's WSID
  block, pair type, WSID → HW. Group: key into the slot of every live WSID,
  group type, WSID → HW; the material is kept in the VIF
  (`vif_priv->group_key`) for the `sta_add` re-propagation. `DISABLE_KEY`
  reverses it (types → `ME_NONE`, WSID bookkeeping cleared); mac80211 always
  disables keys before removing the station, so a disconnect leaves the engine
  passing frames through.
* **RX marking.** §5.5. The engine strips the IV *and* the MIC, and the driver
  marks the frame `RX_FLAG_DECRYPTED | RX_FLAG_IV_STRIPPED` (`rx.c:506`), so
  mac80211 leaves `ieee80211_rx_h_decrypt()` before its crypto layer and
  crosses `ieee80211_rx_h_michael_mic_verify()` through the
  `MMIC_STRIPPED | IV_STRIPPED` branch (`net/mac80211/wpa.c:117`). The MIC of a
  TKIP frame is therefore **never verified** and no `RX_FLAG_MMIC_ERROR` is
  produced (the hardware reports no MIC status; the RX descriptor's `RxResult`
  only says whether the engine ran), and no replay check happens either
  (`update_iv` lives in the branch mac80211 skips). This is vendor parity
  (`smac/dev.c:2854`, `:5152`), at the price of the Michael countermeasures:
  the 32-bit ICV is the only integrity check left on a TKIP frame. Whether the
  engine checks the Michael MIC internally is unknown (`todo.md`).
* **Per-frame signal (measured 2026-12, RK322x).** The RX descriptor does say
  whether the engine ran: decrypted frames arrive with the station's `wsid`
  and `RxResult 0x2a`, untouched ones with `wsid 15` (bound to no WSID) and
  `RxResult 0x3a` — bit 4 set over the same baseline.
  `ssv6xxx_ng_rx_desc_decrypted()` (util.c) requires both conditions and the
  marking is gated on it. On a link where decryption otherwise works this
  alone converted 6 of 141 marked frames from ciphertext-claimed-decrypted
  into software crypto (all `wsid 15`). The protected bit is *not* a usable
  signal: it arrives set on decrypted frames too (had the engine cleared it,
  the marking branch would never be entered and
  `ieee80211_drop_unencrypted()` would reject every protected unicast frame).
* **Frames the engine can never decrypt (measured 2026-12).** The MAC binds a
  received frame to a hardware WSID by its *transmitter* address, and only two
  WSIDs exist, both occupied by the associated station. Group traffic relayed
  by a third party — SSDP, ARP from another host, IP multicast forwarded by the
  AP with the original `addr2` — is therefore always unbound (`wsid 15`,
  `RxResult 0x3a`) and always goes to software crypto; mac80211 decrypts it
  anyway, finding the GTK through the link even with `rx->sta == NULL`. This
  gated class is inherent to the hardware, not a driver miss: on a mixed-mode AP
  (pairwise CCMP, group TKIP) every gated frame had a foreign `addr2` while the
  AP's own group frames arrived decrypted, `RX_FLAG_DECRYPTED` set and LLC/SNAP
  intact.
* **RX diagnostics, the gate's canary (`rx_hw_dec`…).** Every marked frame's
  payload is still classified (`ssv6xxx_ng_sec_payload_kind()`): LLC/SNAP →
  stripped as expected, A-MSDU → not checkable this way (the payload starts
  with the first subframe's DA), anything else → `rx_hw_dec_opaque`, which now
  means the descriptor signal was not enough and the marking needs another
  source. Counters in `stats`: `rx_hw_dec`, `rx_hw_dec_{snap,amsdu,opaque,short}`,
  `rx_hw_dec_group` and `rx_hw_dec_group_snap` (group-addressed frames marked
  decrypted — on a GTK=TKIP network the latter is the proof the engine does
  TKIP), `rx_hw_dec_gated` with `_sta` (transmitter was the station: a bug) and
  `_other` (foreign transmitter: inherent, previous bullet), `rx_prot_sw` (no
  hardware claim to make), `rx_no_sta`;
  plus a `sec: rx wsid …` detail line for the first
  `SSV6XXX_NG_SEC_DIAG_FRAMES` frames after ifup and for the suspicious ones
  after that.

Hardware validation status: **partial**.

* **CCMP, pairwise.** Confirmed on hardware (RK322x, `hw_decrypt=1`: ping 0 %
  loss, `iperf3`). With the gate in place, 51 MB of downlink gave `rx_hw_dec`
  30 817, all `rx_hw_dec_snap`, `rx_hw_dec_opaque` 0, 25 gated (0.08 %) and
  `rx_no_sta` 0.
* **TKIP, group.** Confirmed on a mixed-mode AP (2026-12: `PTK=CCMP
  GTK=TKIP`): `rx_hw_dec_group_snap` 12, i.e. the engine decrypted group frames
  the AP sent with the TKIP GTK, ping 0 % loss, `rx_hw_dec_gated_sta` 0 and
  `rx_hw_dec_opaque` 0. So the vendor's `use_wpa2_only = 1` is a configuration
  choice, not a hardware limit: `ME_TKIP` works for the group key.
* **Gate accounting.** `rx_hw_dec_gated_sta` 0 and `rx_hw_dec_gated_other`
  70→99 over the same run: every gated frame had a foreign transmitter, the
  inherent class of the previous bullet. `rx_prot_sw` stayed at 8 (the 4-way
  handshake, before the keys are armed).
* **Still open.** The AP where `hw_decrypt=1` loses all protected RX
  (`todo.md`), TKIP as a *pairwise* cipher (WPA-TKIP only, plan test 3 — the
  group key above is the confirmed half), the unverified TKIP MIC above, and
  the WPA2/WPA1 matrix of §8. There is deliberately **no per-cipher module
  parameter**: TKIP is offloaded whenever `hw_decrypt` is on, and the
  `hw_decrypt_tkip` (default off, "vendor parity") idea was dropped — the
  measured group path works, and the MIC gap it claimed to mitigate is not a
  cipher-switch problem (`todo.md`).

## 6. Per-revision support

`struct ssv6xxx_ng_ops` is data-only; the ops instance is chosen once in probe
from the efuse chip identity and shared code never tests the identity.

| Identity | Name | File | RF patch | PHY info | `ch_cfg` | Default TX gain |
|---|---|---|---|---|---|---|
| `0x00000000` | SSV6051Q_P1 | `ssv6051q_p1.c` | Q set (8 rows) | vendor default | — | `0x5B606C72` |
| `0x70000000` | SSV6051Q_P2 | `ssv6051q_p2.c` | Q set (8 rows) | vendor default | — | `0x5B606C72` |
| `0x73000000` | SSV6051Q | `ssv6051q_p1.c` | Q set (8 rows) | vendor default | — | `0x5B606C72` |
| `0x71000000` | SSV6051Z | `ssv6051z.c` | Z set (8 rows) | `phy_info_6051z` (39) | 3 rows | `0x60606060` |
| `0x75000000` | SSV6051P | `ssv6051p.c` | P set (9 rows) | vendor default | 2 rows | `0x6C726C72` |

Any other efuse identity aborts probe with `dev_err` naming the raw word (the
vendor prints "Call Help" and sleeps forever in `init_hw()`).

## 7. Deliberate deviations from the vendor driver

1. **No singleton/platform-device split.** The vendor's two-module split
   (`ssv6xxx_sdio` + `ssv6xxx` platform device) and its `ctrl_hci`/`hwif_ops`/
   `hci_ops` indirection existed for the SDIO bridge and the CLI. Here
   `sdio.c` calls `hci.c` directly; one `sdio_driver`, one device instance.
2. **Board bring-up is the kernel's job.** No `rockchip_wifi_power()`,
   `carddetect`, 5×500 ms retry loop, or `generic-wlan` shim: DT
   `mmc-pwrseq`/`non-removable`/`cap-sdio-irq` do it. A missing card is just
   "no SDIO device".
3. **Hardware decryption only, no hardware encryption.** `set_key` exists
   (§5.8) and programs the security engine's key tables, but always returns
   `-EOPNOTSUPP`: mac80211 keeps its software key, so TX frames still arrive
   encrypted and the TX path never changes (`fCmd` stays without
   `M_ENG_ENCRYPT`, which also sidesteps the vendor's rule that CCMP pairwise
   with A-MPDU TX must not be hardware-encrypted, and its whole
   `USE_LOCAL_CRYPTO` software-crypto fallback). Only the RX half is offloaded
   — the intent of the vendor's `CONFIG_SSV_HW_ENCRYPT_SW_DECRYPT`, which that
   build implements inconsistently (`smac/init.c:823` drops the security
   engine from the RX flow, so nothing decrypts).
   No WEP/WAPI offload (WEP's VIF-level key propagation is not ported), no
   TDLS/multi-VIF crypto arbitration, no key material in the logs (the vendor
   prints key bytes at `KERN_ERR`), no hardware RX replay enforcement
   (`SCRT_RPLY_IGNORE`, vendor parity) — mac80211 cannot check the PN either
   because the engine strips it with the IV.
4. **minstrel_ht instead of the vendor rate control.** `ssv_rc.c`/`ssv_ht_rc.c`
   are not ported. `SOC_EVT_RC_AMPDU_REPORT` is logged only (the BA path has
   already reported the per-MPDU outcomes), and the `rc_params[]` retry ladder
   is the fixed vendor 3/2/2 shape carrying the HT data rate mac80211 picked
   plus the control rate pinned by the vendor's `ctrl_rate_idx` table (§5.4).
   `SOC_EVT_RC_MPDU_REPORT` is diagnostic-only: the marked single MPDU is
   completed on its SDIO write like any other (§5.7); the event only logs the
   firmware's view of it — an earlier revision that completed the parked frame
   from the event created a second skb owner and crashed (freed-skb-on-FIFO,
   2025-06), and the park machinery was removed.
5. **RTS/CTS follows the vendor's protection rules** (a first port forced it
   more aggressively than the vendor): the single-MPDU path upgrades
   `IEEE80211_TX_RC_USE_CTS_PROTECT` to `IEEE80211_TX_RC_USE_RTS_CTS` — the
   vendor never sends CTS-to-self (`ssv6xxx_update_txinfo()`), and so does the
   A-MPDU path, which additionally forces RTS/CTS on an unprotected aggregate
   only when `rts_threshold` is off or the frame is longer than the threshold
   (`wiphy->rts_threshold`, vendor `ssv6xxx_update_txinfo()`). The firmware
   uses the RTS/CTS exchange to reserve the medium for the whole aggregate.
   **Order matters**: the protection flag must be set *before* the per-slot
   durations are computed. The vendor fills the descriptor in
   `ssv6xxx_add_txinfo()`, flips `do_rts_cts` in `ssv6xxx_update_txinfo()` and
   only then calls `ssv6xxx_set_frame_duration(rc_params)`, so the RTS/CTS
   exchange is inside `rts_cts_nav`/`frame_consume_time`. Forcing it after the
   duration computation leaves a descriptor that asks for RTS but carries a NAV
   computed without it — a duration every receiver in range will honour, which
   is enough to break the exchange.
6. **A-MPDU is driven by workqueues, not by the vendor's kthreads/timers**
   (§5.7), and a third-party **BAR** is both parsed and handed to
   `ieee80211_rx_ni()` so mac80211 releases its reorder buffer; the vendor
   swallows both BA and BAR. `IEEE80211_AMPDU_TX_START` returns
   `IEEE80211_AMPDU_TX_START_IMMEDIATE` instead of calling
   `ieee80211_start_tx_ba_cb_irqsafe()`.
7. **Deferral: workqueues only.** `tx_work`/`rx_work` plus the SDIO IRQ;
   the TX drain has its own `d->tx_wq` and never delivers to mac80211.
   The vendor's TX/RX `kthread`s, tasklets and `USE_THREAD_TX` machinery are
   not ported.
8. **Logging.** One info-level line per phase for the seven facts that make a
   `dmesg` self-explanatory (item 24, §8.2), everything else through dynamic
   debug (`dev_dbg`/`pr_debug`), `ssv6xxx_ng: <phase>: ...` prefix, and
   `print_hex_dump_debug()` — never `print_hex_dump()` — for the efuse map and
   the firmware image. No bare `printk`; the vendor has 75. The register-window
   accesses (`read_reg()`,
   `write_reg()`) log address, value and length at `dev_dbg` and failures at
   `dev_err`; they are low-rate except for one: the RX snapshot register
   (`ADR_SYSTEM_INFORMATION_REG`, `reg read 0xc000081c`) is read once per
   received frame plus once per drain pass (§5.1), so that single call site is
   the highest line rate in the driver and the reason enabling the whole module
   during traffic costs throughput (§8.3). The success trace was therefore put
   behind the `regs_trace` parameter (§3): off by default, so `+p` on the module
   stays usable during traffic, on for bring-up and for a stalled drain, where
   the access rate is low and the address/value sequence is the evidence.
   Failures are not gated by it. The high-rate paths stay quiet by design:
   the RX drain's per-frame Fn1 byte accesses (`ssv6xxx_ng_sdio_readb()` /
   `sdio_writeb()`) log only failures, and `write_zero_block()` logs one line
   per block instead of one per word. Failure lines on the paths that repeat
   once per frame or once per drain round (`hci.c`: `frame send failed`,
   `firmware reports pages/ids`) are `dev_err_ratelimited`: a link that
   rejects every frame would bury, under one line per attempt, the
   phase-level line that names the failing step, and neither message loses
   information because `bus_err_streak`/`frame_err_tx` count what the log
   drops. Steady-state trace lines — one per aggregate (`sent aggregate`,
   `mark … SENT`, `BA ssn`), one per drain round (`hci: … frames handed to
   sdio`) and one per RX drain pass (`rx: nothing pending`) — are
   `dev_dbg_ratelimited`: with the module's dynamic debug on they are the line
   rate that decides the throughput (§8.3), and their totals live in the
   debugfs counters. Deliberately *not* ratelimited is the stall probe's sample
   series (§5.3): it is already capped at `SSV6XXX_NG_STALL_PROBES` lines per
   stall and those lines are the decisive dump. Nor is the BA/no-BA outcome:
   it is what explains an aggregate that was not acknowledged.
9. **Bounded loops.** Every vendor retry loop that could spin forever
   (`WARN_ON` + `msleep(10000)`, unbounded MAC reset poll) is a bounded loop
   with a `dev_err` and an error return: MAC reset 10 000 reads, channel
   calibration 20×100, packet buffer alloc 20, mailbox 1 000.
10. **No CLI / sysfs / smartlink / P2P / AP / power save.** The only debugfs
    entry is the read-only `stats` (`debugfs.c`, built only with
    `CONFIG_DEBUG_FS`: `ssv6xxx-ng-$(CONFIG_DEBUG_FS) += debugfs.o`, with no-op
    inline stubs for `ssv6xxx_ng_debugfs_init/exit()` otherwise) under the wiphy's
    debugfs directory (removed explicitly on unregister, §7.22): SDIO CMD52/CMD53 counts and bytes, TX/RX frames, the hardware-decryption diagnostics of §5.8 (`rx_hw_dec`, `rx_hw_dec_{snap,amsdu,opaque,short}`, `rx_prot_sw`, `rx_drop_no_sta`), BA MPDUs
    covered/acked, MPDUs marked RETRY by a BA walk (`ba_retry`) and how many
    of those lie past the peer's 64-bit BA bitmap horizon (`ba_beyond`), and
    BA window pressure on parked aggregates (`ba_win_full`: did not fit the
    window, `ba_win_blocked`: `sync_window()` refused it),
    how long `rx_work` waits on the ordered workqueue before it starts
    (`rx_wq_lat_n/ns/gt5ms/max_ns`, stamped by `ssv6xxx_ng_rx_queue()`),
    TX flow control (`fc_stops`, `fc_stopped_ns` = time with at least one AC
    stopped — exact, `flow_ctrl_status` is `fc_lock`-protected; `txq_full_stops` =
    `tx_pending` hit `MAX_TX_Q_LEN`, per-AC watermark), TX stall reports
    (`tx_stalls`: samples emitted by the stall probe while a queue stayed
    non-empty and no drain round moved a frame, §5.3),
    the bus error counters (`reg_err`, `byte_err`, `sram_err`, `frame_err_tx`,
    `frame_err_rx`: one per transfer class, bumped in the failure branch of the
    matching helper in `sdio.c`, §5.1) and `bus_err_streak`, the
    consecutive-error count that the next successful transfer clears — the
    rate says whether the bus is marginal, the streak is what an escalation
    threshold can be built on,
    and the busy time (ns) of `rx_work`, `rx_deliver_work` and
    `tx_work`, used to measure data-path changes. Since the RX read stage
    moved to `d->rx_wq`, `rx_work_ns` and `rx_deliver_ns` measure contexts
    that run concurrently — their sum can exceed the wall time, and a
    `rx_deliver_ns` clearly larger than `rx_work_ns` is the signature the
    overlap is paying off (before, the two alternated on one workqueue).
    Two more groups exist to read a drain's cost instead of guessing it:
    `isr_calls`, `isr_rx`, `isr_resource_low` (entries into the SDIO IRQ
    handler and how many of them saw each source asserted; the handler does not
    mask its sources, so `isr_calls / rx_frames` above ~1 is re-entry on a source
    nobody has masked yet, each entry costing one CMD52 and a `queue_work()`),
    and `hci_rounds` / `hci_round_ns` (rounds of `hci_do_tx()` timed from entry to
    the mask decision, so `hci_round_ns / hci_rounds` is the round and
    `hci_rounds / tx_frames` the number of kicks a frame costs - both including
    the four-request resource readout at the head of every round). §5.1 defines
    what the five per-request counters count; `sdio_req` is their sum.
    Despite being diagnostic, the counters must not cost what they measure:
    on 32-bit ARM an `atomic64_t` update is a hashed spinlock with IRQs off, so
    `ba_retry`/`ba_beyond` are accumulated inside the BA walk and added once per
    BlockAck, and `rx_frames` once per drain batch — never per MPDU or per
    frame. The remaining counters (`cmd52`, `cmd53_*`, bytes) stay per-access
    because there is nothing to batch at that level.
11. **`ieee80211_register_hw()` runs at the end of probe, after the workqueues
    and the TX/RX state.** The vendor registers right after `init_hw()`/
    `init_mac()`, but it initialises its workqueues before that; here they are
    created after, so registering earlier published a netdev whose `ifup` could
    reach `->start`/`->tx` before the driver state existed. `init_mac()` itself
    *does* run on every `->start` (vendor parity, §2.2), and the station slots
    survive a restart (§2.3).
12. **Messaging/`DRV_OPT`/`HUW_DRV`/bridge/relay device support** is gone.
13. **Firmware version gate expects 16380, not the vendor's 12978.** The
    shipped image (`firmware/ssv6051-sw.bin`, V7.6.0 / 2017-11-06) publishes
    16380; the vendor header `include/ssv_firmware_version.h` expects the older
    2016 build 12978, which is not in the blob at all. See §5.2.
14. **Additive local changes in the copied vendor headers** (nothing vendor
    beyond these is touched):
    * `regs/ssv6200_configuration.h`: an include guard (it has none in the
      vendor tree) and the three generated tables take their `static` from
      `SSV6XXX_NG_TABLE` (default `static`, exactly as shipped) so
      `phy_tables.c` can instantiate the single writable copy that `init_hw()`
      patches;
    * `regs/ssv6200_common.h`: the enum entry `SOC_EVT_TXLOOPBK_RESULT` is
      pruned (the driver has no loopback path); it sat immediately before
      `SOC_EVT_MAXID`, so no event value shifts.
      `SSV6XXX_HOST_CMD_WATCHDOG_START/STOP` were pruned in an earlier
      revision, which renumbered `SSV6XXX_HOST_CMD_WSID_OP` from the
      firmware's 8 to 6; with the hardware-crypto port (§5.8) they are
      restored and the vendor numbering holds again. The driver still never
      sends the watchdog commands themselves (§5.6).
    `regs/ssv6200_reg.h`, `_aux.h` and `cabrio.h` are unmodified (whitespace
    reformat only).
15. **The RX drain reads `INT_STATUS` + `CARD_PKT_LEN` as one logical
    snapshot** (`ssv6xxx_ng_rx_peek_status()`), but the transport stays the
    vendor's CMD52s: a CMD53 across the Fn1 registers (0x08..0x11) was tried
    to merge the peek and the per-frame gate into one bus transaction and
    **measured rejected by the hardware** (timeout −110 at probe, 2025) —
    expected in hindsight: those registers live in the CCCR/FBR region,
    where the SDIO spec allows no CMD53 (only the data/register windows at
    0x10000/0x10020 accept it). The burst path and its probe-time golden
    check were removed; what remains of the attempt is structural: the drain
    consumes one snapshot per step, and no other path issues a `CARD_PKT_LEN`
    read of its own (the length travels with the snapshot), so the drain costs
    no extra bus traffic.
16. **No `struct ieee80211_sta *` is retained past the callback that handed
    it over.** `.tx()` captures the `d->sta[]` slot index into `skb_info`/
    `ampdu_hdr` (a frame can sit parked in TX flow control far longer than
    the station lives: mac80211 zeroes `drv_priv` in `sta_remove()` and
    RCU-frees the station afterwards), the station address is stored by
    value in the slot, and `tx_fill_desc()` resolves the WSID through the
    device-lifetime slot (`SSV6XXX_NG_STA_IDX_NONE` → wsid `0x0f`). The
    vendor keeps `ieee80211_sta *` in its `SKB_info_st`.
17. **The probe allocator never frees a failed allocation.** The vendor's
    allocator-probe loop frees `temp[i]` even when `ssv6xxx_pbuf_alloc()`
    returned 0 (`smac/init.c`), which acts on packet-buffer ID 0 — the WSID 0
    buffer — corrupting `page_count`/`tx_page_available` exactly when the
    memory is exhausted. Failed probe allocations are skipped here. Page
    accounting stays vendor parity: `page_cnt` is computed from the size
    before the 4-byte padding, like `ssv6xxx_pbuf_alloc()`.
18. **`ieee80211_stop_tx_ba_cb_irqsafe()` is kept** despite the AGENTS.md
    rule against the `_irqsafe` variants: it is the only stop callback this
    kernel exports (there is no public `ieee80211_stop_tx_ba_cb()`), and in
    the vendored 7.3.4 it defers through `wiphy_work_queue`
    (`net/mac80211/agg-tx.c`), not through a tasklet — the “no tasklet”
    rule is honoured. `ieee80211_rx_irqsafe()`/`ieee80211_tx_status_irqsafe()`
    remain unused. The same applies to the `->start` path, which returns
    `IEEE80211_AMPDU_TX_START_IMMEDIATE` instead.
19. **Sleeping waits instead of busy-waits** where the context allows it
    (probe, `->start`, `->config`): `mdelay(50)` after INIT_CALI, the 1 ms
    channel-lock retry delay and the 10 ms PMU-wakeup pulse run through
    `msleep()`/`usleep_range()`. The
    intervals are unchanged; only the CPU burn is gone.
20. **The patched PHY/RF tables are per device.** The vendor keeps
    `phy_setting`, `asic_rf_setting`, `phy_info_tbl` and `init_iqk_cfg` as one
    writable copy in `smac/dev_tbl.c` and patches them in place inside
    `ssv6xxx_init_hw()`, so a second adapter of a different revision inherits
    its predecessor's RF patch, crystal type, TX gain setting and regulator
    choice. Here `ssv6xxx_ng_tables_alloc()` (init.c, called from
    `ssv6xxx_ng_alloc_buffers()` before the first `init_hw()`) `kmemdup()`s
    them into `struct ssv6xxx_ng_hw`, `init_hw()`/`do_iq_calib()` patch and
    upload `sh->phy_setting`/`sh->asic_rf_setting`/`sh->phy_info_tbl`/
    `sh->iqk_cfg`, and `ssv6xxx_ng_tables_free()` releases them with the SDIO
    buffers. `phy_tables.c` keeps the pristine templates (they must stay
    writable `.data` for `check_writable.sh`, so they are not `const`), and
    because nothing patches them any more the per-probe state is also
    reproducible — the vendor's second `init_hw()` accumulates patches on top
    of the first. `generic_deci_tbl` and `wifi_tx_gain` are read-only and stay
    shared.
21. **MAC-address registers are written with the width the field has.** The
    vendor copies a 6-byte address to `u32` and writes the second half
    (`smac/init.c:998,1000`, `smac/dev.c:3264`), so `ADR_STA_MAC_1` and
    `ADR_BSSID_1` receive two bytes read past the array in their reserved
    upper half (the live fields are `MAC[47:32]`/`BSSID[47:32]`, mask
    `0x0000ffff`) — an out-of-bounds read whose value the hardware ignores.
    This driver uses `get_unaligned_le16()` for `MAC_1`/`BSSID_1` and for the
    `ADR_PEER_MAC0_1` half of a WSID address, leaving the reserved bits at 0.
    Behaviourally identical on the compared bits.
22. **The `stats` file is removed explicitly** in
    `ssv6xxx_ng_mac80211_unregister()`, *before* `ieee80211_unregister_hw()`.
    The file exists only when the kernel is built with `CONFIG_DEBUG_FS`:
    unlike `wiphy->debugfsdir` (unconditional in `cfg80211.h`), the whole
    export is dead code without it — `debugfs_create_file()` is then a stub
    returning `ERR_PTR(-ENODEV)`, leaving the `DEFINE_SHOW_ATTRIBUTE()` show
    callback and fops unused — so `debugfs.o` is not built at all and
    `debugfs.h` provides no-op stubs. The vendor has no debugfs entry.
    The removal is explicit for legibility, not for safety: `wiphy_unregister()`
    would remove the same file through
    `debugfs_remove_recursive(rdev->wiphy.debugfsdir)`
    (`net/wireless/core.c:1340`) inside `ieee80211_unregister_hw()`, still
    before `ieee80211_free_hw()` frees the private data. Doing it here keeps the
    file available exactly as long as the device is, next to
    `d->registered = false`.
    No `seq_file` of our own and no driver-side refcount are needed, because
    debugfs protects the fops for as long as an fd exists:
    `debugfs_create_file()` installs a proxy (`fs/debugfs/file.c:483-491`)
    whose `full_proxy_open_regular()` holds the `debugfs_file_get()` reference
    and `fops_get()`s the module for the fd's lifetime (`file.c:434-481`);
    `full_proxy_read()` calls `debugfs_file_get()` *before* the real fops and
    returns `-EIO` once the dentry is unlinked (`file.c:337-346`, `131-141`), so
    the show callback is unreachable after the removal; `debugfs_remove()`
    drains `fsd->active_users` first (`inode.c:779-789`, `695-759`); and
    `full_proxy_release()` runs the real `release` unconditionally
    (`file.c:413-431`) to free the `single_open()` state (`fs/seq_file.c:611-618`).
    `m->private` is left dangling by debugfs, but nothing dereferences it after
    the removal — that shape was only reachable on pre-5.8 kernels, before the
    proxy and the removal wait. The protection is opt-out: registering this
    file through `debugfs_create_file_unsafe()` or with raw fops would make the
    staleness the driver's problem again.

23. **A-MPDU containers are sized on the firmware's free pages, not only on the
    static pool.** The vendor's `SSV_GET_MAX_AMPDU_SIZE()` is
    `tx_page_available / ampdu_divider`, with `tx_page_available` a counter it
    decrements per host-side TX pbuf allocation. This driver allocates no TX
    pbufs on the host (frames go straight to SDIO), so that counter is
    effectively constant and every container was sized at half the 126-page
    MMU whatever the firmware actually had free. Since the firmware returns an
    aggregate's pages only when it completes it, an aggregate larger than the
    free pool cannot be written at all: measured 2026-12, the drain wrote one
    aggregate per round (`tx_frames` ≈ 330/s, ~31 Mbit/s) and logged
    `q1 held back: 15680 bytes need 62 pages, have pages 47` in between, and a
    TCP ACK behind such an aggregate waited for it. The drain now publishes the
    free count it reads each round (`sh.tx_page_free`, `WRITE_ONCE`) and
    `ssv6xxx_ng_ampdu_max_container()` takes the smaller of that and
    `tx_page_available / ampdu_divider`, floored at
    `SSV6XXX_NG_AMPDU_MIN_PAGES` so a momentarily empty pool yields a small
    aggregate held back by `hci_xmit()` instead of a container too small for
    any MPDU (which the aggregation would drop, §5.7). The divider still caps
    the aggregate at half the pool, as the vendor intends.
    **This also fixed the bidir wedge** (2025-11, reproduced 2026-12 with
    `iperf3 --bidir` and the stall-probe dump in hand; see todo.md): the
    over-sized aggregates over-committed the firmware's page pool, so the
    drain sat on frames it could not write while the bidirectional load kept
    asking for more, and the card eventually stopped answering — no BA, no
    beacon, `RX session stopped` on beacon loss. Since the sizing change the
    wedge has not recurred on hardware, `tx_stalls` stays 0 and the probe has
    nothing to sample.

24. **Seven info-level lines, everything else dynamic-debug only.** The vendor
    logs nothing useful by default (75 bare `printk()` calls, one `dev_dbg` in
    the whole driver) and its efuse/init dumps are unconditional `printk()`, so
    a production `dmesg` is either silent or unreadable. Here the split is
    fixed: `chip:`, `efuse:`, `mac:` and `phy:` in probe, `firmware:` and
    `ifup: done` in `->start`, `ifdown: done` in `->stop` — one line each, one
    fact each, so `dmesg` alone identifies the part, its revision, the address
    it uses, the RF configuration it programmed and the firmware that booted
    (§8). Everything else — every register/SRAM access, the RX/TX rings, the
    A-MPDU state machine, the stall probe, and both hex dumps — is `dev_dbg()`
    or `print_hex_dump_debug()`. The dumps in particular must not use
    `print_hex_dump()`: it writes to the ring buffer at `KERN_DEBUG` and shows
    up in `dmesg` with dynamic debug off, which is exactly what a dump must not
    do. The vendor has no equivalent of any of these lines.

25. **The SDIO bus clock belongs to the SDIO stack, not to the driver.** The
    vendor sets it itself: `ssv6xxx_set_sdio_clk()` pokes `host->ios.clock`
    and calls `host->ops->set_ios()` straight into the host controller — 25
    MHz during the firmware download, 50 MHz afterwards
    (`hwif/sdio/sdio.c:1067`, called from probe,
    `ssv6xxx_sdio_load_firmware()` and `ssv6xxx_high_sdio_clk()`), with a
    `msleep(20)` after each change. That pokes past the mmc core, which keeps
    its own `ios` state (bus timing, drive strength, re-tuning/phase
    requirements, the host’s real limits) and never learns the clock changed,
    so it is not done here: the card runs at whatever the SDIO stack
    negotiated (DT `max-frequency` / the mmc host configuration) and the
    driver only reads it back for the `ifup: done` line
    (`ssv6xxx_ng_bus_clock()`). Consequence to keep in mind: the firmware
    download also runs at that clock, where the vendor ran it at 25 MHz — if
    a download fails on a board whose host runs faster than the boot path
    tolerates, lower `max-frequency` in the DT rather than reintroducing the
    poke.

26. **The RX drain takes its gate and staged length from one register read, not
   from three byte reads.** The vendor reads `INT_STATUS` and the two
   `CARD_PKT_LEN` bytes one CMD52 at a time (`hwif/sdio/sdio.c`), which here is 3
   of the 4.4 bus requests a received frame cost. The drain reads
   `ADR_SYSTEM_INFORMATION_REG` instead (`GET_RX_PACKET_LENGTH2` in bits 0-15,
   `RX_INT1` in bit 16): an address write plus a data read, so 2 requests, on the
   same register window the TX drain uses for `ADR_TX_ID_ALL_INFO`. The deviation
   is on the bus, not in the protocol: the values are the ones the vendor reads,
   from the register its own header defines them in. Those two fields are defined
   but read by no vendor code, so they were proven on hardware before being
   adopted — every snapshot of a measured session compared against the byte reads,
   zero disagreements — and that evidence is what replaced the fallback path
   (§5.1).
27. **TX power is applied at runtime, not once at probe.** The vendor writes
   `ADR_TX_GAIN_FACTOR` once (`smac/init.c:1274-1295`) and has no regulatory
   handling at all — no reference to `power_level` or `max_reg_power` — so
   `iw set txpower` cannot work there either. Here
   `ssv6xxx_ng_apply_tx_power()` (`init.c`) maps the power target — the minimum
   of `hw->conf.power_level` (channel ceiling, user setting) and the vif's
   `bss_conf.txpower` (`iw set txpower` with `NL80211_FEATURE_VIF_TXPOWER`) —
   onto the vendor's own 15-row table (`wifi_tx_gain[]`, level 0
   loudest, ~0.5 dB per step) and rebuilds the register value from the revision
   default so level 0 stays bit-exact. Called from the end of `set_channel()`,
   from `->config` on `IEEE80211_CONF_CHANGE_POWER` and from
   `bss_info_changed()` on `BSS_CHANGED_TXPOWER`; the `tx_gain_gn`/`tx_gain_b`
   parameters keep the vendor's "0 = do not override" and can only make it
   quieter. Measured 2026-12-11 on an RK322x: `set txpower fixed 1500` writes
   `0x565b565b` (row 6) and `iw dev info` reports 15 dBm through
   `get_txpower()`. Re-sending `INIT_CALI` from the same path was tried and
   reverted: on a live link it left the radio receiving and barely transmitting
   (5602 RX vs 39 TX packets, no bus error, DHCP never completed), so the
   calibration stays once per `->start()` (§4).
28. **The probe-time PMU wakeup is not gated on `CONFIG_PM`.** The vendor
   compiles `ssv6xxx_do_sdio_wakeup()` (`hwif/sdio/sdio.c:1312`) only inside its
   `#ifdef CONFIG_PM` block, but the pulse on `REG_PMU_WAKEUP` (0x01, 10 ms,
   0x00) is a chip wakeup, not a power-management callback, and the vendor's own
   `interface_reset()` sends the same pulse with no such guard. Tying a probe
   step to a kernel configuration would drop it silently on a `CONFIG_PM=n`
   build, so `ssv6xxx_ng_probe()` always sends it (§2.1, step 2).
29. **Suspend/resume do not touch the SDIO clock.** The vendor drops it to 25 MHz
   in `ssv6xxx_sdio_suspend()` (`ssv6xxx_low_sdio_clk()`) and raises it back in
   `ssv6xxx_sdio_resume()` (`ssv6xxx_high_sdio_clk()`), poking
   `host->ios.clock` and calling `host->ops->set_ios()` behind the mmc core's
   back. The clock belongs to the SDIO stack here — device-tree
   `max-frequency` and the host configuration — exactly as `bus_clock()`
   already argues for the running interface (§5.1), so the PM callbacks leave it
   alone and only read it for the log.
30. **A missing host PM capability does not fail the system suspend.** The
   vendor returns `-EINVAL` when the host does not advertise
   `MMC_PM_KEEP_POWER`, which aborts the whole suspend for a device-tree
   property (`keep-power-in-suspend`); a failed `HOST_CMD_PS` write does the
   same there. Here both are logged (`pm: host cannot keep the card powered`
   at warning level, `pm: suspend: PS command failed` at error level) and the
   suspend proceeds: without the capability the card is power-cycled, and the
   `->start()` that follows the resume rebuilds the firmware from scratch
   either way (§2.5). The driver cannot re-probe the SDIO function from inside
   its own PM callback, so a card that lost power *and* is not re-enumerated by
   the mmc core surfaces as a failed `->start()`, not as a hung resume.

## 8. Verification

* `./build.sh tests` — 314 assertions in `ssv6xxx-ng/tests/test_main.c`
  (323 with `-f` over the real image):
  firmware layout/checksum golden values (including the real 81176-byte
  image) and the identification strings it carries (`V7.6.0`,
  `Nov  6 2017`, `09:17:27`), plus `ssv6xxx_ng_fw_ident()` behaviour on an
  image without the markers, on one with no build stamp, and on every prefix
  of a synthetic image (the scan must stay inside the length it was given), rate mapping both ways (`rate_hw_to_mac` for RX and
  `rate_hw_to_tx` for the tx status chain, with its `IEEE80211_TX_RC_*`
  encoding), `frame_hdrlen()` combinations,
  `non_ht`/`ht` frame durations, the TX power level mapping
  (`test_tx_level()`: 0.5 dB steps below the anchor, level 0 above it, the
  `IEEE80211_UNSET_POWER_LEVEL` case and the `max_level` clamp), efuse decoding
  (blank map, R-cal + MAC,
  `addr_increase_copy()`), and layout guards on the vendor structures
  (descriptor = 80 bytes = `TXPB_OFFSET`, RX descriptor + PHY info = 36,
  `ssv6xxx_ch_cfg` = 12, `ssv6xxx_iqk_cfg` = 28, PHY info tables 39/39/8),
  plus the hardware-decryption layout/address guards (`test_sec_layout()`:
  `ssv6xxx_hw_key` = 48, `ssv6xxx_hw_sta_key` = 52, `ssv6xxx_hw_sec` = 560,
  group area = sta_key area start, vendor pairwise/group address formulas,
  sta_key header-word nibbles),
  plus the A-MPDU golden vectors: delimiter half-CRC/CRC (vendor values
  `{00,00}→0x14`, `{ff,ff}→0x30`, `{68,00}→0x80`, `{64,00}→0x1f`,
  `{80,06}→0x58`), the `{reserved,length}` delimiter word, the SSN→bit-index
  walker with its 4096 wrap, retry-ladder shape and
  `ampdu_max_transmit_length[]` spot checks (15→4600, 19→27700, 22→46200,
  23→5100, 30→51300, 31→4600, 38→46200), single-MPDU vs `rc_params[]` duration
  equivalence, and the BA/notification layout guards.
* `./build.sh module` — clean at `W=1`, ARM EABI5 `.ko`, md5 printed.
* `./build.sh check` — every cfg80211-referenced / `init_hw()`-patched table
  lands in a writable section.
* **Measured throughput, post-§7.23 (RK322x, HT20 1x1, minstrel_ht, no
  encryption), 2026-12** — `iperf3` over 10 s, three runs:

  | test | result | retransmissions |
  |---|---|---|
  | downlink only (`-R`) | 29.4 Mbit/s received (31.6 sender) | 0 |
  | bidir, downlink stream | 29.5 Mbit/s sent / 26.2 received | 0 |
  | bidir, uplink stream | 5.1 Mbit/s (cwnd pinned at 175 KB) | 0 |

  The downlink is unchanged from the pre-change reference (30.7 Mbit/s alone,
  todo.md) - the container sizing costs nothing on the path it does not touch -
  and the bidir wedge is gone: ~35 Mbit/s combined, `tx_stalls 0`, no
  disconnect. The uplink share in bidir is airtime, not driver scheduling:
  `tx_work_ns` stays near idle (0.27 s over a 10 s run) while the medium is
  held by the downlink.
  Per-frame cost of the RX path, from the same counters: `rx_work_ns /
  rx_frames` ≈ 232 µs and `rx_deliver_ns / rx_frames` ≈ 60 µs. At 29 Mbit/s
  (≈2400 frames/s of 1500 B) the SDIO read stage runs at ~60 % duty, which is
  the ceiling to watch for before touching the RX path: the four SDIO requests
  per frame (INT_STATUS + two `CARD_PKT_LEN` bytes + the payload) are the
  protocol floor, not a driver inefficiency (§5.1).
* On-target acceptance (RK322x, `dmesg -n 8`,
  `echo 'module ssv6xxx_ng +p' > /proc/dynamic_debug/control`):
  `modprobe` → the four info-level identity lines (`chip:`, `efuse:`, `mac:`,
  `phy:`, §8.2) and nothing else; `ip link set up` → `firmware:` and
  `ifup: done`, `ip link set down` → `ifdown: done`; `iw phy` shows 1–14 and HT20
  MCS0–7; `iw dev wlan0 scan` with plausible dBm; `wpa_supplicant` WPA2-PSK,
  DHCP, `ping -f` + `iperf3` with the interface staying up (there is no
  host-side watchdog to restart it, §5.6); `ifconfig
  wlan0 down/up` twice then `rmmod` clean; `firmware_name=missing.bin` and a
  corrupted image fail with one `dev_err` and no oops. Extra check for the
  per-start `init_mac()` (§2.2): a down/up cycle must show the `mac:` lines again
  (soft reset, packet-buffer allocation) and still associate and pass traffic;
  `ampdu=0` must show no `ampdu:` session lines at all (§3).
* Hardware-decryption acceptance (RK322x, §5.8, **pending**):
  1. WPA2-PSK (CCMP) with `hw_decrypt=1`: association, DHCP, `iperf3` both
     ways; `dmesg` shows `sec: pairwise key`/`sec: group key` installs and
     `sec: WSID op` messages, and no decrypt-failure garbage in the traffic;
  2. same network with `hw_decrypt=0`: identical behaviour, no `sec:` lines;
  3. WPA1/TKIP network with `hw_decrypt=1`: association and traffic, the
     *pairwise* TKIP path (the group key is already confirmed on a mixed-mode
     AP, §5.8). The MIC is engine-stripped and unverified — no MIC-failure
     countermeasures and no replay check: a documented tradeoff, not a test
     outcome;
  4. `wpa_cli reassociate` and a deauth/reconnect: `DISABLE_KEY` resets the
     SCRT types to `ME_NONE` and the next association re-installs cleanly;
  5. WEP network with `hw_decrypt=1`: mac80211 software crypto still works
     (no `sec:` installs, protected frames passed up untouched);
  6. broadcast reachability with `hw_decrypt=1`: ARP/DHCP renewals (group
     frames) arrive decrypted — the group path is the one the pairwise test
     exercises least.
* A-MPDU acceptance (RK322x), after `echo 'module ssv6xxx_ng +p' >
  /proc/dynamic_debug/control`:
  1. probe log shows `ADR_MTX_MISC_EN` bit 5 set and its read-back;
  2. WPA2-PSK association then `iperf3 -c <ap>`: throughput not below the
     pre-A-MPDU baseline, `iw dev wlan0 station dump` shows HT bitrates, and
     `dmesg` shows `ampdu: tid N start/operational` with aggregate counts and no
     BA-mismatch lines;
  3. `iperf3 -R` exercises the RX BA session: `ADR_BA_CTRL = 0xb` at
     `RX_START`, RX does not stall;
  4. `modprobe ... ampdu=0`: association and traffic work as before, with no
     `ssv6xxx_ng: ampdu:` lines and a single rate in `iw dev wlan0 link`;
  5. `ifconfig wlan0 down/up` twice then `rmmod`: no oops, no WARNING, no
     "parked MPDU" leak;
  6. weak-signal run: the retry path recovers frames, `skbuff_head_cache` in
     `slabinfo` stays stable, no WARN from the window walker;
  7. `dmesg | grep -c 'BA ssn'` grows during the run and `grep -c 'timed out'
     stays at 0 — the peer answers and the window drains.

Measured validation (RK322x, campaign after the 2024-12 bug sweep + the
ordered-workqueue two-stage RX refactor):

* **uplink TCP aggregated: 17.1–18.4 Mbit/s stable** (0–2 retransmits),
  cwnd grows to ~500 KB with no collapse; the pre-fix module collapsed
  progressively to ~1 Mbit/s (stuck retry queue) and `ampdu=0` tops at
  ~14 Mbit/s — aggregation is now +30 % over the non-aggregated path and on
  the 18.1 Mbit/s baseline.
* **downlink TCP: 21–24 Mbit/s stable**, 0 retransmits; `rx bitrate` from the
  peer MCS 5–7.
* **bidir: uplink starves to ~0.6–1 Mbit/s while downlink runs 21–24** —
  reproduced identically with `ampdu=0`, with the HCI serving TX regularly
  (no kick stall) and zero `no BA` in the log: the loss is airtime
  contention under a saturated downlink (half-duplex), not a driver path.
* **`BA idx out of range` bursts (3–5 tail SSNs per aggregate)**: the peer's
  64-bit bitmap cannot mark the aggregate tail beyond `BA ssn + 63`; those
  MPDUs go RETRY and are acked by the following BA (see `todo.md`,
  optimisation candidate). Vendor parity.
* **reassociation stress: 10/10 `wpa_cli reassociate` between 15 s `iperf3`
  runs** — every run completes, no oops/WARNING; 7/10 runs at 17–18.4 Mbit/s
  with ≤2 retransmits, 3 runs with transient loss episodes (13–24
  retransmits) whose pattern needs the per-session `stop:` summaries to
  attribute (renegotiation vs interference).

### 8.1 Reading the A-MPDU logs

`ampdu=1` (the default) logs every state transition at `dev_dbg`, one line
each — except the three that repeat once per aggregate, which are
`dev_dbg_ratelimited` (§8.3 says why; the table marks them):

| Line | Means |
|---|---|
| `ampdu: ADR_MTX_MISC_EN = 0x…, delimiter CRC auto-check set` | `init_mac()` ran, the hardware validates delimiter CRCs. Absent with `ampdu=0`. |
| `ampdu: tid N start for <mac>` / `tid N operational for <mac>, buffer 64` | BA session negotiated by mac80211 (triggered by TCP traffic, not by association). |
| `ampdu: tid N sent aggregate: 8 MPDUs, 11234 bytes, ssn 512..519, window 8/64` | **the aggregation proof**: how many MPDUs went out in one A-MPDU and how full the 64-slot window was. `dev_dbg_ratelimited` (10 lines per 5 s per site): the first aggregates of a burst show the size, the totals come from debugfs `tx_frames`/`hci_rounds` (§7.22). |
| `ampdu: tid N mark 8 MPDUs SENT (ssn 512..519)` | the aggregate reached SDIO and is now tracked in the window with a timestamp. Absence of this line means `tx_status_done()` never saw the container. Ratelimited like the line above; whether the aggregate is tracked is answered by the BA / no-BA line that follows. |
| `ampdu: tid N BA ssn 512: 8 MPDUs, 7 acked` | the firmware returned a BlockAck; 7 of 8 MPDUs acked, 1 will be retried. **This is the line that proves TX aggregation works end to end.** Ratelimited: `ba_mpdus`/`ba_acked`/`ba_retry` carry the totals the log drops. |
| `rx: control frame stype 0x90 (…)` | a block ack reached the host (added for the on-air investigation: without this and without `BA ssn`, no BA is delivered at all). |
| `ampdu: tid N no BA for 1 MPDUs: asked 17, firmware tried 17/17/17, seq: 8` | the firmware gave up: the rate **we asked for** next to the rates it says it tried, and the sequence numbers it put on air. A `(MISMATCH: chip retries on its own)` marker means the chip is not using the rate mac80211 chose — the only situation in which the vendor `rc_params[]`/`tx_report` machinery would buy something over minstrel_ht. |
| `ampdu: tid N no BA for 8 MPDUs` | the 800 ms path fired; those MPDUs were re-sent. |
| `ampdu: tid N ssn S timed out after 8xx ms` | a SENT MPDU never got a BlockAck. |
| `ampdu: tid N rate R is not aggregatable` | mac80211 dropped to a legacy rate; the TID was flushed as single MPDUs (expected on a bad link). |
| `ampdu: tid N flushed M MPDUs as singles` | the contiguous-SSN or legacy-rate fallback; the window is empty afterwards. |
| `ampdu: tid N out of range` | a data frame whose QoS control field carries a TID of 8..15 (mac80211 masks it for frames it builds itself, an injected frame keeps it). The frame takes the single-MPDU path: the per-TID state has 8 entries and indexing it with 8..15 would run past `ampdu_tid[]`. |
| `ampdu: ADR_BA_CTRL = 0xb (TA <mac> tid N ssn N)` | RX BA session programmed (`RX_START`). |
| `ampdu: RC report wsid N (mac): M MPDUs, A acked, T attempts at rate R, ack_signal 0x…` | the firmware answered `SOC_EVT_RC_MPDU_REPORT` (at most one per station per 40 ms, §5.7) with its counters for the **interval** since the previous report: `M` MPDUs, `A` acked, `T` transmissions at firmware rate `R` (measured 2026-12: 24–55 MPDUs, `M == A`, `T` 0–8 above `M`, one report per ~51 ms). **Diagnostic only**: the frame was already completed on its SDIO write. `ack_signal` is printed raw because it decodes to nothing. The event id also proves the `SOC_EVT_*` enumeration is not shifted (`host event 2`). |
| `rx: host event N (NAME) seq S len L` | one line per firmware `HOST_EVENT`, before any dispatch: `N` is `evt->h_event`, `NAME` its symbol from `regs/ssv6200_common.h` (`unknown` when no branch handles it), `S` the firmware's event sequence number, `L` the event length. **The only way to learn which events this firmware sends at all** — in particular whether any of the unhandled enumeration values (`GET_REG_RESP`, `LOG`, `USER_END`, and `CMD_RESP`/`SCAN_RESULT`/`DEAUTH` in a `USE_CMD_RESP` build) ever appears. `SOC_EVT_NOA` is deliberately **not** decoded: `regs/ssv6200_common.h:274` lists it inside a `CONFIG_P2P_NOA` block this build does not define, and defining it would shift `SOC_EVT_USER_END` and every later entry by one, mis-dispatching `RESET_HOST`/`WATCHDOG_TRIGGER`; a P2P firmware's `NOA` is the number `USER_END` has here, so the raw id is logged instead of a guessed name. Events are sparse, so turning the module's dynamic debug on does not flood the ring. |
| `hci: TX stalled NNNNms (probe K/10): pages U/U ids U/U txq0..3 U/U/U/U txq4 U (id threshold U)` | the stall probe sampled a drain that has made no progress for ~1 s with frames still queued (§5.3). `pages`/`ids` are the firmware's own use counters from `ADR_TX_ID_ALL_INFO`/`_INFO2` and `txqN` the room it reports per queue. **Rising `pages` across samples = page leak (firmware never released them); constant `pages` with `ids` at the threshold = ID leak; both frozen with the backlog growing = the firmware stopped draining altogether.** |
| `hci: backlog A/B/C/D/E frames, hci_start N` | the per-hardware-queue backlog at the same sample; a queue with a backlog and 0 written frames is where the drain is stuck. |
| `hci: qN held back: N bytes need P pages, have pages U ids U qleft U budget U` | `dev_dbg` (needs `dynamic_debug` on the module): *why* `hci_xmit()` stopped while a stall is in progress — firmware pages, IDs, per-queue space, or the `tx_burst_pages` budget (the last is the normal pacing path). |
| `ampdu: <mac> missed N MPDU reports` | legacy of the (now removed) park mechanism: with nothing parked this line is never emitted. Kept in the table until the machinery is fully pruned. |
| `ampdu: tid N stop: M MPDUs in A aggregates, P offered but not aggregated, R retries (AR aggregate retries), B BA, D dropped, in flight F` | per-session summary, printed when the TID leaves `OPERATION`. **`A > 0` and `M/A > 1` is the A-MPDU working; `A == 0` with `P > 0` means everything went out as single MPDUs** (look at the `rate … is not aggregatable` lines above it). |

The lines that repeat **once per aggregate, once per drain round or once per
RX drain pass** are `dev_dbg_ratelimited` (10 lines per 5 s per site, kernel
default): `sent aggregate`, `mark N MPDUs SENT`, `BA ssn`, `hci: N frames
handed to sdio` and `rx: nothing pending`. They describe steady state, not an
event, and a per-aggregate printk competes with the workqueue that reads the
bus (§8.3). Lines that describe an *event* stay unlimited: BA/no-BA per
aggregate outcome (they fire when there is something to explain), the stall
probe (§5.3), the per-MPDU BA-walk anomalies and everything on probe/ifup.

Quick counters (the ratelimited lines above are **lower bounds** — for exact
numbers read the debugfs `stats` file, §7.22):

```sh
cat /sys/kernel/debug/ieee80211/phy0/ssv6xxx-ng/stats | grep -E 'tx_frames|hci_rounds|ba_mpdus|ba_acked|ba_retry'
dmesg | grep -c 'ssv6xxx_ng: ampdu: tid .* BA ssn'           # block acks received (capped)
dmesg | grep -c 'ssv6xxx_ng: ampdu: .*not aggregatable'      # single-MPDU fallbacks
dmesg | grep    'ssv6xxx_ng: ampdu: tid .* stop:'            # per-session summary
dmesg | grep    'ssv6xxx_ng: hci: TX stalled'                # stall probe samples
```

An aggregate of exactly **1 MPDU** is normal at the start of a burst (the
vendor's "aggregate in time" rule) and when the peer's window is still filling;
a steady stream of 1-MPDU aggregates with a low `iperf3` throughput means the
frames are not queueing up. Raise the offered load (two parallel streams) before
concluding anything.

### 8.2 Reading the default log (info level)

With dynamic debug off, one `modprobe` → `ip link set up` → `ip link set down`
cycle prints exactly seven lines (`sdio.c`, `efuse.c`, `init.c`, `firmware.c`,
`main.c`), eight on a part with a blank efuse:

| Line | Meaning |
|---|---|
| `chip: <rev> (identity 0x…), id '<16 chars>', tag 0x…` | revision ops in use (resolved from the efuse chip identity, §6), the `ADR_CHIP_ID_3..0` ASCII factory tag and the 64-bit `ADR_IC_TIME_TAG_0/1` IC lot/timestamp |
| `efuse: mac <addr>, r_cal 0x… sar 0x… xtal_off 0x… txp1 0x… txp2 0x…` | the decoded efuse map, i.e. what the part was calibrated with (`cfg.r_calbration_result`/`sar_result`/`crystal_frequency_offset`/`tx_power_index_1/2`). All zeros means the map carries no calibration; a blank efuse additionally prints `efuse: blank map, no MAC or calibration data` before the `chip:` line |
| `mac: <addr> (efuse\|module parameter\|vendor default)` | the address the interface actually uses and where it came from (§3) |
| `phy: crystal N MHz, declared EIRP N dBm, <DCDC\|LDO> regulator, TX gain gn/b N/N[(chip default)], TX_SCALE 11b 0x… 11b_0d5 0x… 11g 0x… 11g_0d5 0x…, default channel N` | the declared `max_power` (§4: the `tx_max_eirp_dbm` parameter) and what `init_hw()` programmed: `TX_SCALE` is the four bytes of `ADR_TX_GAIN_FACTOR` (`GET_TX_SCALE_*`), the revision default with the `tx_gain_gn`/`tx_gain_b` rows applied. The per-band efuse offset (`txp1` ≤ ch 7, `txp2` above) is added per channel at debug level, `phy: ch N locked (vtune 0x…), TX gain offset …` |
| `firmware: '<name>' V7.6.0 built Nov  6 2017 09:17:27, N bytes, checksum 0x…` | what was downloaded and self-checked; the identification is parsed out of the image (§5.2) and the line drops that part if a build has no strings |
| `ifup: done, firmware v16380, channel N, tx power N dBm (level N), bus N Hz` | the version that actually booted (the gate in §5.2 accepted it), the tuned channel, the TX power mac80211 asked for and the gain level §4 programmed for it, and the SDIO clock it ended up on. A plain `ip link set up` has no channel yet, so no `power_level` either: the line then says `tx power unset` and the radio runs on the chip default. Later power changes are logged at debug level (`phy: TX power target … dBm, level …`), so `iw set txpower` adds no info-level lines |
| `ifdown: done, channel N` | the channel the radio was still tuned to when `->stop` ran |

Everything else needs `echo 'module ssv6xxx_ng +p' > /proc/dynamic_debug/control`:
the register window (also needs `regs_trace=1`, §3 — off by default, §8.3),
SRAM/frame traffic, the A-MPDU state machine (§8.1), the stall probe,
the per-channel `phy:` lines (one per channel change, so silent by default —
a scan sweeps 13 of them), the suspend/resume steps of §2.5 (`pm: suspend, host
PM caps 0x…`, `pm: suspended, card powered`, `pm: resumed, PMU wakeup sent`,
plus `ifdown: stop (system suspend)` in place of the usual `ifdown: stop`), and
the two hex dumps (efuse map, firmware image). The two PM cases that change what
the driver can do are warnings on purpose and show in `dmesg` unasked:
`pm: host cannot keep the card powered …` and `pm: resuming after a power cut
…`.
The dumps are `print_hex_dump_debug()` on purpose: `print_hex_dump()` writes to
the ring buffer at `KERN_DEBUG` and *does* show up in `dmesg` with dynamic debug
off.

### 8.3 What logging costs

Dynamic debug on the whole module is not free while traffic runs: measured on
the target, `iperf3 -R` goes from 33.1 to 3.7 Mbit/s in the same second the
module's `+p` is applied, and back when it is removed, with the receiver
sitting flat at 3.1–4.2 Mbit/s per interval.

That shape (a steady plateau, not a decaying curve) is a fixed cost per log
line being fitted into the frame budget, not radio loss. Two facts produce it:

* `dev_dbg` is a full `printk` (`lib/dynamic_debug.c: __dynamic_dev_dbg()` →
  `dev_printk_emit()`): formatting, a ring buffer reservation, and handover to
  the console printer. The vendored 8250 is `nbcon`
  (`drivers/tty/serial/8250/8250_port.c`), so the write runs on a printer
  kthread — but at 115200 8N1 that kthread drains 11.5 kB/s, i.e. **~9 ms per
  110-character line**. When it falls behind, the ring buffer fills and the
  *emitting* context pays (blocked reservation), which is the workqueue that
  also reads the bus (§5.1: `rx_work`, and the TX drain on `d->tx_wq`).
  Time spent there is the SDIO channel idle, and nothing else can use it —
  the throughput falls until the line rate fits.
* The line rate under load is dominated by the **register trace**, which one
  per-access rule puts on the frame path: `reg read 0xc000081c` is emitted by
  `ssv6xxx_ng_read_reg()` (sdio.c) for the RX snapshot
  (`ssv6xxx_ng_rx_peek_status()`), and that snapshot runs **once per received
  frame plus once per drain pass** (§5.1: 54 132 snapshots in one measured
  session). At 30 Mbit/s that is ~2900 lines/s from this call site alone —
  more than everything else together. Then, per aggregate and per round, one
  `sent aggregate`/`mark … SENT`/`BA ssn` (now `dev_dbg_ratelimited`, §8.1),
  one `hci: … frames handed to sdio`, one `rx: nothing pending`. That is why
  the register trace sits behind `regs_trace` (§3) and is **off by default**:
  with it on, the whole register window is traced — bring-up and a stalled
  drain, where the access rate is low and the sequence of addresses and values
  is the evidence; with it off, `+p` on the module during a traffic run pays
  only for the ratelimited lines above. Per-callsite silencing is still
  available for a one-off (`echo 'file sdio.c line 141 -p'` silences the read
  trace and leaves the writes traced).

Measuring it, in this order — each step separates the transport from the
driver:

```sh
cat /proc/sys/kernel/printk          # 4th field: console level 7/8 = DEBUG on the UART
cat /sys/module/ssv6xxx_ng/parameters/regs_trace   # 0 = register trace off (§3)
dmesg -n 1                           # console muted, ring buffer untouched
# rerun iperf3 with dynamic debug still ON
dmesg | wc -l                        # lines produced, minus the baseline
dmesg | grep -c 'rx: nothing pending\|frames handed to sdio'
```

Throughput back to ~30 Mbit/s with the console muted means the cost is the
console transport, not the driver's own accounting; still ~4 Mbit/s means the
line rate itself is too high and the offending site has to be ratelimited,
grouped or moved to a tracepoint. With `regs_trace=0` the register trace is out
of the count entirely, so a residual flood is one of the ratelimited sites
(bump it back on to confirm the parameter is what moved).

Consequences for use: enable debug at `func`/`file` granularity, not
module-wide, while traffic runs
(`echo 'module ssv6xxx_ng file main.c +p' > /proc/dynamic_debug/control`), and
keep `+p` on the whole module for probe/ifup work where nothing streams.
