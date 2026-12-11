# ssv6xxx-ng - not implemented

Everything here is deliberately out of scope for the current drop (see
`spec.md` for what *is* implemented) or a known gap that needs hardware work.

## Rate control

* **minstrel_ht stays.** The vendor's HT controller (`ssv_ht_rc.c`) is a fork of
  an older minstrel_ht — same `EWMA_LEVEL`, `minstrel_mcs_groups`,
  `sample_table`, `minstrel_calc_rate_ewma()` — so porting it would be a
  downgrade, not an alternative. `ssv_rc.c` (1719 lines) is a PID for the
  **legacy** rates plus the consumer of the firmware reports; only it would
  justify adapting the `rc_params[]`, and only if the chip turns out to retry
  at rates of its own.
* **`tx_report` marks one data MPDU per station per 40 ms, diagnostic-only**
  (spec.md §5.7): `tx_report` + `RSVD_0 = SSV6XXX_RC_REPORT` (vendor pair,
  smac/dev.c:2202-2204), hardware WSIDs only, **data frames only** (never
  management: the firmware never reports it, and marking auth/assoc broke
  association). The frame completes on its SDIO write exactly as the vendor
  does (`_process_tx_done()`, smac/dev.c:2116); `SOC_EVT_RC_MPDU_REPORT` is
  logged, not consumed. An earlier revision completed the parked frame from
  the report — that second ownership of the skb crashed
  (`skb_dequeue()` writing to 0x4 from `rc_mpdu_report`, on the first data
  frame after a fresh association) and was removed. Honest minstrel_ht
  feedback for **aggregated** traffic works via the BA path: MPDUs failed
  with a NO-BA event carry the tried ladder (`notify->tried_rates`) as their
  tx-status rate chain. Honest feedback for **singles** needs a different
  mechanism (below). Revisit `tx_report` for **hardware encryption** only as
  `set_key` + a key-sync queue before the enqueue (the vendor's only
  `tx_report` near `M_ENG_ENCRYPT` sits inside an `#if 0`).
* The vendor `ssv_rc.c` / `ssv_ht_rc.c` PID controllers are not ported:
  * `SOC_EVT_RC_MPDU_REPORT` is logged only: the frame was already completed
    on its SDIO write (vendor parity), and the earlier attempt to complete
    the parked frame from the event crashed. It also carries **interval
    counters**, not a per-MPDU sample (measured 2026-12, spec.md §5.7): 24-55
    MPDUs per report, one report per ~51 ms. So it cannot say whether the
    marked frame was acked, and the "complete the marked frame from the
    report" shape below needs the interval split per rate first;
  * `SOC_EVT_RC_AMPDU_REPORT` is only logged: the BA path already reported the
    per-MPDU outcomes as `IEEE80211_TX_STAT_AMPDU`;
  * `rc_params[]` is filled, but only as the fixed vendor 3/2/2 ladder with the
    HT data rate mac80211 picked — it is not adapted per rate;
  * frames that are neither aggregated nor marked `tx_report` are still
    reported as `IEEE80211_TX_STAT_ACK` when the SDIO write accepted them.

  To fix: port the vendor PID and use it to fill `rc_params[]`, and consume
  more of the firmware reports. For honest per-single minstrel_ht feedback
  without the PID, the workable shape is completing the marked frame from the
  report event — but that needs an ownership design without the FIFO
  double-owner (e.g. a one-slot-per-station stash validated against the
  hardware-queue drain, or firmware confirmation of which SSN the report
  refers to), not the parked FIFO that crashed.

## TX aggregation / A-MPDU

**Implemented and validated on hardware** (`ampdu.c`, `ampdu` module parameter,
default **on**): delimiter + CRC, 64-slot window, incremental aggregation,
BA/NO-BA handling, the vendor 3/2/2 retry ladder, the 800 ms BA timeout and one
RX BA session. See `spec.md` §5.7.

The session completes end to end: `sent aggregate` → `mark ... SENT` →
`BA ssn N: 1 MPDUs, 1 acked` for every frame, the window drains, no timeouts,
DHCP completes.

### Exercise status

1. **Aggregates larger than one MPDU — exercised.** The `iperf3` runs carry
   9–24 MPDU aggregates (`BA ssn N: 24 MPDUs, 24 acked`), the multi-slot paths
   (`_sync_ampdu_pkt_arr` with `aggr_pkt_num > 1`, `_release_frames` walking
   several entries, the bitmap walker over more than one SSN) run under load,
   including the SSN wrap at 4096.
2. **The RX BA session — exercised.** Downlink `iperf3 -R` sustains
   21–24 Mbit/s against the peer's aggregation.
3. **A peer negotiating `buf_size < 64`** — the clamp exists but has never
   fired.

### BA "idx out of range" is real loss, not a horizon overshoot (measured)

An earlier note here suspected aggregates overshooting the peer's BA bitmap and
proposed clamping `ssn + mpdu_num <= peer_ssn + 64`. Measured on hardware with
the `ba_beyond` counter (~3 % of MPDUs, about half of all RETRYs) and the
`idx out of range` trace, that is wrong: in every logged event the last MPDU
inside the bitmap sits exactly at bit 63 (BA ssn 1490 / listed 1553..1561,
BA ssn 1443 / listed 1505..1506, BA ssn 1500 / listed 1563). The peer's BA ssn
is its highest received SN minus 63, so the MPDUs past bit 63 were never
received — the tail of the aggregate was lost on the air (the same bursts show
up as `9 MPDUs, 1 acked`). Marking them RETRY is correct; no clamp is needed
and none should be added. The 6 % retry rate is channel loss. The throughput
limit seen with `iperf3 -u` is the 64-slot window filling (`ba_win_full`)
while lost MPDUs at the head wait for their retry.

### Not implemented

* **A-MSDU** inside an A-MPDU (the vendor `SSV6200_HW_CAP_AM_SDU` paths are
  not ported; `hw->wiphy->flags` does not advertise it).
* **Rate control PID**: the ladder is the fixed 3/2/2 shape at the HT rate
  minstrel_ht picked; `SOC_EVT_RC_AMPDU_REPORT` feeds nothing.
* **More than one RX BA session** (`SSV6200_RX_BA_MAX_SESSIONS == 1`).
* **A real "no aggregation" receive mode.** `ampdu=0` clears both aggregation
  capabilities, but the A-MPDU parameters ride in the association's HT
  capabilities, which mac80211 builds from `sband.ht_cap` independently of the
  flag (`ieee80211_ie_build_ht_cap()`), so an aggregating AP keeps sending
  A-MPDUs that this end then has no BA agreement for: measured 2026-12, RX
  collapses to ~1 Mbit/s in 128 KB bursts (spec.md §3). Silencing the peer would
  mean not offering 11n at all (`ht_supported = false`, 11g rates only, ~20
  Mbit/s ceiling) — a separate `ampdu_rx` knob would only move the breakage, not
  fix it. Left as is deliberately: `ampdu=0` is a TX-side A/B switch.
* **A-MPDU encryption / `USE_ENCRYPT_WORK`**: TX crypto stays in mac80211
  (the RX side is hardware-decrypted when `hw_decrypt` is on, spec.md §5.8),
  so the vendor's encrypt queue is not needed.

### Bugs found and fixed while bringing this up

Kept as a record; all were in the code *added* here, never in the vendor port.

* `tx_fill_desc()` read `skb->head` as `skb_info` on an aggregate, where it is
  an `ampdu_hdr` → NULL deref in the WSID lookup (`oops at 0x1c5`). The two
  descriptor flavours are explicit now (`tx_update_desc()` vs
  `tx_update_desc_ampdu()`).
* `ADR_RX_FLOW_CTRL` routed control frames `MACRX -> HWHCI`; the vendor
  (`Enable_AMPDU_FW_Retry`) sends them `MACRX -> CPU -> HWHCI`. Without the CPU
  leg the firmware never processed the BA.
* `ampdu_work` only enqueued: without a trailing `hci_work()` a flushed
  aggregate or re-sent retry waited for an unrelated interrupt.
* Aggregate RTS/CTS was not forced, and once forced it was set *after* the
  per-slot durations were computed, leaving a NAV computed without the RTS.
* `postprocess` ran `collect_retry()` + `send_retry()` twice in one round: the
  second pass rebuilt an aggregate with sequence numbers already on air,
  breaking the peer's block-ack agreement (`bad window head 65535`).
* The legacy-rate/non-contiguous-SSN fallback flushed the BA window
  (`aggr_pkts[]`) and re-sent already-aggregated MPDUs as single frames; the
  vendor `_flush_mpdu()` only empties the early queue and the current
  container.
* `expire()` `break`ed on the first non-`SENT` frame, a livelock: a frame in
  `RETRY` blocked the timeout of everything behind it, so the same SSN was
  re-queued every 800 ms forever and never reached `DROPPED`. It now skips
  non-`SENT` entries.
* `ampdu_hw_init()` ran *before* the MAC soft reset, which cleared the
  `ADR_MTX_MISC_EN` bit it sets.
* `tx_report` had a **second owner** for the skb (report FIFO + hardware queue),
  which produced three distinct crashes (failed enqueue, ifdown flush, full
  FIFO, and `sta_remove`). The ownership rules are now explicit (spec.md §5.7)
  and the machinery is enabled for single MPDUs — see the rate-control
  section.
* Station slots were `memset()` to zero on removal, leaving NULL `sk_buff_head`s
  that `skb_dequeue()` wrote into (`oops at 0x4`). Slots are never zeroed:
  probe/add/remove all go through `ssv6xxx_ng_ampdu_sta_fini()`, `->valid` is
  published last on add and cleared on remove, and `->sta_remove()` resolves its
  slot **by address** rather than trusting a maybe-stale `drv_priv->idx`.
  A second variant of the same crash appeared with the TX drain on its own
  workqueue: `sta_fini()`'s unlocked `skb_queue_head_init()` on a still-valid
  slot's report FIFO raced the concurrent park — every FIFO mutation takes
  `ampdu_mutex` now, and `rc_mpdu_report()` refuses a dequeued entry with a
  NULL `->next` with a logged dump instead of faulting (spec.md §5.7).
* The allocator-probe loop freed a failed `pbuf_alloc()` (returned 0): that is
  packet-buffer ID 0, the WSID 0 buffer — the vendor has the same defect. Failed
  probe allocations are skipped now (spec.md §7.17).
* The probe error path of a failed `mac80211_alloc()` went to `err_buffers`,
  skipping `deinit_mac()` (WSID packet buffers leaked in chip SRAM) and the
  band-table free; it now goes through `err_mac`/`err_mac80211`.
* The driver retained `struct ieee80211_sta *` beyond the callback that handed
  it over (`skb_info->sta`, `ampdu_hdr->sta`, the slot's `addr` pointer): the
  RX delivery could NULL-deref in `find_sta()` against a concurrent
  `sta_remove()`, and the TX drain dereferenced `drv_priv` of frames parked up
  to the 64-frame flow-control watermark — a use-after-free after the
  post-RCU station free. Everything resolves through the device-lifetime
  `d->sta[]` slot index now (spec.md §7.16).
* The mac80211 queues stopped at the 64-frame pending watermark were only
  woken from `tx_flow_control()`, reachable only when `hci_xmit()` actually
  transmitted: a drain whose every enqueue failed left the queues stopped
  forever. A wake check now also runs at the end of `tx_drain()`.
* Unaligned `*(u32 *)&byte_array[0]` register reads/writes (BSSID, station
  address, CHIP_ID ASCII) replaced with `get_unaligned_le32()`/`memcpy`.
* `ssv6xxx_ng_hci_xmit()` could return an uninitialised `tx_count` when
  called with an empty queue bound.

Still missing:

* **A-MSDU** inside an A-MPDU (the vendor `SSV6200_HW_CAP_AM_SDU` paths are
  not ported; `hw->wiphy->flags` does not advertise it).
* **Rate control PID**: the ladder is the fixed vendor 3/2/2 shape with the HT
  data rate minstrel_ht picked; `SOC_EVT_RC_AMPDU_REPORT` feeds nothing.
  Consequence: the firmware retry ladder cannot be steered per-rate.
* **More than one RX BA session** (`SSV6200_RX_BA_MAX_SESSIONS == 1`: the chip
  has one BA block).
* **A-MPDU encryption / `USE_ENCRYPT_WORK`**: TX crypto stays in mac80211
  (RX side: hardware decryption, spec.md §5.8), so the vendor's encrypt queue
  is not needed.

### Remaining known tradeoffs (reviewed, not planned)

* The software TX watermark stopped whole queues
  (`ieee80211_stop_queues()`): a bulk burst on BE stopped VO/VI too. It is
  per-AC now (`ieee80211_stop_queue()` on the crossing frame's AC),
  `flow_ctrl_status` is `fc_lock`-protected, and a wake check at the end of
  every drain covers the every-enqueue-failed case.
* The BA-stop callback stays on `ieee80211_stop_tx_ba_cb_irqsafe()` (see
  spec.md §7.18); a manual deferral through driver state would duplicate
  mac80211's `wiphy_work` machinery for no gain.
* Bus batching (merging CMD52s, fewer resource reads per TX drain) is a
  measurement-driven change, not an obvious win — the drain already reads
  `ADR_TX_ID_ALL_INFO` once per round.
* **The debugfs stats file needs no refcount of its own — checked against
  `fs/debugfs/`, nothing to do.** An earlier note here claimed that an fd
  opened *before* `debugfs_remove()` and read *after* it still reaches the show
  callback with a `->private` on freed memory. In the vendored 7.3.4 tree
  debugfs closes that window itself: `debugfs_create_file()` installs
  `debugfs_full_proxy_file_operations` (`fs/debugfs/file.c:483-491`) because
  the fops has an `->open`; `full_proxy_open_regular()` holds the
  `debugfs_file_get()` reference and `fops_get()`s the module for the lifetime
  of the fd (`file.c:434-481`); every `read(2)` goes through
  `full_proxy_read()`, which calls `debugfs_file_get()` *before* the real fops
  (`file.c:337-346`) and gets `-EIO` once the dentry is unlinked
  (`__debugfs_file_get()`, `file.c:131-141`), so the show callback is never
  reached after removal; `debugfs_remove()` waits for readers already inside
  (`inode.c:779-789` → `remove_one()` → `__debugfs_file_removed()`,
  `inode.c:695-759`, draining `fsd->active_users`); and
  `full_proxy_release()` runs the real `release` unconditionally
  (`file.c:413-431`, required: `single_release()` frees the `seq_operations`,
  `fs/seq_file.c:611-618`). `m->private` does stay dangling, but nothing
  dereferences it. The old claim described pre-5.8 debugfs, where removal did
  not wait and there was no proxy: revisit only if the kernel tree drops below
  that. The rule that does survive is to keep this file on
  `debugfs_create_file()`/`DEFINE_SHOW_ATTRIBUTE()` — registering it through
  `debugfs_create_file_unsafe()` or raw fops opts out of that protection and
  makes the staleness the driver's problem again.

### Performance work: done, and deliberately not done

Done (perf-plan lotto D; only the last item changes airtime behaviour):

* Resource-low mask decided **once** per drain round (`hci_do_tx()`'s tail)
  instead of armed-before/masked-after: one CMD52 and one `hci_mutex`
  acquisition less per TX kick.
* Resume paths iterate `soft_stopped` instead of calling
  `ieee80211_wake_queues()`; that call ran once per frame handed to SDIO and
  took `local->queue_stop_reason_lock` even with nothing stopped.
* `tx_done_work` is queued only when a frame actually landed on `d->tx_status`
  (a round of aggregates queued it for nothing).
* `ba_retry`/`ba_beyond` accumulate per BA walk and `rx_frames` per drain batch
  instead of per MPDU/frame (`atomic64_t` on 32-bit ARM = hashed spinlock, IRQs
  off).
* The per-WSID security block is wiped with `ssv6xxx_ng_write_zero_block()`
  (one host claim per 140 words) instead of 1120 `write_reg()` calls per ifup —
  this one matters since `init_mac()` now runs on every `->start`.
* A-MPDU containers are sized on the firmware's free page count as well as on
  the static pool (`ssv6xxx_ng_ampdu_max_container()`, spec.md §7.23): the
  drain no longer forms 62-page aggregates that cannot be written, and the TCP
  ACKs of the downlink are no longer stuck behind a 16 KB aggregate waiting
  for pages. **To validate on hardware**: aggregate sizes become variable
  (small while the pool is dry, half the pool when it is flush) and the
  "q1 held back" / `1 frames handed to sdio` alternation should collapse into
  rounds that write more than one frame.

Not done, and why:

* **Remaining `atomic64` counters** (`cmd52`, `cmd53_*`, bytes): one update per
  bus access, nothing to batch; a full per-CPU conversion would touch every call
  site and `debugfs.c` for ~1 µs per frame against a bus that needs ~300 µs for
  the same frame.
* **`firmware.c` `msleep(50)` × 2 and `init.c`'s INIT_CALI `msleep(50)`**: they
  can become polls on `ADR_TX_SEG` / a completion signalled by the SOC event,
  but they change boot timing on hardware and need a board to validate — worth
  tens of ms per ifup, not worth a silent boot regression.
* **`confirm_reg()` on 86 `phy_info_tbl` writes**: the vendor confirms a single
  write, not 86; dropping it risks masking a real failure and needs hardware.
* **BA `retry_queue` O(n²)**: `collect_retry()`/`release_frames()` walk the
  queue once per MPDU of a BlockAck (up to 64×64 pointer chases). The fix is a
  `bool in_retry` in `ssv6xxx_ng_skb_info`, but the window/retry bookkeeping has
  documented invariants that only hardware traffic can validate.
* **`reg_set_bits()`** still takes two claims (read + write); it runs ~10 times
  per `init_mac()`, not on the data path.

## Modes and features

* AP, P2P (GO/client), TDLS, IBSS, mesh, NAN, monitor/sniffer.
* Power save (`IEEE80211_CONF_PS`, PS host commands, U-APSD, buffered
  broadcast/DTIM handling).
* Smartlink, the vendor CLI (`ssv_cmd.c`, 1 870 lines), debugfs and sysfs.
* WAPI/SMS4, WEP offload and the vendor's local crypto implementations
  (`sec_*.c`): TX crypto and the non-CCMP/TKIP ciphers are mac80211 software
  crypto here; received CCMP/TKIP data frames are hardware-decrypted
  (spec.md §5.8).
* The Rockchip `generic-wlan` power shim and its carddetect/power sequencing.
* WoWLAN: the driver keeps the card powered across suspend and wakes it with the
  PMU pulse, but advertises no wake sources, so cfg80211 takes the interface
  down for the whole suspend (spec.md §2.5). Also missing: `->shutdown` (vendor
  `ssv6xxx_sdio_shutdown()`, AML-only) and recovery when the mmc core does not
  re-enumerate a card whose host could not keep it powered.

## Register/table coverage not ported

* `mitigate_cci()` adaptive 11b CCA (RSSI-gated register table walk) - only
  the RSSI it would consume is computed.
* The `rssi_res` cache list for non-associated BSSes (`CONFIG_SSV_RSSI`).
* RX scatter — **verdict: not implementable on this firmware (measured,
  2025)**. The vendor machinery (`rw_scatter`, raw `mmc_request` building,
  `hwif/sdio/sdio.c:1028`) is dead code there, no caller in HCI/SMAC. It was
  ported and probed on hardware anyway (over-read continuation sinks split
  via the RX descriptor's `len` field): the card DOES stream consecutive
  staged frames into the over-read when it has them (1.30 frames per group,
  319 sink frames in one session) and `desc.len == CARD_PKT_LEN` held on
  every gated frame. But when the staging FIFO runs dry the card answers
  with stale idle tokens (`0f ac 04 01` / `d8 3a 70 07` repeated) and
  sometimes underruns — data CRC error (-EILSEQ) — after which the SDIO
  slave controller wedges and every access, CMD52 CCCR included, times out
  (-ETIMEDOUT) until a power cycle (not the known firmware doze: the bus
  itself dies). An over-read is therefore inherently unsafe here, quite
  apart from the byte economics (~3.3x the useful bytes transferred to save
  ~22% of the CMD53s — a loss on a bus where data time dominates). The
  per-frame CMD52 gate + CMD53 read stands; the code is in the git history
  (rx.c/sdio.c/main.c/util.c, params `rx_scatter*`).
* `CONFIG_P2P_NOA` NOA parsing and the P2P channel scheduling it drives.
* Hardware WSID watch list / WSID op host commands
  (`SSV6XXX_WSID_OPS_*`) used by the vendor for > 2 stations.
* `USE_BATCH_RX`, `IRQ_PROC_RX_DATA`, `REPORT_TX_DONE_IN_IRQ` variants.

## Configuration knobs dropped on purpose

These vendor `.cfg` options have no equivalent module parameter. Add one only
if a board actually needs it:

| Vendor option | Current behaviour |
|---|---|
| `mac_address_path` | ignored (no file-based MAC) |
| `mac_output_path` | ignored (no random-MAC persistence) |
| `mac_address_mode` | ignored (always efuse/param/default) |
| `ignore_efuse_mac` | ignored (efuse always wins over the default) |
| `cfgfirmwarepath` | ignored (`firmware_name` parameter instead) |
| `stacfgpath` | not applicable (no AP mode) |
| `devicetype` | not applicable (single SDIO driver) |
| `force_chip_identity` | ignored (identity always comes from the efuse) |
| `configuration[64][2]` | ignored (no external register overrides) |
| `use_wpa2_only` | not applicable (mac80211 picks the cipher) |
| `ignore_reset_in_ap` | not applicable (no AP mode) |
| `hw_cap_*` | fixed: HT, 2 GHz, SGI20, A-MPDU RX + TX (the latter via `ampdu`) |
| `fw_wsid_watch_list` | not ported |

## Open hardware questions

* Hardware decryption (spec.md §5.8) loses **all** protected RX on one AP while
  it works on another (2026-12, RK322x, same module and board; `hw_decrypt=0`
  works on both). The marking used to rest on the driver's own bookkeeping
  (`has_hw_decrypt`) while mac80211, on `RX_FLAG_DECRYPTED`, skips both its
  decryption and its drop accounting; it is now gated on the RX descriptor's
  per-frame signal (`wsid 15` + `RxResult 0x3a` = engine did not run, `wsid 0` +
  `0x2a` = decrypted, `ssv6xxx_ng_rx_desc_decrypted()`), so a frame the engine
  skipped goes to software crypto instead of reaching the stack as ciphertext.
  **That gate is a stopgap, not the fix**: the engine can decrypt all of this on
  paper, so a gated frame is a bug to chase, not a statistic. Ruled out along
  the way: TKIP (the link is HT, and mac80211 refuses HT when TKIP/WEP is in the
  pairwise list, `net/mac80211/mlme.c:6553`), the key-table layout (CCMP works on
  the other AP) and `addr2` ≠ BSSID (mac80211 cannot software-decrypt those
  either, so they cannot explain a network that works with `hw_decrypt=0`).
  Validation plan below.
* Hardware decryption, defects found while reviewing that (the `!sta` drop and
  the broadcast-only group test are fixed with the gate): the VIF crypto shadow
  (`has_hw_decrypt`, `group_cipher`, `group_key_idx`, `is_security_valid`)
  survives a restart while `init_mac()` wipes the key SRAM and the per-station
  flags are cleared; mac80211 never reinstalls the keys after a restart because
  `set_key` returns `-EOPNOTSUPP` (so they are never `UPLOADED_TO_HARDWARE`) —
  the pair key needs the same shadow treatment the group key already has,
  re-written in `->start`; one `group_key_idx` cannot represent two live GTKs
  during a rekey; TKIP is offloaded on both paths because `prepare_key()` does
  not distinguish it from CCMP, while the vendor with `use_wpa2_only = 1`
  (every platform cfg) routes TKIP to software crypto (`tkip_use_sw_cipher`,
  `smac/dev.c:1464` and `:1598`) and never exercises `ME_TKIP` — a
  configuration choice, not a hardware limit, since the group key is measured
  working (test 2 below); the *pairwise* cipher is the half still unvalidated
  (test 3).
* **The TKIP MIC is never verified.** The engine strips IV *and* MIC and the
  driver marks the frame `RX_FLAG_DECRYPTED | RX_FLAG_IV_STRIPPED`
  (`rx.c:506`), so mac80211 leaves `ieee80211_rx_h_decrypt()` before its crypto
  layer and crosses `ieee80211_rx_h_michael_mic_verify()` through the
  `MMIC_STRIPPED | IV_STRIPPED` branch (`net/mac80211/wpa.c:117`), whose
  contract is that the driver reports `RX_FLAG_MMIC_ERROR` on a MIC failure —
  and nothing here can: `ssv6200_reg.h` carries no MIC-failure status, the RX
  descriptor's `RxResult` only says whether the engine ran, and the vendor sets
  the same two flags (`smac/dev.c:2854`, `:5152`) without ever reporting one.
  Cost: no Michael countermeasures (no failure report, so no 60 s lockout and
  rekey at the AP) and no replay check (`update_iv` sits in the branch mac80211
  skips), leaving the 32-bit WEP ICV as the only integrity check on a TKIP
  frame. Whether the engine checks the Michael MIC internally is **unknown**,
  and the firmware cannot answer it — the crypto is the hardware SCRT block and
  the firmware only ever sees decrypted frames. To settle it: capture a TKIP
  downlink frame, flip one payload byte and reinject it; an engine that
  verifies drops the frame, one that does not lets it reach the stack.

### Hardware decryption: validation plan

**Target.** Every frame the security engine *can* decrypt must be decrypted by
it: `rx_hw_dec_gated == 0` for frames whose `addr2` is the associated station,
on every network below, and `rx_hw_dec_opaque == 0` always. The descriptor gate
(2026-12) turns an engine miss from silent corruption into slow-but-correct
software crypto; "it works because mac80211 decrypted it" is not an acceptable
end state while the hardware has selectors for CCMP, TKIP, WEP40/104 and SMS4
(`ADR_SCRT_SET`).

The exception is inherent, not a defect: the MAC binds a received frame to a
hardware WSID by its **transmitter address**, and only two WSIDs exist, both
the AP's. Group traffic relayed by a third party (SSDP, ARP from another host,
IP multicast forwarded by the AP with the original `addr2`) can therefore never
be decrypted by the engine and always goes to software crypto, where mac80211
finds the GTK through the link even with `rx->sta == NULL`. Measured 2026-12 on
a mixed-mode AP (PTK=CCMP, GTK=TKIP): every gated frame had a foreign `addr2`,
and the AP's own group frames were decrypted. So `rx_hw_dec_gated` is read as
"frames of foreign transmitters gated" plus "AP frames gated" — only the second
is a bug, and the `sec: rx gated` line carries `addr2` to tell them apart.

**Collect, per network.** Record the `.ko` md5 (`./build.sh module` prints it),
otherwise the numbers are not comparable.

```sh
echo 'module ssv6xxx_ng +p' > /proc/dynamic_debug/control; dmesg -C
# associate, then:
ping -c 20 -s 1200 <gw>; iperf3 -R -c <srv> -t 20; ping -b -c 3 255.255.255.255
grep -E 'rx_(frames|hw_dec|prot_sw|no_sta)' \
     /sys/kernel/debug/ieee80211/phy*/ssv6xxx_ng/stats
dmesg | grep -E 'sec: (rx|pairwise|group|WSID)'
```

**One variable per network.**

| # | AP / configuration | What it decides |
|---|---|---|
| 1 | WPA2-CCMP, 11n — the known-good link | baseline: gated must be 0 for unicast. A gated frame here means the gate is too strict, not that the engine failed |
| 2 | WPA/WPA2 mixed (pairwise CCMP, group TKIP) — **done 2026-12** | the engine decrypted the TKIP GTK frames (`rx_hw_dec_group_snap` 12), ping 0 % loss, `gated_sta` 0, `opaque` 0. `ME_TKIP` works for the group key; the vendor's `use_wpa2_only = 1` is a configuration choice, not a hardware limit |
| 3 | WPA-TKIP only — **to run** | the `ME_TKIP` path end to end as the *pairwise* cipher (the group key is already confirmed, row 2). TKIP forces legacy (`mlme.c:6553`), so no A-MPDU confounder |
| 4 | WEP40 and WEP104 | not offloaded today (`prepare_key()` rejects them): does the engine do it at all, i.e. is porting it worth anything? |
| 5 | AP reached through an extender/repeater or WDS/4-address | `addr2` ≠ BSSID: expected `no_sta`/`gated` 0. This test exists to kill the hypothesis, not to find a fix |
| 6 | GTK rekey on, short interval | one `group_key_idx` slot: do group frames gate after the rekey? |
| 7 | the AP where `hw_decrypt=1` loses protected RX | the case to close |
| 8 | same SSID on 2.4 + 5 GHz (band steering) | whether a per-band BSSID/MAC difference reaches the WSID binding |

**Reading the counters.**
`rx_hw_dec_gated_sta` > 0 → the engine skipped a frame the station sent: that is
the bug (the `_other` half is the inherent third-party class). `rx_hw_dec_gated`
high with `rx_hw_dec` ≈ 0 → the engine never runs on that link
and the WSID / `SEC_HW` programming is the suspect; the `sec: rx gated` lines
carry `addr2`, so BSSID there means the driver's own WSID table is the problem.
`rx_hw_dec_opaque > 0` → a frame was marked decrypted *and* still carries its
IV/MIC: the descriptor signal is not sufficient, escalate. `rx_prot_sw` ≈ 0 with
`gated` > 0 → the key bookkeeping believes the offload is armed everywhere, so
the miss is hardware/firmware side.

**Local reproductions, no second AP needed.**
* Read `ADR_WSID0/1` back after association and after every `->start`, logged
  next to `d->bssid` (two `read_reg` calls in the `sec:` phase): does the MAC
  hold the station address when the first protected frame arrives?
* Zero `ADR_WSID0` on purpose after association (temporary knob) and compare the
  signature: if it becomes `wsid 15` / `RxResult 0x3a` with everything gated,
  "no WSID entry" reproduces the failing network and the fix belongs in the
  programming path (`sta_add`, `->start`, restart re-program).
* Force a restart (firmware reload / `SOC_EVT_RESET_HOST`) and watch `gated`:
  jumping to 100 % is `init_mac()` zeroing `ADR_WSID0` without a re-program.
* `ampdu=0` plus a burst: a deaggregated MPDU descriptor may not carry the WSID
  — compare gated per frame type.

**Code follow-ups once the cause is known.** Keep the descriptor check as an
invariant and delete the software fallback on the decrypted path, or fix the
WSID programming so `rx_hw_dec_gated` is structurally 0; port WEP only if test
4 shows the engine does it and somebody needs it. **No per-cipher
`hw_decrypt_tkip` knob**: it was proposed here as "vendor parity, default off",
but the group path is measured working (test 2), so a default of off would push
a validated path into software crypto for no gain, and the real exposure — the
unverified MIC — is untouched by a cipher switch. Run test 3 (pairwise TKIP)
and record the result; only a real failure there justifies a knob, and one that
defaults to **on**. If the reinjection experiment shows the engine does not check
the Michael MIC, the honest choices are tolerating it (documented above) or
sending TKIP to software crypto globally, not a knob that pretends to decide
per cipher.

* Why the firmware stops asserting DAT1 for staged RX frames after
  association until the host rings the `REG_INT_TRIGGER` doorbell (measured
  on hardware, ~2024: `ADR_INT_IRQ_STS`/`ADR_SDIO_IRQ_STS` all-zero in the
  gap, `CARD_PKT_LEN` holds one staged frame, stale `INT_STATUS` bits never
  assert DAT1; a doorbell wakes the firmware and it announces by itself but
  occasionally misses frames again). Shipped model until 2026-12: a 10 ms
  `rx_poll` doorbelling at most once per 10 ms (spec.md §5.5) — **removed**:
  the vendor has no such mechanism (ISR-only, `_do_rx()` gated on `INT_RX`,
  one `REG_INT_TRIGGER` at HCI start) and RX here is ISR-driven again, so a
  dozed frame waits for the firmware's next own assert. **The
  announcement is also the only safe read gate**: an experiment that gated
  the drain on `CARD_PKT_LEN` alone wedged the card — a CMD53 issued while
  the frame is mid-staging (scan channel change) times out and
  `CARD_PKT_LEN` stays stuck at the staged length forever; the doorbell
  cannot revive it and the next firmware download fails too. The real
  fix is finding the firmware-side setting that keeps the announcement
  armed across association — the firmware is a blob, so this likely means
  watching the vendor driver on the same board and diffing its runtime
  register writes. **First check, built in until 2026-12 and removed with the
  supervision:** the poll read `REG_INT_MASK` back on the gap path and counted
  `mask_lost` (spec.md §5.5) — the read-back is the check to re-add if the
  hazard below ever shows; the root fix is the vendor's, an unconditional mask
  write. The mask write is cached (an idempotent write is skipped) and never read
  back, while the vendor writes it unconditionally on every event — so if the
  firmware resets Fn1 registers when it dozes (it does after a download and
  after a PMU pulse, which is why those two paths invalidate the cache), the
  driver would keep short-circuiting its own writes and INT_RX would stay
  silent. `mask_lost > 0` on hardware means the announce was a lost-mask bug
  all along (and the rewrite already repairs it); `mask_lost == 0` confirms
  the register is right and the doze is the firmware's own, which is the case
  that needs the vendor-diff work above.
  **Misurato (2026-12): `mask_lost 0`** — con `rx_gap_doze 751` e
  `rx_poll_kicked 2161` su 56 251 frame il registro teneva esattamente il
  byte scritto: la cache non nascondeva nulla, l'asserzione mancante è del
  firmware. Nota di scala: `rx_poll_staged` (8043) conta *ogni* gap, uno
  ogni ~7 frame, e il 61% si risolve da solo in meno di 2 ms
  (`rx_gap_fast`) — è la normale latenza fra un frame e il successivo, non
  un difetto. Restano i doze veri (751, l'1,3% dei frame), che il doorbell
  copriva: dalla rimozione della supervisione (2026-12) quei frame aspettano
  il successivo assert del firmware. Se ricompaiono stalli con `rx_work`
  fermo e `rx_wq_lat` piatto, il doze è il primo sospetto (spec.md §5.5).
* **Bidir wedge (2025-11, measured; fixed 2026-12)**: under simultaneous
  up+down iperf the
  uplink collapses (cwnd stuck ~54 KiB, ~0.4 s burst-stall periods,
  `ba_win_full` 22 092, `fc_stopped_ns` ≈ the whole run) and finally the
  card dies outright — the last aggregate stays queued un-SENT, ISR storms
  on a latched RESOURCE_LOW with free pages/IDs stuck at 0, then even the
  beacons stop and mac80211 disconnects on beacon loss. Only a card power
  cycle recovers. Mitigation shipped: TX burst pacing (`tx_burst_pages=64`)
  and the TX stall detector (`tx_stalls` + the 1 s `dev_err` dump of
  `ADR_TX_ID_ALL_INFO`/`_INFO2`). A firmware-hung recovery (doze strikes +
  TX liveness watchdog, PMU pulse + `restart_hw`) was shipped after the
  2025-11 measurement and then **removed** (2025-06): on hardware
  dichiarava morte i doze che si sarebbero risolti (fuse a 500 ms, dentro
  il timeout BA 811 ms), e il suo PMU pulse non vendor-parity + restart
  senza `init_mac` rimettevano in piedi un firmware che wedgiava di nuovo
  in pochi secondi — churn di reload + WARN + deauth ogni 1-6 s. Con il
  recovery disattivato (`rx_doze_strikes=0`) la card NON è più andata in
  wedge: il doorbell della supervisione da solo la tiene viva. Vedi la
  sezione "Firmware-hung recovery (removed, to revisit)" qui sotto.
  Misurato col pacing attivo (2025-11): nessuno hard TX stall (`tx_stalls 0`
  — il drain avanza sempre), il loop di flow control è idle nelle fasi
  sane, e il collasso dell'uplink è **airtime starvation**, non stall del
  driver: col downlink non saturo l'uplink ha mosso ~21 MB in una sessione
  con `fc_stopped_ns` invariato. I path unidirezionali sostengono
  25.5 Mbit/s up / 30.7 Mbit/s down con zero ritrasmissioni.
  **Riprodotta (2026-12, `iperf3 --bidir`, tree D0)**: ultimo BA a
  `ssn 2724`, poi 4 aggregati (18 MPDU) formati e mai scritti su SDIO,
  beacon e BA fermi, `RX session stopped` 4 s dopo (mac80211, beacon loss).
  La contabilità del driver era coerente (finestra `30/64` = esattamente
  gli 30 MPDU 2788..2817 mai ackati), quindi il guasto è del firmware. Il
  detector però **non era scattato** (`tx_stalls 0`): il dump viveva nel
  tail del drain, e proprio nel caso da diagnosticare il firmware non manda
  più `RESOURCE_LOW`, quindi nessun altro round. Ora il dump è un delayed
  work autonomo che campiona 1×/s fino a 10 volte (spec.md §5.3).
  **Risolta (2026-12).** La causa era a monte del drain: con il
  dimensionamento degli A-MPDU sul solo pool statico (mezza MMU = 62
  pagine, spec.md §7.23) il firmware veniva sovra-impegnato — il drain
  chiedeva un aggregate da 62 pagine con 47 libere, lo teneva in coda, e
  con due aggregati in volo il pool era esaurito mentre il traffico
  bidirezionale continuava a chiedere pagine. Il dump del probe lo ha
  mostrato in chiaro (`q1 held back: 15680 bytes need 62 pages, have
  pages 47`, `ids 61` mai vincolanti, `qleft 13` idem). Dimensionando i
  container su `min(free pages, pool/2)` la wedge non si è più presentata
  su hardware (verificato dall'utente con `iperf3 --bidir`), `tx_stalls`
  resta 0 e il probe non ha più nulla da campionare. Restano aperte, ma ora
  secondarie, la separazione BA/consegna (§5.5) e la misura del throughput
  bidirezionale con il nuovo sizing.
* Whether the efuse chip-identity word ever needs masking. The vendor compares
  it exactly, so this driver does too; an unknown value aborts probe with the
  raw word in `dmesg`.
* Whether `SOC_EVT_RESET_HOST` should keep using `ieee80211_restart_hw()`.
  It is the only restart trigger left now that the host-side watchdog is gone.

## Host-side watchdog (removed, to revisit)

Not ported: the vendor arms a 10 s `timer_list`, expects the firmware to send
`SOC_EVT_WATCHDOG_TRIGGER`, and restarts the interface when it does not.
`SOC_EVT_WATCHDOG_TRIGGER` is still recognised and ignored in `rx.c`; the
timer, `watchdog_flag` and the restart-on-timeout path are gone (->start()
re-runs the MAC init on every call anyway, spec.md §2.2).

Why it was removed — it restarted the interface every 20 s when the shipped
firmware is perfectly healthy:

* The newer vendor driver arms the keepalive with
  `ssv6xxx_watchdog_controller(sh, HOST_CMD_WATCHDOG_START)` after `init_mac()`.
  The newly published driver version also uses a two-state machine
  (`WD_BARKING`/`WD_SLEEP`, first expiry `jiffies + 20*HZ`, one grace tick).
* The shipped `firmware/ssv6051-sw.bin` (V7.6.0, 2017-11-06, version 16380) has
  **no handler** for that command: its `CmdEngine_Task` dispatch at firmware
  offset `0x254` accepts `h_cmd` 1..8 only (1 init-cali, 2–6 rtbl-*,
  7–8 tk-*) and answers everything else with `"# got a invalid cmd"`
  (string at `0x10a0d`, dispatch literals at `0x37c`–`0x39c`).
* The `SSV6XXX_HOST_CMD_*` enumeration in this tree does not match that
  dispatch either (`WSID_OP` sits at 6), so sending the command would be routed
  to an RF-table handler that reads a 512-byte table from an 8-byte command.

To revisit: get a matching driver+firmware pair (the newer tree uses
`SSV6XXX_HOST_CMD_WATCHDOG_START/_STOP` and does not define `FW_WSID_WATCH_LIST`
for `SSV6XXX_HOST_CMD_WSID_OP 8`), align both enumerations against the image,
then re-add the timer with the newer state machine and a bounded restart count.

## Firmware-hung recovery (removed 2025-06, to revisit differently)

Removed: the doze-death recovery shipped after the 2025-11 wedge — doze
strikes (failed RX doorbells) plus a TX liveness watchdog (frames queued
with no SDIO handoff for 2 s), each triggering PMU wakeup + firmware reload
+ `ieee80211_restart_hw()`, rate-limited one attempt per 30 s.

Why it was removed — on hardware (2025-06, dump `bidir/`) it was
self-defeating: the strike fuse (20 x 25 ms = 500 ms) sat inside the 811 ms
BA timeout, so it declared death on dozes the poll-forever design rides out
with a doorbell; its `interface_reset()` was not vendor-parity (PMU pulse
alone, no RX-flow reprogramming, no `SSV6XXX_HOST_CMD_PS`); the post-restart
`->start()` skipped `init_mac()`; the restart leaked the station slots
(WARN `mac80211 util.c:1745`, deauth every cycle). With the recovery
disabled the card did not wedge at all — the doorbell supervision alone kept
it alive while it existed (it has since been removed too, spec.md §5.5: RX
is ISR-driven, nothing on the host wakes a dozing firmware).

To revisit only with a different design, in this order:

1. **Vendor-parity first, if it ever comes back**: the full
   `ssv6xxx_sdio_reset()` (RX flows to trash can + `SSV6XXX_HOST_CMD_PS` +
   PMU pulse), `init_mac()` re-run on the restarted `->start()` (now
   unconditional, spec.md §2.2), and the station slots handled by
   `mac_teardown()` (kept on the restart path, released on `->stop`, §2.3) —
   all three are in the tree and are a precondition for any restart to work.
2. **Trigger only on the deep wedge**: SDIO alive (registers answer) with
   zero DAT1 asserts and zero TX progress for many seconds — a timescale on
   which no doze has ever been observed to sit (resolvable dozes: <2 s).
   A strike count alone is the wrong instrument; elapsed-time based, with
   the fuse far beyond every firmware timeout (811 ms BA, beacon loss).
3. **Alternative worth preferring**: keep the host out of it entirely —
   mac80211's own watchdog (`IEEE80211_HW_REPORTS_TX_ACK_STATUS` +
   `watchdog`) or a netdev tx_timeout, which retry gracefully instead of
   reloading, and reconsider only if a wedge is proven to survive that.
4. Before any of it: find the firmware-side setting that keeps the DAT1
   announcement armed (the vendor-diff hunt above) — if the doze is
   eliminated at the source, there is nothing to recover from.
* Real TX power calibration: the efuse `tx_power_index_1/2` offsets and the
  `tx_gain_gn`/`tx_gain_b` indices are applied exactly as the vendor does, the
  declared EIRP is a datasheet estimate (`tx_max_eirp_dbm`, 18 dBm) and
  `iw dev wlan0 set txpower` now reaches the hardware: `->config` acts on
  `IEEE80211_CONF_CHANGE_POWER` and `ssv6xxx_ng_apply_tx_power()` maps dBm onto
  the vendor's 15-row gain table (14 steps, 0.5 dB each, so 7 dB of range below
  the anchor). What is still missing is a *measured* anchor and any per-rate or
  per-channel power table: the mapping assumes level 0 really radiates
  `tx_max_eirp_dbm`, which has never been measured on this module.
