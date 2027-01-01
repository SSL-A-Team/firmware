# A-Team patch of embassy-usb-synopsys-otg 0.3.3

This is the crates.io 0.3.3 release with one change: multi-packet bulk IN transfers.
`control-board/Cargo.toml` uses it through `[patch.crates-io]`. Every change is marked `A-TEAM PATCH`.

**Why.** In 0.3.3, `EndpointIn::write` sends one packet and waits for its transfer to complete
before the next. The trait's default `write_transfer` is a loop over `write`. A bulk IN endpoint
is therefore idle between packets. The bench's USB link (`src/usb_link.rs`) measured 4 packets/ms,
about 250 kB/s, against the roughly 660 B/ms that 1 kHz bench telemetry needs.

**What changed.**
- `write_transfer` is overridden for bulk and interrupt endpoints, except EP0. It programs the
  whole buffer as one transfer and copies packets into the FIFO as space frees up. Ported from 0.5.0.
- On a USB bus reset, IN transfers still armed are stopped before the FIFOs are flushed
  (`abort_in_transfers`). Without it the endpoint stayed busy forever after a replug during
  streaming: the board enumerated and saw the port open, but sent nothing until reboot.
- A bulk IN endpoint's TX FIFO is 16 packets (256 words at full speed) instead of 1.
- `write`, OUT endpoints, EP0 and isochronous endpoints are unchanged.

Only `usb_link` calls `write_transfer`. Nothing in embassy-usb 0.6 or embassy-stm32 0.6 calls it.
The other USB bins (profile-*, hwtest-llmotor, hwtest-torque) still go through `write`.

**When to remove.** Delete this directory and the `[patch.crates-io]` entry once the embassy-stm32
release we use depends on embassy-usb-synopsys-otg >= 0.5. That version has multi-packet IN
transfers upstream, and its FIFO sizing follows the endpoint's buffer size.
