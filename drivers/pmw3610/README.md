# PMW3610 driver with automatic configuration recovery

Vendored from https://github.com/kumamuk-git/zmk-pmw3610-driver at
`5e04553ab803d24405bd45621a41310ea3050e59`.
The roBa Zephyr module builds this copy and supplies its devicetree binding;
the external driver project is intentionally absent from `config/west.yml`.
Local builds and GitHub Actions therefore use the same patched source.

A sensor-only power interruption can reset RES_STEP while the MCU's cached
CPI remains unchanged. RES_STEP controls both CPI and hardware axis mapping.
Before every motion burst, this driver reads the full register on page 1 and
compares it to the last successfully configured value. This checks the first
motion after inactivity too, without assuming a particular sensor reset value.

On mismatch or a configuration I/O error, it discards the sample, clears
pending motion/scroll/ball-action state, and runs the existing asynchronous
initialization sequence. IRQs remain disabled until initialization succeeds.
Failed initialization retries after one second so a temporarily disconnected
sensor can recover after reconnection. Normal orientation and scroll settings
are unchanged. The checks add SPI traffic and a 300 us clock startup wait to
each motion read; power consumption and recovery on hardware need verification.

Recovery emits a warning containing observed and expected RES_STEP values when
logging is enabled. A reset that leaves RES_STEP identical is not detected by
this check, but also does not change axis mapping or CPI.

Run the host regression checks with:

```sh
python3 drivers/pmw3610/tests/test_recovery.py
```

The test compiles recovery functions extracted from the production source with
a fake register bus and work queue. It checks normal and reset values, axis-bit
corruption, bus failures, page/clock cleanup, pending motion cleanup, and init
retry/IRQ behavior. It does not replace testing on a physical sensor.
