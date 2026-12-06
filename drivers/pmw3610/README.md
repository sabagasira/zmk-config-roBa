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

Startup also waits 200 ms before the first SPI access, adjustable using
`CONFIG_PMW3610_INIT_POWER_UP_DELAY_MS`. Every SPI clock-enable transaction
waits at least 300 us before further accesses, including initialization writes
and CPI changes, as required by the
[sensor datasheet](https://trackballs.eu/media/Nakabayashi/Digio2/PMW3610DM-SUDU.pdf).
Initialization reads back PERFORMANCE and RES_STEP before enabling motion IRQs.
Failed IRQ setup is treated as an initialization failure and retried.
SPI errors release chip select, and reset retries restore register page 0.

A health check runs once per second on the same system work queue as sensor
initialization and motion handling. It validates RES_STEP even without motion
IRQs, services an already asserted motion line if a callback was missed, and
rearms idle IRQs. It leaves in-progress initialization alone. This adds periodic
SPI traffic while idle; battery-life impact and cold-start behavior require
hardware verification. It cannot guarantee recovery from every physical fault
or detect a sensor that returns correct settings but never asserts motion.

## Mouse latency under Bluetooth congestion

The roBa right-side configuration now uses hardware 125 Hz sampling and
`CONFIG_PMW3610_REPORT_INTERVAL_MS=20`. Motion IRQ handling is delayed until
20 ms after the preceding read, limiting sustained motion/scroll reads to
50 per second. The sensor accumulates deltas between reads; individual samples
are not stored for replay by this driver. The first motion after idle is read
immediately, and repeated scheduling does not postpone an already pending read.
Deadlines are protected against IRQ/thread races on the 32-bit MCU. Software
125 Hz averaging is disabled in this configuration to avoid halving the paced
report rate again. The 20 ms / 50 Hz limit reduced Bluetooth backlog on the
user's Windows PC, but felt sluggish there. A 10 ms / 100 Hz comparison caused
intermittent stalls on both Windows and macOS, so 50 Hz is restored as the
default. Actual HID delivery rate depends on the host/link. Queue backpressure
is a candidate for the 100 Hz stalls, not a confirmed diagnosis; upstream ZMK
can wait 100 ms when its mouse report queue is full.

`CONFIG_ZMK_BLE_MOUSE_REPORT_QUEUE_SIZE=2` reduces the upstream ZMK mouse FIFO
from 20 reports to two. `CONFIG_BT_PERIPHERAL_PREF_LATENCY=0` requests zero
peripheral latency; the host still controls the actual connection parameters.
Keyboard/button behavior and the existing axis/startup recovery remain enabled.
These changes reduce offered traffic and one source of stale reports. They do
not eliminate blocking or buffering in the upstream HID/Bluetooth stack, or
guarantee low latency when the Windows radio/host cannot service the link.
Teams/headset coexistence and battery life require hardware testing.

For Windows-only sluggishness, compare the stable 50 Hz normal build against a
50 Hz build with `config/roBa_1m.conf` added via `-DEXTRA_CONF_FILE` in a
separate build directory. This fragment disables LE 2M support, affecting both
the PC link and the wireless split link. It does not change report interval,
queue length, CPI, or the recovery logic. The normal build supports 2M but its
actual negotiated PHY is not known without a connection trace. A 1M-only build
is an empirical compatibility test, not a guaranteed latency improvement.
[ZMK documents Windows connection compatibility cases involving 2M PHY](https://zmk.dev/docs/troubleshooting/connection-issues#additional-bluetooth-options).
Keep the prior 50 Hz UF2 for rollback; the earlier 100 Hz UF2 files are retained
only for reference and are not recommended after the reported stalls. Compare
pointer feel with Teams closed first, then with the same headset/Teams setup.
The connection parameters actually chosen by Windows and
differences in pointer acceleration/display refresh remain separate variables.

Recovery emits a warning containing observed and expected RES_STEP values when
logging is enabled. A reset that leaves RES_STEP identical is not detected by
this check, but also does not change axis mapping or CPI.

Run the host regression checks with:

```sh
python3 drivers/pmw3610/tests/test_recovery.py
python3 drivers/pmw3610/tests/test_startup.py
```

The test compiles recovery functions extracted from the production source with
a fake register bus and work queue. It checks normal and reset values, axis-bit
corruption, bus failures, page/clock cleanup, pending motion cleanup, and init
retry/IRQ behavior, clock startup timing, silently dropped initialization
writes, recovery without motion callbacks, and paced-read deadlines. Startup
readback is tested with both hardware-125Hz and software-125/250Hz performance
register settings. It does not replace testing on a physical sensor.
