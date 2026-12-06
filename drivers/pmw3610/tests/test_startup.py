"""Exercise production SPI and initialization code with a simulated sensor."""

import re

from test_recovery import ROOT, function, run_harness


header = (ROOT / "src/pmw3610.h").read_text()
code = "#define BIT(n) (1U << (n))\n"
for line in header.splitlines():
    if re.match(r"#define (?:PMW3610_REG_\w+|PMW3610_PRODUCT_ID|PMW3610_MIN_CPI|"
                r"PMW3610_MAX_CPI|PMW3610_MAX_BURST_SIZE|PMW3610_SPI_CLOCK_CMD_\w+|"
                r"PMW3610_POWERUP_CMD_RESET|T_\w+|SPI_WRITE_BIT) ", line):
        code += line + "\n"

code += r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <errno.h>
#include <string.h>
#include <stdio.h>
#define LOG_ERR(...) ((void)0)
#define LOG_WRN(...) ((void)0)
#define LOG_INF(...) ((void)0)
#define __ASSERT_NO_MSG(x) assert(x)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define unlikely(x) (x)
#define CONFIG_PMW3610_CPI 400
#define PMW3610_PERFORMANCE_VALUE 0x0d
#define CONFIG_PMW3610_RUN_DOWNSHIFT_TIME_MS 3264
#define CONFIG_PMW3610_REST1_SAMPLE_TIME_MS 20
#define CONFIG_PMW3610_REST1_DOWNSHIFT_TIME_MS 9600
#define CONFIG_PMW3610_REST2_DOWNSHIFT_TIME_MS 0
#define CONFIG_PMW3610_REST2_SAMPLE_TIME_MS 0
#define CONFIG_PMW3610_REST3_SAMPLE_TIME_MS 0
struct gpio_dt_spec { int pin; };
struct pixart_config { int bus; struct gpio_dt_spec cs_gpio; };
struct pixart_data { uint32_t curr_cpi; };
struct device { void *data; const void *config; };
struct spi_buf { void *buf; size_t len; };
struct spi_buf_set { const struct spi_buf *buffers; size_t count; };
static uint8_t registers[2][128], page, read_address;
static int now_us, clock_ready_at, transfer_count, fail_transfer, drop_address;
static bool selected, clock_enabled;
static void k_busy_wait(int us) { now_us += us; }
static int gpio_pin_set_dt(const struct gpio_dt_spec *pin, int value) {
    (void)pin; selected = value; return 0;
}
static int spi_write_dt(const int *bus, const struct spi_buf_set *tx) {
    (void)bus;
    assert(selected && tx->count == 1);
    if (++transfer_count == fail_transfer) { return -EIO; }
    const uint8_t *bytes = tx->buffers[0].buf;
    if (tx->buffers[0].len == 1) {
        assert(!(bytes[0] & SPI_WRITE_BIT));
        read_address = bytes[0];
    } else {
        assert(tx->buffers[0].len == 2 && (bytes[0] & SPI_WRITE_BIT));
        uint8_t address = bytes[0] & ~SPI_WRITE_BIT;
        if (address == PMW3610_REG_SPI_CLK_ON_REQ) {
            clock_enabled = bytes[1] == PMW3610_SPI_CLOCK_CMD_ENABLE;
            if (clock_enabled) { clock_ready_at = now_us + T_CLOCK_ON_DELAY_US; }
        } else if (address == PMW3610_REG_SPI_PAGE0) {
            /* Page 0 restoration is also used before a startup reset. */
            if (bytes[1] == 0xff) { assert(clock_enabled && now_us >= clock_ready_at); }
            page = bytes[1] == 0xff;
        } else {
            assert(clock_enabled && now_us >= clock_ready_at);
            if (address != drop_address) { registers[page][address] = bytes[1]; }
        }
    }
    return 0;
}
static int spi_read_dt(const int *bus, const struct spi_buf_set *rx) {
    (void)bus;
    assert(selected && rx->count == 1);
    if (++transfer_count == fail_transfer) { return -EIO; }
    memset(rx->buffers[0].buf, registers[page][read_address], rx->buffers[0].len);
    return 0;
}
static int set_downshift_time(const struct device *dev, uint8_t reg, uint32_t value) {
    (void)dev; (void)reg; (void)value; return 0;
}
static int set_sample_time(const struct device *dev, uint8_t reg, uint32_t value) {
    (void)dev; (void)reg; (void)value; return 0;
}
'''

for name in ("spi_cs_ctrl", "reg_read", "_reg_write", "reg_write", "motion_burst_read",
             "burst_write", "set_cpi", "check_sensor_configuration",
             "pmw3610_async_init_power_up", "pmw3610_async_init_configure"):
    code += function(name) + "\n"

code += r'''
static void reset_bus(void) {
    memset(registers, 0, sizeof(registers));
    registers[0][PMW3610_REG_PERFORMANCE] = 0x01;
    page = 0; now_us = 0; clock_ready_at = 0; transfer_count = 0;
    fail_transfer = 0; drop_address = -1; selected = false; clock_enabled = false;
}
int main(void) {
    struct pixart_data data = {0};
    struct pixart_config config = {0};
    struct device dev = {.data = &data, .config = &config};
    uint8_t buf[7];

    /* Every write path must wait for the sensor clock, not just readback. */
    reset_bus();
    assert(reg_write(&dev, PMW3610_REG_PERFORMANCE, 0x0d) == 0);
    assert(registers[0][PMW3610_REG_PERFORMANCE] == 0x0d && !selected && !clock_enabled);
    reset_bus();
    assert(set_cpi(&dev, 400) == 0);
    assert(registers[1][0x05] == 0x02 && !selected && !clock_enabled && page == 0);

    /* A failed address/data transfer must always release chip select. */
    for (int failure = 1; failure <= 2; ++failure) {
        reset_bus(); fail_transfer = failure;
        assert(reg_read(&dev, 0, buf) == -EIO && !selected);
        reset_bus(); fail_transfer = failure;
        assert(motion_burst_read(&dev, buf, sizeof(buf)) == -EIO && !selected);
    }
    reset_bus(); fail_transfer = 1;
    assert(_reg_write(&dev, 0, 0) == -EIO && !selected);

    /* A retry must reset on page 0 even after an interrupted paged access. */
    reset_bus(); page = 1;
    assert(pmw3610_async_init_power_up(&dev) == 0 && page == 0);
    assert(registers[0][PMW3610_REG_POWER_UP_RESET] == PMW3610_POWERUP_CMD_RESET);
    assert(!selected && !clock_enabled);

    /* Successful SPI writes alone must not count as successful initialization. */
    reset_bus();
    assert(pmw3610_async_init_configure(&dev) == 0);
    assert(data.curr_cpi == 400 && !selected && !clock_enabled && page == 0);
    reset_bus(); drop_address = PMW3610_REG_PERFORMANCE;
    assert(pmw3610_async_init_configure(&dev) == -EINVAL);
    reset_bus(); drop_address = 0x05;
    assert(pmw3610_async_init_configure(&dev) == -EINVAL);

    /* A validation I/O error must leave the next retry on page 0. */
    reset_bus(); registers[1][0x05] = 0x02; fail_transfer = 4;
    assert(check_sensor_configuration(&dev) == -EIO);
    assert(!selected && !clock_enabled && page == 0);
    puts("PASS: clock startup timing, SPI error cleanup, page recovery, init readback");
    return 0;
}
'''

if __name__ == "__main__":
    # Exercise both the software-125/250Hz and hardware-125Hz register values.
    for performance in ("0x0d", "0x00"):
        run_harness(code.replace("#define PMW3610_PERFORMANCE_VALUE 0x0d",
                                 f"#define PMW3610_PERFORMANCE_VALUE {performance}"))
