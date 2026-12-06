"""Run production recovery functions against a simulated bus/work queue."""

from pathlib import Path
import os
import re
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
SOURCE = (ROOT / "src/pmw3610.c").read_text()


def function(name):
    match = re.search(r"static (?:int|void) " + name + r"\([^;]*?\) \{", SOURCE)
    assert match, name
    end = match.end()
    depth = 1
    while depth:
        depth += (SOURCE[end] == "{") - (SOURCE[end] == "}")
        end += 1
    return SOURCE[match.start():end]


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <errno.h>
#include <stdio.h>
#define CONFIG_PMW3610_POLLING_RATE_125_SW 1
#define CONFIG_PMW3610_REPORT_INTERVAL_MS 20
#define LOG_WRN(...) ((void)0)
#define LOG_ERR(...) ((void)0)
#define LOG_INF(...) ((void)0)
#define K_NO_WAIT 0
#define K_MSEC(x) (x)
#define CONTAINER_OF(ptr, type, field) ((type *)((char *)(ptr) - offsetof(type, field)))
enum { ASYNC_INIT_STEP_POWER_UP, ASYNC_INIT_STEP_CLEAR_OB1,
       ASYNC_INIT_STEP_CHECK_OB1, ASYNC_INIT_STEP_CONFIGURE, ASYNC_INIT_STEP_COUNT };
struct k_work { int unused; };
struct k_work_delayable { struct k_work work; };
struct k_spinlock { int locked; };
typedef int k_spinlock_key_t;
static k_spinlock_key_t k_spin_lock(struct k_spinlock *lock) {
    assert(!lock->locked); lock->locked = 1; return 0;
}
static void k_spin_unlock(struct k_spinlock *lock, k_spinlock_key_t key) {
    (void)key; assert(lock->locked); lock->locked = 0;
}
struct device { void *data; const void *config; };
struct gpio_dt_spec { int pin; };
struct pixart_config { struct gpio_dt_spec irq_gpio; };
struct pixart_data {
    const struct device *dev;
    bool ready, sw_smart_flag;
    uint32_t curr_cpi;
    int scroll_delta_x, scroll_delta_y, ball_action_delta_x, ball_action_delta_y;
    int last_poll_time, last_x, last_y, async_init_step, err;
    struct k_work_delayable init_work;
    struct k_work_delayable health_work;
    struct k_work_delayable trigger_work;
    struct k_spinlock report_lock;
    int64_t next_report_at;
};
static int bus_step, fail_step, delay_us, queued_delay, irq_enabled, init_error;
static int irq_error, irq_active, submit_count, submit_error;
static int64_t now_ms;
static int motion_delay;
static bool motion_pending;
static struct k_work_delayable *motion_work;
static int64_t k_uptime_get(void) { return now_ms; }
static uint8_t sensor_value;
static struct k_work_delayable *queued_work;
static int bus_result(void) { return ++bus_step == fail_step ? -EIO : 0; }
static void k_busy_wait(int us) { delay_us += us; }
static int _reg_write(const struct device *dev, uint8_t reg, uint8_t value) {
    (void)dev;
    if (reg == 0x41 && value == 0xba) {
        assert(bus_step == 0);
    } else if (reg == 0x7f && value == 0xff) {
        assert(bus_step == 1 && delay_us >= 300);
    } else {
        assert((reg == 0x7f && value == 0) || (reg == 0x41 && value == 0xb5));
    }
    int err = bus_result();
    if (!err && reg == 0x41 && value == 0xba) { k_busy_wait(T_CLOCK_ON_DELAY_US); }
    return err;
}
static int reg_read(const struct device *dev, uint8_t reg, uint8_t *value) {
    (void)dev;
    assert(reg == 0x05 && bus_step == 2);
    *value = sensor_value;
    return bus_result();
}
static int k_work_reschedule(struct k_work_delayable *work, int delay) {
    queued_work = work; queued_delay = delay; return 0;
}
static int k_work_schedule(struct k_work_delayable *work, int delay) {
    if (work == motion_work) {
        ++submit_count;
        if (submit_error) { return submit_error; }
        if (motion_pending) { return 0; }
        motion_pending = true; motion_delay = delay;
        return 1;
    }
    return k_work_reschedule(work, delay);
}
static int set_interrupt(const struct device *dev, bool enabled) {
    (void)dev;
    if (enabled && irq_error) { return irq_error; }
    irq_enabled = enabled; return 0;
}
static int gpio_pin_get_dt(const struct gpio_dt_spec *pin) { (void)pin; return irq_active; }
static int init_step(const struct device *dev) { (void)dev; return init_error; }
static int (*const async_init_fn[])(const struct device *) = {
    init_step, init_step, init_step, init_step
};
static const int async_init_delay[] = {200, 200, 50, 0};
'''

# Use the real register definitions, not independent copies of their values.
DEFINES = "#define BIT(n) (1U << (n))\n"
for macro in (
    "PMW3610_REG_SPI_CLK_ON_REQ", "PMW3610_SPI_CLOCK_CMD_ENABLE",
    "PMW3610_REG_SPI_PAGE0", "PMW3610_REG_RES_STEP",
    "PMW3610_SPI_CLOCK_CMD_DISABLE", "SPI_WRITE_BIT", "T_CLOCK_ON_DELAY_US",
    "PMW3610_HEALTH_CHECK_INTERVAL_MS",
):
    header = (ROOT / "src/pmw3610.h").read_text()
    DEFINES += re.search(r"^#define " + macro + r" .+$", header, re.M)[0] + "\n"
HARNESS = DEFINES + HARNESS
for name in ("check_sensor_configuration", "recover_sensor", "pmw3610_async_init"):
    HARNESS += function(name) + "\n"

HARNESS += r'''
static bool simulate_config_loss;
static int pmw3610_report_data(const struct device *dev) {
    if (simulate_config_loss) { recover_sensor(dev); return -EINVAL; }
    return 0;
}
'''
HARNESS += function("pmw3610_work_callback") + "\n"
HARNESS += function("schedule_motion_read") + "\n"
HARNESS += function("pmw3610_health_check") + "\n"

HARNESS += r'''
static void reset_bus(uint8_t value, int failure) {
    sensor_value = value; fail_step = failure; bus_step = 0; delay_us = 0;
}
int main(void) {
    struct pixart_data data = {.ready = true, .curr_cpi = 400};
    struct pixart_config config = {0};
    struct device dev = {.data = &data, .config = &config};
    data.dev = &dev;
    motion_work = &data.trigger_work;
    reset_bus(0x02, 0);
    assert(check_sensor_configuration(&dev) == 0 && bus_step == 5);
    /* Reset values with and without SWAPXY; also check each orientation bit. */
    const uint8_t bad[] = {0x86, 0x06, 0x82, 0x42, 0x22, 0x00, 0xff};
    for (unsigned i = 0; i < sizeof(bad); ++i) {
        reset_bus(bad[i], 0);
        assert(check_sensor_configuration(&dev) == -EINVAL && bus_step == 5);
    }
    /* Every transaction failure must be propagated, including cleanup. */
    for (int i = 1; i <= 5; ++i) {
        reset_bus(0x02, i);
        assert(check_sensor_configuration(&dev) == -EIO);
        assert(bus_step == (i == 1 ? 3 : i == 2 ? 4 : 5));
    }
    /* A valid snipe CPI must not trigger false recovery. */
    data.curr_cpi = 200;
    reset_bus(0x01, 0);
    assert(check_sensor_configuration(&dev) == 0);
    data.scroll_delta_x = data.scroll_delta_y = 9;
    data.ball_action_delta_x = data.ball_action_delta_y = 7;
    data.last_x = data.last_y = data.last_poll_time = 5;
    data.sw_smart_flag = true;
    recover_sensor(&dev);
    assert(!data.ready && !data.curr_cpi && !data.sw_smart_flag);
    assert(!data.scroll_delta_x && !data.scroll_delta_y);
    assert(!data.ball_action_delta_x && !data.ball_action_delta_y);
    assert(!data.last_x && !data.last_y && !data.last_poll_time);
    assert(data.async_init_step == ASYNC_INIT_STEP_POWER_UP);
    assert(queued_work == &data.init_work && queued_delay == K_NO_WAIT);
    init_error = -EIO;
    pmw3610_async_init(&data.init_work.work);
    assert(!data.ready && !irq_enabled && queued_delay == 1000);
    assert(data.async_init_step == ASYNC_INIT_STEP_POWER_UP);
    init_error = 0;
    for (int i = 0; i < ASYNC_INIT_STEP_COUNT; ++i) {
        pmw3610_async_init(&data.init_work.work);
        assert(data.ready == (i == ASYNC_INIT_STEP_COUNT - 1));
        assert(irq_enabled == data.ready);
    }
    /* The IRQ work callback must not undo recovery's interrupt suppression. */
    irq_enabled = 0;
    pmw3610_work_callback(&data.trigger_work.work);
    assert(irq_enabled && data.ready);
    irq_enabled = 0;
    simulate_config_loss = true;
    pmw3610_work_callback(&data.trigger_work.work);
    assert(!irq_enabled && !data.ready);

    /* Failure to arm the motion IRQ must not leave a falsely ready device. */
    data.async_init_step = ASYNC_INIT_STEP_CONFIGURE;
    irq_error = -EIO;
    pmw3610_async_init(&data.init_work.work);
    assert(!data.ready && !irq_enabled && queued_delay == 1000);
    assert(data.async_init_step == ASYNC_INIT_STEP_POWER_UP);
    irq_error = 0;

    /* The health check must not continually restart an in-progress init. */
    data.async_init_step = ASYNC_INIT_STEP_CHECK_OB1;
    bus_step = 0;
    pmw3610_health_check(&data.health_work.work);
    assert(bus_step == 0 && data.async_init_step == ASYNC_INIT_STEP_CHECK_OB1);
    assert(queued_work == &data.health_work && queued_delay == 1000);

    /* Healthy idle sensors rearm IRQs without producing movement or resets. */
    data.ready = true; data.curr_cpi = 400;
    reset_bus(0x02, 0);
    pmw3610_health_check(&data.health_work.work);
    assert(data.ready && irq_enabled && !submit_count && bus_step == 5);
    /* An asserted active-low motion line is serviced without any callback. */
    irq_active = 1;
    reset_bus(0x02, 0);
    pmw3610_health_check(&data.health_work.work);
    assert(data.ready && !irq_enabled && submit_count == 1);
    /* Work already queued (submit returns 0) is success, not an init restart. */
    assert(queued_work == &data.health_work && queued_delay == 1000);

    /* Lost configuration is detected even when no motion IRQ ever arrives. */
    reset_bus(0x86, 0);
    pmw3610_health_check(&data.health_work.work);
    assert(!data.ready && !irq_enabled && data.curr_cpi == 0);
    assert(data.async_init_step == ASYNC_INIT_STEP_POWER_UP);

    /* A GPIO or work-queue failure also enters recovery. */
    for (int failure = 0; failure < 3; ++failure) {
        data.ready = true; data.curr_cpi = 400;
        irq_active = failure == 0 ? -EIO : failure == 1 ? 0 : 1;
        irq_error = failure == 1 ? -EIO : 0;
        submit_error = failure == 2 ? -EBUSY : 0;
        reset_bus(0x02, 0);
        pmw3610_health_check(&data.health_work.work);
        assert(!data.ready && data.async_init_step == ASYNC_INIT_STEP_POWER_UP);
    }
    /* Paced reads run immediately after idle, then no more than once per 20ms. */
    submit_error = 0; motion_pending = false; now_ms = 100;
    data.next_report_at = 0;
    assert(schedule_motion_read(&dev) == 1 && motion_delay == 0);
    simulate_config_loss = false; irq_error = 0; data.ready = true;
    motion_pending = false;
    pmw3610_work_callback(&data.trigger_work.work);
    assert(data.next_report_at == 120);
    now_ms = 108;
    assert(schedule_motion_read(&dev) == 1 && motion_delay == 12);
    /* Repeated scheduling (including health checks) must retain that deadline. */
    now_ms = 112;
    assert(schedule_motion_read(&dev) == 0 && motion_delay == 12);
    motion_pending = false; now_ms = 200;
    assert(schedule_motion_read(&dev) == 1 && motion_delay == 0);
    recover_sensor(&dev);
    assert(data.next_report_at == 0 && !data.report_lock.locked);
    puts("PASS: recovery, init/IRQ failures, missed IRQs, paced motion deadlines");
    return 0;
}
'''

def run_harness(code):
    with tempfile.TemporaryDirectory(prefix="pmw3610-recovery-") as tmp:
        source = Path(tmp) / "test.c"
        binary = Path(tmp) / "test"
        source.write_text(code)
        subprocess.run([os.environ.get("CC", "cc"), "-std=c99", "-Wall", "-Wextra",
                        "-Werror", str(source), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    run_harness(HARNESS)
