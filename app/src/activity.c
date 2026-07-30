/*
 * Copyright (c) 2020 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/poweroff.h>

#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#include <zmk/event_manager.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/events/sensor_event.h>

#include <zmk/pm.h>

#include <zmk/activity.h>

#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
#include <zmk/usb.h>
#endif

#if IS_ENABLED(CONFIG_ZMK_POINTING)
#include <zephyr/input/input.h>
#endif

bool is_usb_power_present(void) {
#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
    return zmk_usb_is_powered();
#else
    return false;
#endif /* IS_ENABLED(CONFIG_USB_DEVICE_STACK) */
}

#if IS_ENABLED(CONFIG_ZMK_SLEEP)
/* SLEEP-DEBUG (branch-only): breadcrumbs across the sleep-entry sequence,
 * kept in noinit RAM so they survive a reset-button press after a hang.
 * After a wedge: single-tap reset, plug USB, read the boot log. */
#include <string.h>
#include <nrfx.h>

#define ZMK_SLEEP_BC_MAGIC 0x51EEDB06

/* GPREGRET (nRF52 POWER peripheral): a dedicated 1-byte retention register,
 * documented to survive ANY reset except a true power-on-reset — including
 * a full pass back through the UF2 bootloader, which (unlike our own
 * noinit RAM, per the raw-magic dump showing a clean 0x00000000 every
 * time) appears to zero application SRAM before jumping to the app on
 * every boot. GPREGRET is the mechanism bootloaders themselves use for
 * double-reset detection, precisely because it is immune to that. Holds
 * the current sleep-entry stage (0 = not attempting sleep entry), updated
 * on every zmk_sleep_bc_mark() call; read (and cleared) at next boot. */
static uint8_t zmk_gpregret_read_and_clear(void) {
    uint8_t val = (uint8_t)NRF_POWER->GPREGRET;
    NRF_POWER->GPREGRET = 0;
    return val;
}

static uint8_t zmk_gpregret2_read_and_clear(void) {
    uint8_t val = (uint8_t)NRF_POWER->GPREGRET2;
    NRF_POWER->GPREGRET2 = 0;
    return val;
}

/* Sentinel test (v9): a fast, user-triggerable check that doesn't require
 * waiting for a real freeze. Written ONCE per boot, right after reading
 * whatever was there before. If a subsequent single reset-button press
 * (or a real WDT fire) still reads back the sentinel unchanged next boot,
 * that specific register did NOT retain/get-written-to across that reset
 * — disambiguating "retention itself fails on this board" from "the WDT
 * callback never ran/wrote." A real sleep_bc_mark() or WDT fire legitimately
 * overwrites these before the next boot, which is expected and fine. */
#define ZMK_GPREGRET_SENTINEL 0xDD
#define ZMK_GPREGRET2_SENTINEL 0xEE

struct zmk_sleep_bc {
    uint32_t magic;
    uint32_t stage;
    int64_t uptime_ms;
    char detail[48];
    /* Survives across multiple resets: which boot we are on since RAM was
     * last cold, and the last nonzero breadcrumb ever captured. */
    uint32_t boot_count;
    uint32_t hist_stage;
    uint32_t hist_boot;
    int64_t hist_uptime_ms;
    char hist_detail[48];
};

__noinit static struct zmk_sleep_bc zmk_sleep_bc;

/* Set while the SLEEP activity event is being dispatched so the event
 * manager can breadcrumb each listener callback (see event_manager.c). */
bool zmk_sleep_bc_in_sleep_event;

void zmk_sleep_bc_mark(uint32_t stage, const char *detail) {
    NRF_POWER->GPREGRET = (uint8_t)stage;

    zmk_sleep_bc.magic = ZMK_SLEEP_BC_MAGIC;
    zmk_sleep_bc.stage = stage;
    zmk_sleep_bc.uptime_ms = k_uptime_get();
    if (detail) {
        strncpy(zmk_sleep_bc.detail, detail, sizeof(zmk_sleep_bc.detail) - 1);
        zmk_sleep_bc.detail[sizeof(zmk_sleep_bc.detail) - 1] = '\0';
    } else {
        zmk_sleep_bc.detail[0] = '\0';
    }
}

static const char *const zmk_sleep_bc_stage_names[] = {
    "0 none",
    "1 raising SLEEP activity event (a listener may have hung)",
    "2 SLEEP event done, about to suspend devices",
    "3 suspending device (this device's PM action may have hung)",
    "4 all devices suspended, before sys_poweroff",
    "5 sys_poweroff reached (normal for a wake from deep sleep)",
};

/* ---- Watchdog + thread/queue liveness evidence (deadlock hunting) ----
 * A hardware WDT is fed only from the system workqueue. If the system WQ
 * starves for WDT_TIMEOUT_MS the chip resets itself (auto-unwedge) and the
 * warning interrupt records what was running into noinit RAM. Liveness
 * stamps show when each queue was last alive. */
#include <zephyr/drivers/watchdog.h>
#include <zmk/workqueue.h>

#define ZMK_WDT_EV_MAGIC 0xD06F00D5
#define ZMK_WDT_TIMEOUT_MS 30000
#define ZMK_WDT_FEED_INTERVAL_S 3

struct zmk_wdt_ev {
    uint32_t magic;
    uint32_t boot_count;
    int64_t syswq_last_ms;
    int64_t lowwq_last_ms;
    int64_t timer_last_ms;
    uint32_t wdt_fired;
    int64_t wdt_fired_ms;
    char wdt_thread[16];
};

__noinit static struct zmk_wdt_ev zmk_wdt_ev;
static struct zmk_wdt_ev zmk_wdt_ev_prev;
/* Each noinit struct's validity is tracked independently: a hiccup in one
 * must never cause the other's (possibly crucial) evidence to be discarded. */
static bool zmk_sleep_bc_valid;
static bool zmk_wdt_ev_valid;

static const struct device *const zmk_wdt_dev = DEVICE_DT_GET(DT_NODELABEL(wdt0));
static int zmk_wdt_channel = -1;

/* GPREGRET2: our one remaining byte of reset-proof storage (GPREGRET
 * itself holds the sleep-entry stage). Encodes which thread was running
 * at the exact moment the watchdog fired — computed here, while the
 * (soon to be wiped by the bootloader) noinit data is still valid, so the
 * conclusion survives even though the detail doesn't. */
#define ZMK_WDT_CULPRIT_UNKNOWN 0
#define ZMK_WDT_CULPRIT_SYSWQ 1   /* a work item on the system WQ itself is stuck */
#define ZMK_WDT_CULPRIT_LOWWQ 2   /* a work item on ZMK's low-priority WQ is stuck */
#define ZMK_WDT_CULPRIT_OTHER 3   /* some other thread is hogging the CPU, starving
                                   * the system WQ from ever running at all */

static const char *const zmk_wdt_culprit_names[] = {
    [ZMK_WDT_CULPRIT_UNKNOWN] = "unknown",
    [ZMK_WDT_CULPRIT_SYSWQ] = "system workqueue itself is stuck (a work item is "
                              "looping/blocking forever)",
    [ZMK_WDT_CULPRIT_LOWWQ] = "ZMK low-priority workqueue itself is stuck",
    [ZMK_WDT_CULPRIT_OTHER] = "some OTHER thread is hogging the CPU, starving the "
                              "system workqueue from running at all",
};

static void zmk_wdt_warning_cb(const struct device *dev, int channel_id) {
    ARG_UNUSED(dev);
    ARG_UNUSED(channel_id);
    /* nRF52 gives only ~2 LFCLK cycles (~61us) between this warning and the
     * actual hardware reset. Do the ONE thing that actually survives
     * (the GPREGRET2 write) FIRST, before spending any of that budget on
     * noinit-RAM bookkeeping we already know gets wiped by the bootloader
     * anyway — a prior build lost the GPREGRET2 write entirely because it
     * ran last, after uptime/name/strncpy ate the whole window. */
    k_tid_t cur = k_sched_current_thread_query();
    uint8_t culprit = ZMK_WDT_CULPRIT_OTHER;
    if (cur == &k_sys_work_q.thread) {
        culprit = ZMK_WDT_CULPRIT_SYSWQ;
#if IS_ENABLED(CONFIG_ZMK_LOW_PRIORITY_WORK_QUEUE)
    } else if (cur == &zmk_workqueue_lowprio_work_q()->thread) {
        culprit = ZMK_WDT_CULPRIT_LOWWQ;
#endif
    }
    NRF_POWER->GPREGRET2 = culprit;

    /* Best-effort only from here on — may not complete before reset. */
    zmk_wdt_ev.wdt_fired = 1;
    zmk_wdt_ev.wdt_fired_ms = k_uptime_get();
    const char *name = k_thread_name_get(cur);
    if (name) {
        strncpy(zmk_wdt_ev.wdt_thread, name, sizeof(zmk_wdt_ev.wdt_thread) - 1);
        zmk_wdt_ev.wdt_thread[sizeof(zmk_wdt_ev.wdt_thread) - 1] = '\0';
    } else {
        zmk_wdt_ev.wdt_thread[0] = '\0';
    }
}

/* System WQ: stamp liveness AND feed the watchdog. */
static void zmk_wdt_feed_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(zmk_wdt_feed_work, zmk_wdt_feed_work_cb);
static void zmk_wdt_feed_work_cb(struct k_work *work) {
    ARG_UNUSED(work);
    zmk_wdt_ev.syswq_last_ms = k_uptime_get();
    if (zmk_wdt_channel >= 0) {
        wdt_feed(zmk_wdt_dev, zmk_wdt_channel);
    }
    k_work_schedule(&zmk_wdt_feed_work, K_SECONDS(ZMK_WDT_FEED_INTERVAL_S));
}

/* Low-priority WQ: liveness stamp only. */
#if IS_ENABLED(CONFIG_ZMK_LOW_PRIORITY_WORK_QUEUE)
static void zmk_lowwq_stamp_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(zmk_lowwq_stamp_work, zmk_lowwq_stamp_work_cb);
static void zmk_lowwq_stamp_work_cb(struct k_work *work) {
    ARG_UNUSED(work);
    zmk_wdt_ev.lowwq_last_ms = k_uptime_get();
    k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &zmk_lowwq_stamp_work,
                                K_SECONDS(ZMK_WDT_FEED_INTERVAL_S));
}
#endif

/* Timer ISR: liveness stamp only (proves the tick/IRQ layer is alive). */
static void zmk_dbg_timer_cb(struct k_timer *timer) {
    ARG_UNUSED(timer);
    zmk_wdt_ev.timer_last_ms = k_uptime_get();
}
K_TIMER_DEFINE(zmk_dbg_timer, zmk_dbg_timer_cb, NULL);

/* Raw magic values exactly as found in noinit RAM at boot, captured before
 * anything overwrites them. Reported unconditionally every 30s so we can
 * tell "genuinely zeroed/random RAM" (retention truly failed) apart from
 * "some other bug" (e.g. wrong value, consistent non-zero garbage). */
static uint32_t zmk_sleep_bc_raw_magic;
static uint32_t zmk_wdt_ev_raw_magic;
/* GPREGRET value found at boot, i.e. the sleep-entry stage active at the
 * moment of whatever caused the PREVIOUS reset — immune to the noinit-RAM
 * wipe. Captured once in zmk_sleep_bc_boot_report(), reported every 30s. */
static uint8_t zmk_gpregret_at_boot;
static uint8_t zmk_gpregret2_at_boot;

static void zmk_sleep_bc_report_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(zmk_sleep_bc_report_work, zmk_sleep_bc_report_work_cb);

static void zmk_sleep_bc_report_work_cb(struct k_work *work) {
    ARG_UNUSED(work);

    LOG_WRN("SLEEP-DEBUG: raw magic at this boot's start: sleep_bc=0x%08x (want 0x%08x) "
            "wdt_ev=0x%08x (want 0x%08x)",
            zmk_sleep_bc_raw_magic, ZMK_SLEEP_BC_MAGIC, zmk_wdt_ev_raw_magic, ZMK_WDT_EV_MAGIC);

    /* GPREGRET: immune to the noinit-RAM wipe. A nonzero value here means
     * the PREVIOUS reset (whatever caused it) happened while stage N of
     * sleep-entry was in progress; 0 means it was NOT inside sleep-entry
     * at all when that reset occurred. */
    if (zmk_gpregret_at_boot == ZMK_GPREGRET_SENTINEL) {
        LOG_WRN("SLEEP-DEBUG: GPREGRET sentinel (0x%02x) survived UNCHANGED from last boot — "
                "retention works for this register across whatever reset just happened, and "
                "no sleep-entry stage was marked in between",
                ZMK_GPREGRET_SENTINEL);
    } else if (zmk_gpregret_at_boot != 0 &&
               zmk_gpregret_at_boot < ARRAY_SIZE(zmk_sleep_bc_stage_names)) {
        LOG_WRN("SLEEP-DEBUG: GPREGRET says the LAST reset happened during sleep-entry stage "
                "[%s] (this survives even when noinit RAM does not)",
                zmk_sleep_bc_stage_names[zmk_gpregret_at_boot]);
    } else {
        LOG_WRN("SLEEP-DEBUG: GPREGRET read 0x%02x at boot (sentinel was 0x%02x, so this "
                "register did NOT simply retain its prior value across the last reset)",
                zmk_gpregret_at_boot, ZMK_GPREGRET_SENTINEL);
    }

    /* GPREGRET2: which thread the watchdog caught running, if it fired.
     * Only meaningful when the reset was actually watchdog-triggered —
     * check RESETREAS' WATCHDOG bit alongside this. */
    if (zmk_gpregret2_at_boot == ZMK_GPREGRET2_SENTINEL) {
        LOG_WRN("SLEEP-DEBUG: GPREGRET2 sentinel (0x%02x) survived UNCHANGED from last boot — "
                "the WDT culprit-write was never reached (callback didn't fire, or didn't get "
                "this far) across whatever reset just happened",
                ZMK_GPREGRET2_SENTINEL);
    } else if (zmk_gpregret2_at_boot < ARRAY_SIZE(zmk_wdt_culprit_names)) {
        LOG_WRN("SLEEP-DEBUG: GPREGRET2 culprit code from last boot: %s",
                zmk_wdt_culprit_names[zmk_gpregret2_at_boot]);
    } else {
        LOG_WRN("SLEEP-DEBUG: GPREGRET2 read 0x%02x at boot (sentinel was 0x%02x, and it's not "
                "a known culprit code either — this register did NOT simply retain its prior "
                "value across the last reset)",
                zmk_gpregret2_at_boot, ZMK_GPREGRET2_SENTINEL);
    }

    /* Sleep-entry breadcrumb history (survives multiple resets). */
    if (zmk_sleep_bc.hist_stage != 0 &&
        zmk_sleep_bc.hist_stage < ARRAY_SIZE(zmk_sleep_bc_stage_names)) {
        LOG_WRN("SLEEP-DEBUG: boot #%u (RAM %s); last sleep-entry breadcrumb: stage [%s]%s%s at "
                "uptime %lld ms, recorded on boot #%u",
                zmk_sleep_bc.boot_count, zmk_sleep_bc_valid ? "survived reset" : "was cold",
                zmk_sleep_bc_stage_names[zmk_sleep_bc.hist_stage],
                zmk_sleep_bc.hist_detail[0] ? " dev=" : "", zmk_sleep_bc.hist_detail,
                zmk_sleep_bc.hist_uptime_ms, zmk_sleep_bc.hist_boot);
    } else {
        LOG_INF("SLEEP-DEBUG: boot #%u (RAM %s); no sleep-entry breadcrumb since cold boot",
                zmk_sleep_bc.boot_count, zmk_sleep_bc_valid ? "survived reset" : "was cold");
    }

    /* Watchdog evidence from the previous boot. */
    if (zmk_wdt_ev_valid && zmk_wdt_ev_prev.wdt_fired) {
        LOG_WRN("SLEEP-DEBUG: WATCHDOG fired last boot at uptime %lld ms in thread '%s'; "
                "sys WQ last alive %lld ms (starved %lld ms), lowprio WQ %lld ms, timer %lld ms",
                zmk_wdt_ev_prev.wdt_fired_ms, zmk_wdt_ev_prev.wdt_thread,
                zmk_wdt_ev_prev.syswq_last_ms,
                zmk_wdt_ev_prev.wdt_fired_ms - zmk_wdt_ev_prev.syswq_last_ms,
                zmk_wdt_ev_prev.lowwq_last_ms, zmk_wdt_ev_prev.timer_last_ms);
    } else if (!zmk_wdt_ev_valid) {
        /* Should be rare: only a true power loss (not a WDT/soft reset)
         * should ever land here. Surfaced explicitly so a bug here is
         * visible rather than silently swallowing WDT evidence again. */
        LOG_WRN("SLEEP-DEBUG: WDT evidence area was NOT retained across the last reset "
                "(unexpected unless this was a power-cycle or fresh flash)");
    }

    k_work_schedule(&zmk_sleep_bc_report_work, K_SECONDS(30));
}

static int zmk_sleep_bc_boot_report(void) {
    zmk_gpregret_at_boot = zmk_gpregret_read_and_clear();
    zmk_gpregret2_at_boot = zmk_gpregret2_read_and_clear();
    NRF_POWER->GPREGRET = ZMK_GPREGRET_SENTINEL;
    NRF_POWER->GPREGRET2 = ZMK_GPREGRET2_SENTINEL;
    zmk_sleep_bc_raw_magic = zmk_sleep_bc.magic;
    zmk_wdt_ev_raw_magic = zmk_wdt_ev.magic;

    /* Validate/roll EACH noinit struct independently — a hiccup or
     * genuine corruption in one must never discard the other's evidence. */
    zmk_sleep_bc_valid = (zmk_sleep_bc.magic == ZMK_SLEEP_BC_MAGIC);
    if (!zmk_sleep_bc_valid) {
        memset(&zmk_sleep_bc, 0, sizeof(zmk_sleep_bc));
        zmk_sleep_bc.magic = ZMK_SLEEP_BC_MAGIC;
        zmk_sleep_bc.boot_count = 1;
    } else {
        zmk_sleep_bc.boot_count++;
        if (zmk_sleep_bc.stage != 0) {
            zmk_sleep_bc.hist_stage = zmk_sleep_bc.stage;
            zmk_sleep_bc.hist_boot = zmk_sleep_bc.boot_count - 1;
            zmk_sleep_bc.hist_uptime_ms = zmk_sleep_bc.uptime_ms;
            memcpy(zmk_sleep_bc.hist_detail, zmk_sleep_bc.detail,
                   sizeof(zmk_sleep_bc.hist_detail));
            zmk_sleep_bc.stage = 0;
            zmk_sleep_bc.detail[0] = '\0';
        }
    }

    zmk_wdt_ev_valid = (zmk_wdt_ev.magic == ZMK_WDT_EV_MAGIC);
    if (!zmk_wdt_ev_valid) {
        memset(&zmk_wdt_ev, 0, sizeof(zmk_wdt_ev));
        zmk_wdt_ev.magic = ZMK_WDT_EV_MAGIC;
        zmk_wdt_ev.boot_count = 1;
        memset(&zmk_wdt_ev_prev, 0, sizeof(zmk_wdt_ev_prev));
    } else {
        /* Preserve WDT evidence for reporting, then reset live fields. */
        zmk_wdt_ev_prev = zmk_wdt_ev;
        zmk_wdt_ev.boot_count++;
        zmk_wdt_ev.wdt_fired = 0;
        zmk_wdt_ev.wdt_thread[0] = '\0';
        zmk_wdt_ev.syswq_last_ms = zmk_wdt_ev.lowwq_last_ms = zmk_wdt_ev.timer_last_ms = 0;
    }

    /* Arm the watchdog. */
    if (device_is_ready(zmk_wdt_dev)) {
        const struct wdt_timeout_cfg cfg = {
            .window = {.min = 0, .max = ZMK_WDT_TIMEOUT_MS},
            .callback = zmk_wdt_warning_cb,
            .flags = WDT_FLAG_RESET_SOC,
        };
        zmk_wdt_channel = wdt_install_timeout(zmk_wdt_dev, &cfg);
        if (zmk_wdt_channel < 0 || wdt_setup(zmk_wdt_dev, WDT_OPT_PAUSE_HALTED_BY_DBG) < 0) {
            LOG_ERR("SLEEP-DEBUG: failed to arm watchdog (%d)", zmk_wdt_channel);
            zmk_wdt_channel = -1;
        } else {
            LOG_INF("SLEEP-DEBUG: watchdog armed (%d ms, fed from system WQ)", ZMK_WDT_TIMEOUT_MS);
        }
    } else {
        LOG_ERR("SLEEP-DEBUG: wdt0 not ready");
    }

    k_work_schedule(&zmk_wdt_feed_work, K_NO_WAIT);
#if IS_ENABLED(CONFIG_ZMK_LOW_PRIORITY_WORK_QUEUE)
    k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &zmk_lowwq_stamp_work, K_NO_WAIT);
#endif
    k_timer_start(&zmk_dbg_timer, K_SECONDS(ZMK_WDT_FEED_INTERVAL_S),
                  K_SECONDS(ZMK_WDT_FEED_INTERVAL_S));
    k_work_schedule(&zmk_sleep_bc_report_work, K_SECONDS(5));
    return 0;
}
SYS_INIT(zmk_sleep_bc_boot_report, APPLICATION, 98);
#endif /* IS_ENABLED(CONFIG_ZMK_SLEEP) */

static enum zmk_activity_state activity_state;

static uint32_t activity_last_uptime;

#define MAX_IDLE_MS CONFIG_ZMK_IDLE_TIMEOUT

#if IS_ENABLED(CONFIG_ZMK_SLEEP)
#define MAX_SLEEP_MS CONFIG_ZMK_IDLE_SLEEP_TIMEOUT
#endif

int raise_event(void) {
    return raise_zmk_activity_state_changed(
        (struct zmk_activity_state_changed){.state = activity_state});
}

int set_state(enum zmk_activity_state state) {
    if (activity_state == state)
        return 0;

    activity_state = state;
    return raise_event();
}

enum zmk_activity_state zmk_activity_get_state(void) { return activity_state; }

static int note_activity(void) {
    activity_last_uptime = k_uptime_get();

    return set_state(ZMK_ACTIVITY_ACTIVE);
}

static int activity_event_listener(const zmk_event_t *eh) { return note_activity(); }

void activity_work_handler(struct k_work *work) {
    int32_t current = k_uptime_get();
    int32_t inactive_time = current - activity_last_uptime;
#if IS_ENABLED(CONFIG_ZMK_SLEEP)
    if (inactive_time > MAX_SLEEP_MS && !is_usb_power_present()) {
        // Put devices in suspend power mode before sleeping
        zmk_sleep_bc_mark(1, NULL);
        zmk_sleep_bc_in_sleep_event = true;
        set_state(ZMK_ACTIVITY_SLEEP);
        zmk_sleep_bc_in_sleep_event = false;
        zmk_sleep_bc_mark(2, NULL);

        if (zmk_pm_suspend_devices() < 0) {
            LOG_ERR("Failed to suspend all the devices");
            zmk_pm_resume_devices();
            zmk_sleep_bc_mark(0, NULL);
            return;
        }

        zmk_sleep_bc_mark(5, NULL);
        sys_poweroff();
    } else
#endif /* IS_ENABLED(CONFIG_ZMK_SLEEP) */
        if (inactive_time > MAX_IDLE_MS) {
            set_state(ZMK_ACTIVITY_IDLE);
        }
}

K_WORK_DEFINE(activity_work, activity_work_handler);

void activity_expiry_function(struct k_timer *_timer) { k_work_submit(&activity_work); }

K_TIMER_DEFINE(activity_timer, activity_expiry_function, NULL);

static int activity_init(void) {
    activity_last_uptime = k_uptime_get();

    k_timer_start(&activity_timer, K_SECONDS(1), K_SECONDS(1));
    return 0;
}

ZMK_LISTENER(activity, activity_event_listener);
ZMK_SUBSCRIPTION(activity, zmk_position_state_changed);
ZMK_SUBSCRIPTION(activity, zmk_sensor_event);

#if IS_ENABLED(CONFIG_ZMK_POINTING)

static void note_activity_work_cb(struct k_work *_work) { note_activity(); }

K_WORK_DEFINE(note_activity_work, note_activity_work_cb);

static void activity_input_listener(struct input_event *ev, void *user_data) {
    k_work_submit(&note_activity_work);
}

INPUT_CALLBACK_DEFINE(NULL, activity_input_listener, NULL);

#endif

SYS_INIT(activity_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
