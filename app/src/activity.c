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

#define ZMK_SLEEP_BC_MAGIC 0x51EEDB06

struct zmk_sleep_bc {
    uint32_t magic;
    uint32_t stage;
    int64_t uptime_ms;
    char detail[48];
};

__noinit static struct zmk_sleep_bc zmk_sleep_bc;

/* Set while the SLEEP activity event is being dispatched so the event
 * manager can breadcrumb each listener callback (see event_manager.c). */
bool zmk_sleep_bc_in_sleep_event;

void zmk_sleep_bc_mark(uint32_t stage, const char *detail) {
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

/* Copy of the breadcrumb the previous boot left behind, re-logged
 * periodically so it is visible whenever a USB console attaches (the
 * one-shot boot log is long gone from the ring buffer by then). */
static struct zmk_sleep_bc zmk_sleep_bc_prev;

static void zmk_sleep_bc_report_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(zmk_sleep_bc_report_work, zmk_sleep_bc_report_work_cb);

static void zmk_sleep_bc_report_work_cb(struct k_work *work) {
    ARG_UNUSED(work);

    if (zmk_sleep_bc_prev.magic == ZMK_SLEEP_BC_MAGIC && zmk_sleep_bc_prev.stage != 0 &&
        zmk_sleep_bc_prev.stage < ARRAY_SIZE(zmk_sleep_bc_stage_names)) {
        LOG_WRN("SLEEP-DEBUG breadcrumb from previous boot: stage [%s]%s%s at uptime %lld ms",
                zmk_sleep_bc_stage_names[zmk_sleep_bc_prev.stage],
                zmk_sleep_bc_prev.detail[0] ? " dev=" : "", zmk_sleep_bc_prev.detail,
                zmk_sleep_bc_prev.uptime_ms);
    } else {
        LOG_INF("SLEEP-DEBUG: no breadcrumb from previous boot");
    }

    k_work_schedule(&zmk_sleep_bc_report_work, K_SECONDS(30));
}

static int zmk_sleep_bc_boot_report(void) {
    zmk_sleep_bc_prev = zmk_sleep_bc;

    zmk_sleep_bc.magic = ZMK_SLEEP_BC_MAGIC;
    zmk_sleep_bc.stage = 0;
    zmk_sleep_bc.detail[0] = '\0';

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
