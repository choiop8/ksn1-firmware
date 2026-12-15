/*
 * Caps lock LED driver for the KSN1 peripheral (left) half.
 *
 * ZMK's official `zmk,indicator-leds` driver (app/src/indicators/indicator_leds.c)
 * calls zmk_hid_indicators_get_current_profile() / zmk_endpoint_is_connected(),
 * which are only compiled when `(NOT CONFIG_ZMK_SPLIT) OR CONFIG_ZMK_SPLIT_ROLE_CENTRAL`
 * (see app/CMakeLists.txt). The caps lock LED here is physically on the
 * peripheral (left) half, so that driver can't be used - it would link-fail
 * with "undefined reference" on a peripheral build.
 *
 * Instead, this listens for zmk_hid_indicators_changed, which IS safe on a
 * peripheral: with CONFIG_ZMK_SPLIT_PERIPHERAL_HID_INDICATORS=y, central
 * pushes the raw indicator bitmask to the peripheral over BLE and this event
 * fires locally with no central-only APIs involved.
 *
 * This file only builds when both:
 *   - this board is not the split central (CONFIG_ZMK_SPLIT_ROLE_CENTRAL unset), and
 *   - the caps_lock_led alias actually exists in the active devicetree overlay
 * so non-split shields (e.g. settings_reset) that define neither simply skip
 * this file instead of hitting a missing-alias build error.
 *
 * NOTE: <zephyr/devicetree.h> must be included BEFORE the #if below, since
 * DT_NODE_EXISTS/DT_ALIAS are ordinary macros defined by that header - if the
 * #if runs first, the preprocessor treats them as plain (undefined) tokens
 * and errors out with "missing binary operator before token (".
 * CONFIG_ZMK_SPLIT_ROLE_CENTRAL doesn't need an include: Kconfig symbols are
 * injected globally via -imacros autoconf.h at the compiler invocation level.
 */

#include <zephyr/devicetree.h>

#if !defined(CONFIG_ZMK_SPLIT_ROLE_CENTRAL) && DT_NODE_EXISTS(DT_ALIAS(caps_lock_led))

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/led.h>

#include <zmk/event_manager.h>
#include <zmk/events/hid_indicators_changed.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/hid_indicators_types.h>
#include <dt-bindings/zmk/hid_indicators.h>

#define LED_GPIO_NODE_ID DT_COMPAT_GET_ANY_STATUS_OKAY(gpio_leds)

static const struct device *led_dev = DEVICE_DT_GET(LED_GPIO_NODE_ID);

static const uint8_t caps_lock_led_idx = DT_NODE_CHILD_IDX(DT_ALIAS(caps_lock_led));

static int caps_lock_led_listener(const zmk_event_t *eh) {
    const struct zmk_hid_indicators_changed *ev = as_zmk_hid_indicators_changed(eh);
    if (ev == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    if (ev->indicators & HID_INDICATOR_CAPS_LOCK) {
        led_on(led_dev, caps_lock_led_idx);
    } else {
        led_off(led_dev, caps_lock_led_idx);
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(caps_lock_led, caps_lock_led_listener);
ZMK_SUBSCRIPTION(caps_lock_led, zmk_hid_indicators_changed);

/* 절전(deep sleep) 직전에 캡스락 LED 끄기 (2026-12 추가).
 * nRF52840은 잠든 동안에도 GPIO 출력 상태를 유지하므로, 캡스락이 켜진
 * 채로 잠들면 LED가 자는 내내 켜져 배터리를 소모함. 깨어나면 칩이
 * 리셋되고, PC가 캡스락 상태를 다시 보내주면 그때 다시 켜짐. */
static int caps_lock_led_sleep_listener(const zmk_event_t *eh) {
    const struct zmk_activity_state_changed *ev = as_zmk_activity_state_changed(eh);
    if (ev != NULL && ev->state == ZMK_ACTIVITY_SLEEP) {
        led_off(led_dev, caps_lock_led_idx);
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(caps_lock_led_sleep, caps_lock_led_sleep_listener);
ZMK_SUBSCRIPTION(caps_lock_led_sleep, zmk_activity_state_changed);

#endif /* !CONFIG_ZMK_SPLIT_ROLE_CENTRAL && caps_lock_led alias exists */
