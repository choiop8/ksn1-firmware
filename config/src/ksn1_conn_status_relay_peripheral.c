/*
 * Drives status_led (physically on the peripheral/left half, see
 * ksn_1_left.overlay) to show whether the CENTRAL half (currently
 * ksn_1_right) is connected to a PC/host - NOT whether the two keyboard
 * halves are linked to each other (that was the previous behavior, via
 * zmk-poor-mans-led-indicator's CONFIG_INDICATOR_LED_SHOW_PERIPHERAL_BLE,
 * now disabled in ksn_1_left.conf).
 *
 * Solid on   = central has an active host connection (USB or BLE), and at
 *              least KSN1_PROFILE_MIN_CYCLES blink-cycles have already
 *              played since the last profile switch / disconnect (see
 *              below) - never jumps straight to solid without that.
 * Blinking   = no active host connection: blinks out (active profile
 *              index + 1) short pulses, pauses, then repeats for as long
 *              as disconnected. This doubles as "which profile am I on"
 *              feedback - switching to an already-paired profile that
 *              reconnects almost instantly still plays at least
 *              KSN1_PROFILE_MIN_CYCLES full cycles before settling solid,
 *              so a fast reconnect can't rob the user of the readout.
 *
 * 출력(USB/BT) 표시 (2026-12 추가)
 * --------------------------------
 * 오른쪽 하프에는 LED가 없어서 "지금 키 입력이 USB로 나가는지 BT로
 * 나가는지"를 볼 방법이 없었음. central이 보내는 [2]번 바이트(현재 출력,
 * ksn1_conn_status_relay.h 참고)를 받아 이 LED 하나로 같이 보여줌:
 *
 *   연결 안 됨       : 짧게 (프로필 번호+1)번 깜빡 -> 쉬고 -> 반복 (예전과 동일)
 *   BT로 연결        : 짧게 프로필 번호만큼 깜빡이는 걸 몇 번 보여준 뒤
 *                      "켜짐 + 3초마다 한 번 짧게 꺼짐(윙크)"
 *   USB로 연결       : 길게 3번 깜빡인 뒤 "계속 켜짐" (윙크 없음)
 *   (예전 오른쪽 펌웨어라 출력 정보가 안 오면: 예전처럼 계속 켜짐)
 *
 *   오른쪽과 연락 끊김: 아주 짧게 2번 깜빡 -> 1.5초 쉬고 -> 반복
 *                      (2026-12-15 추가, 아래 "오래된 상태" 참고)
 *
 * 즉 평소에 LED가 가만히 켜져 있으면 USB, 3초마다 깜빡 꺼지면 BT.
 * FN+6으로 바꾸거나 USB를 꽂고 뽑으면 위 읽기 패턴이 다시 재생됨.
 *
 * 오래된 상태 표시 방지 (2026-12-15 추가)
 * ---------------------------------------
 * 예전엔 오른쪽이 잠들거나 꺼져서 좌우 연결이 끊겨도, 왼쪽은 마지막으로
 * 받은 상태("BT 연결됨" 윙크)를 그대로 계속 보여줬음. 2026-12-15 제보
 * ("왼쪽은 3초마다 윙크하는데 BT 입력이 안 됨")에서 이 때문에 실제 상태를
 * 알 수 없었음. central은 상태가 안 바뀌어도 2초마다 다시 보내주므로
 * (KSN1_RESEND_TICKS), KSN1_STALE_MS 동안 아무것도 안 오면 "오른쪽과 연락
 * 끊김" 패턴으로 바꿈. 다시 받기 시작하면 바로 정상 표시로 돌아옴.
 *
 * 절전(deep sleep) 대응 (2026-12 추가)
 * ------------------------------------
 * nRF52840은 deep sleep(System OFF) 중에도 GPIO 출력 상태를 그대로
 * 유지함. LED가 켜진 채로 잠들면 자는 동안 계속 켜져 배터리를 먹으므로,
 * ZMK가 잠들기 직전에 보내는 ZMK_ACTIVITY_SLEEP 이벤트를 받아 LED를 끄고
 * 깜빡임 작업도 멈춤. 깨어날 때는 칩이 리셋되면서 처음부터 다시 시작함.
 *
 * WHY THIS NEEDS ITS OWN GATT SERVICE
 * ------------------------------------
 * ZMK's only built-in central->peripheral data channel is HID indicators
 * (CONFIG_ZMK_SPLIT_PERIPHERAL_HID_INDICATORS, already used by
 * ksn1_peripheral_indicators.c for the caps lock LED on this same board).
 * That channel is populated exclusively from real host Set_Report(Output)
 * data deep inside ZMK core (app/src/hid_indicators.c) and has no public
 * setter we could call from an out-of-tree file to inject a synthetic
 * "host connected" bit - so it can't be reused here. zmk-poor-mans-
 * led-indicator's SHOW_PERIPHERAL_BLE option only ever had access to the
 * peripheral<->central link state for the same underlying reason: from
 * the peripheral, central-only functions like zmk_endpoint_is_connected()
 * simply aren't linkable (see the comment at the top of
 * ksn1_peripheral_indicators.c).
 *
 * So instead, this file registers one small extra GATT service (its own
 * private UUIDs, see ksn1_conn_status_relay.h) directly on top of the SAME
 * BLE connection the two halves already use for ZMK's split protocol.
 * ksn1_conn_status_relay_central.c (built only on ksn_1_right) writes a
 * 3-byte payload ([0]=host connected, [1]=active BLE profile index,
 * [2]=current output USB/BT - added 2026-12, see above) to
 * this characteristic whenever either value changes (plus a periodic
 * resend regardless, for self-healing - see KSN1_RESEND_TICKS there).
 * This file receives those bytes and drives the LED accordingly.
 *
 * Only builds on the peripheral (mirrors the guard used in
 * ksn1_peripheral_indicators.c) and only if the status_led alias exists.
 */

#include <zephyr/devicetree.h>

#if !defined(CONFIG_ZMK_SPLIT_ROLE_CENTRAL) && DT_NODE_EXISTS(DT_ALIAS(status_led))

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/drivers/led.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/logging/log.h>

#include <zmk/event_manager.h>
#include <zmk/events/activity_state_changed.h>

#include "ksn1_conn_status_relay.h"

LOG_MODULE_REGISTER(ksn1_conn_status_relay_peripheral, CONFIG_ZMK_LOG_LEVEL);

/* Faster blink used while we have never received a single byte from the
 * central. This is a deliberate diagnostic: it can't be confused with the
 * profile-count cycle below, so the board itself says "delivery path is
 * broken" with no serial log needed:
 *   fast (100ms) = nothing ever arrived from the central -> delivery path
 *   profile-count cycle (see below) = central is talking to us, this is
 *                  its actual reported state
 * Once the first byte arrives this is never used again for the rest of
 * the session. */
#define KSN1_CONN_STATUS_SILENT_MS 100

/* Profile-count blink cycle, played whenever there is no active host
 * connection: (active profile index + 1) pulses of ON_MS/OFF_MS, then a
 * CYCLE_PAUSE_MS gap, then repeat for as long as disconnected. The "+1"
 * is so profile 0 still blinks once instead of looking identical to "no
 * signal at all". MIN_CYCLES is the minimum number of full cycles played
 * after any profile switch (or a drop from a previously-solid state)
 * before "connected" is allowed to turn the LED solid - without this, an
 * already-paired profile that reconnects in well under a second would
 * flash the count too briefly to read, or not at all. */
#define KSN1_PROFILE_BLINK_ON_MS 150
#define KSN1_PROFILE_BLINK_OFF_MS 150
#define KSN1_PROFILE_CYCLE_PAUSE_MS 700
#define KSN1_PROFILE_MIN_CYCLES 5

/* USB 연결 읽기 패턴: 길게 3번 깜빡(켜짐 600ms / 꺼짐 300ms) 한 사이클만
 * 보여주고 계속 켜짐으로 전환. 프로필 깜빡임(150ms)과 길이가 확연히
 * 달라서 헷갈리지 않음. */
#define KSN1_USB_BLINK_ON_MS 600
#define KSN1_USB_BLINK_OFF_MS 300
#define KSN1_USB_PULSES 3
#define KSN1_USB_MIN_CYCLES 1

/* BT 연결 상태 유지 표시: 켜져 있다가 WINK_PERIOD_MS마다 WINK_OFF_MS
 * 동안만 꺼짐. 꺼지는 시간이 짧아 거슬리지 않으면서도, USB(계속 켜짐)와
 * 구분됨. */
#define KSN1_BT_WINK_PERIOD_MS 3000
#define KSN1_BT_WINK_OFF_MS 150

/* 오른쪽과 연락 끊김 패턴: 아주 짧게 2번(60ms 켜짐/120ms 꺼짐) 깜빡이고
 * 1.5초 쉼. 다른 어떤 패턴과도 리듬이 달라 구분됨. */
#define KSN1_LOST_BLINK_ON_MS 60
#define KSN1_LOST_BLINK_OFF_MS 120
#define KSN1_LOST_PULSES 2
#define KSN1_LOST_PAUSE_MS 1500

/* central은 2초마다 상태를 다시 보내므로, 이만큼(약 3번 연속 놓침) 아무것도
 * 안 오면 오른쪽과 연락이 끊긴 것으로 판단. STALE_CHECK_MS마다 확인. */
#define KSN1_STALE_MS 7000
#define KSN1_STALE_CHECK_MS 1000

#define LED_GPIO_NODE_ID DT_COMPAT_GET_ANY_STATUS_OKAY(gpio_leds)

static const struct device *led_dev = DEVICE_DT_GET(LED_GPIO_NODE_ID);
static const uint8_t status_led_idx = DT_NODE_CHILD_IDX(DT_ALIAS(status_led));

static bool host_connected;
/* central이 알려준 현재 출력 (KSN1_OUTPUT_*). 2바이트만 오면 UNKNOWN. */
static uint8_t current_output = KSN1_OUTPUT_UNKNOWN;
/* 지금 재생 중인 읽기 패턴 종류. 이 값이 바뀔 때만 패턴을 처음부터
 * 다시 시작함 (아래 cycle_kind_for() 참고). */
enum cycle_kind { CYCLE_PROFILE, CYCLE_USB, CYCLE_LOST };
/* 마지막으로 central에게서 상태를 받은 시각, 그리고 지금 "연락 끊김"
 * 상태인지 - 위 "오래된 상태 표시 방지" 주석 참고 */
static int64_t last_write_ms;
static bool split_lost;
static struct k_work_delayable stale_work;
static void stale_work_handler(struct k_work *work); /* 정의는 파일 아래쪽 */
static enum cycle_kind current_kind = CYCLE_PROFILE;
/* 잠들기 직전에 true가 되어 이후의 모든 LED 갱신을 막음. */
static bool going_to_sleep;
static bool ever_heard_from_central;
static bool have_applied_once;
static bool led_phys_on;

/* Profile-count cycle state. */
static uint8_t current_profile;
static uint8_t blink_index;   /* which pulse within the current cycle (0-based) */
static bool blink_on_phase;   /* mid-pulse: currently in the "on" half? */
static bool in_pause;         /* between cycles, waiting out CYCLE_PAUSE_MS */
static uint8_t cycles_played; /* full cycles completed since the last reset */
static bool settled_solid;    /* true once MIN_CYCLES was met and we've gone solid */

static struct k_work_delayable blink_work;

static void set_led(bool on) {
    if (going_to_sleep) {
        on = false; /* 잠드는 중엔 무조건 끔 - 위 "절전 대응" 주석 참고 */
    }
    led_phys_on = on;
    if (on) {
        led_on(led_dev, status_led_idx);
    } else {
        led_off(led_dev, status_led_idx);
    }
}

/* 연결/출력 상태에 맞는 읽기 패턴 종류: USB로 연결돼 있으면 USB 패턴,
 * 그 외(BT 연결, 연결 없음, 출력 정보 없음)는 기존 프로필 번호 패턴. */
static enum cycle_kind cycle_kind_for(bool connected, uint8_t output) {
    if (split_lost) {
        return CYCLE_LOST;
    }
    return (connected && output == KSN1_OUTPUT_USB) ? CYCLE_USB : CYCLE_PROFILE;
}

static uint16_t cycle_on_ms(void) {
    switch (current_kind) {
    case CYCLE_USB:
        return KSN1_USB_BLINK_ON_MS;
    case CYCLE_LOST:
        return KSN1_LOST_BLINK_ON_MS;
    default:
        return KSN1_PROFILE_BLINK_ON_MS;
    }
}

static uint16_t cycle_off_ms(void) {
    switch (current_kind) {
    case CYCLE_USB:
        return KSN1_USB_BLINK_OFF_MS;
    case CYCLE_LOST:
        return KSN1_LOST_BLINK_OFF_MS;
    default:
        return KSN1_PROFILE_BLINK_OFF_MS;
    }
}

static uint16_t cycle_pause_ms(void) {
    return current_kind == CYCLE_LOST ? KSN1_LOST_PAUSE_MS : KSN1_PROFILE_CYCLE_PAUSE_MS;
}

/* 한 사이클의 깜빡임 횟수. 프로필 패턴은 (프로필 번호 + 1)번이라
 * 프로필 0도 한 번은 깜빡임. */
static uint8_t cycle_pulses(void) {
    switch (current_kind) {
    case CYCLE_USB:
        return KSN1_USB_PULSES;
    case CYCLE_LOST:
        return KSN1_LOST_PULSES;
    default:
        return (uint8_t)(current_profile + 1);
    }
}

static uint8_t cycle_min_cycles(void) {
    return current_kind == CYCLE_USB ? KSN1_USB_MIN_CYCLES : KSN1_PROFILE_MIN_CYCLES;
}

/* 읽기 패턴이 끝나고 "연결됨" 상태로 자리잡았을 때의 표시.
 * BT면 윙크(켜짐 + 주기적으로 짧게 꺼짐), 그 외(USB, 출력 정보 없음)는
 * 계속 켜짐. */
static void show_settled(void) {
    set_led(true);
    if (current_output == KSN1_OUTPUT_BLE) {
        k_work_reschedule(&blink_work, K_MSEC(KSN1_BT_WINK_PERIOD_MS));
    } else {
        k_work_cancel_delayable(&blink_work);
    }
}

static void start_cycle(void) {
    blink_index = 0;
    blink_on_phase = true;
    in_pause = false;
    set_led(true);
    k_work_reschedule(&blink_work, K_MSEC(cycle_on_ms()));
}

static void blink_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    if (going_to_sleep) {
        return; /* 잠드는 중 - 더 이상 아무것도 다시 예약하지 않음 */
    }

    if (settled_solid) {
        /* 연결 상태로 자리잡은 뒤에 이 작업이 돈다는 건 BT 윙크 중이라는
         * 뜻 (USB/UNKNOWN은 show_settled()에서 작업을 취소함).
         * 켜져 있으면 잠깐 끄고, 꺼져 있으면 다시 켜고 다음 윙크까지 대기. */
        if (current_output != KSN1_OUTPUT_BLE) {
            set_led(true);
            return;
        }
        if (led_phys_on) {
            set_led(false);
            k_work_reschedule(&blink_work, K_MSEC(KSN1_BT_WINK_OFF_MS));
        } else {
            set_led(true);
            k_work_reschedule(&blink_work, K_MSEC(KSN1_BT_WINK_PERIOD_MS));
        }
        return;
    }

    if (!ever_heard_from_central) {
        /* Delivery-path diagnostic flicker - see KSN1_CONN_STATUS_SILENT_MS. */
        set_led(!led_phys_on);
        k_work_reschedule(&blink_work, K_MSEC(KSN1_CONN_STATUS_SILENT_MS));
        return;
    }

    if (in_pause) {
        /* A cycle just finished. Only now do we check whether we're
         * allowed to settle solid - never mid-pulse, so a connect event
         * arriving mid-blink can't cut a pulse short and make it
         * unreadable. */
        if (host_connected && cycles_played >= cycle_min_cycles()) {
            settled_solid = true;
            show_settled(); /* 계속 켜짐(USB) 또는 윙크(BT) */
            return;
        }
        start_cycle();
        return;
    }

    if (blink_on_phase) {
        set_led(false);
        blink_on_phase = false;
        k_work_reschedule(&blink_work, K_MSEC(cycle_off_ms()));
        return;
    }

    /* Finished one full pulse (on+off). One cycle = cycle_pulses() pulses
     * ((current_profile + 1) for the profile readout, so profile 0 still
     * blinks once instead of looking like "no signal"). */
    if (++blink_index >= cycle_pulses()) {
        cycles_played++;
        in_pause = true;
        set_led(false);
        k_work_reschedule(&blink_work, K_MSEC(cycle_pause_ms()));
        return;
    }

    blink_on_phase = true;
    set_led(true);
    k_work_reschedule(&blink_work, K_MSEC(cycle_on_ms()));
}

static void apply_state(bool connected, uint8_t profile, uint8_t output) {
    enum cycle_kind new_kind = cycle_kind_for(connected, output);
    /* 출력이 USB<->BT로 바뀌었거나(FN+6, 케이블 꽂기/뽑기) 연결이 생기고
     * 끊기면서 패턴 종류가 바뀌면 새 패턴을 처음부터 보여줌. */
    bool kind_changed = (new_kind != current_kind);
    /* USB로 쓰는 중에 BT 프로필만 바꾼 건 출력과 상관없으므로 무시 */
    bool profile_changed = (profile != current_profile) && new_kind == CYCLE_PROFILE;
    /* A drop from an already-solid display is treated the same as a
     * profile switch: restart the count from zero so the next connect
     * (to the same or a different profile) always gets a full readout,
     * not just whatever cycle happened to be mid-flight. */
    bool fresh_drop = (settled_solid && !connected);
    /* 이미 자리잡은 상태에서 출력만 BT<->UNKNOWN 등으로 바뀐 경우는
     * 패턴 종류가 같아도 윙크/계속 켜짐 표시를 갱신해야 함 */
    bool settled_output_changed = settled_solid && output != current_output;
    bool force_restart = !have_applied_once || profile_changed || fresh_drop || kind_changed;

    have_applied_once = true;
    current_profile = profile;
    host_connected = connected;
    current_output = output;
    current_kind = new_kind;

    if (force_restart) {
        cycles_played = 0;
        settled_solid = false;
        k_work_cancel_delayable(&blink_work);
        start_cycle();
        return;
    }

    if (settled_solid && settled_output_changed) {
        show_settled();
    }
    /* Otherwise a cycle is already running (or about to enter its pause) -
     * it picks up the latest host_connected/cycles_played on its own at
     * the next pause boundary, nothing to do here. */
}

static ssize_t on_write(struct bt_conn *conn, const struct bt_gatt_attr *attr, const void *buf,
                        uint16_t len, uint16_t offset, uint8_t flags) {
    ARG_UNUSED(conn);
    ARG_UNUSED(attr);
    ARG_UNUSED(offset);
    ARG_UNUSED(flags);

    if (len < 2) {
        return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
    }

    ever_heard_from_central = true;
    last_write_ms = k_uptime_get();
    /* 연락 끊김 상태였다면 해제 - 아래 apply_state()에서 패턴 종류가
     * CYCLE_LOST에서 바뀌므로 새 상태 표시가 처음부터 다시 시작됨 */
    split_lost = false;

    const uint8_t *bytes = buf;
    /* [2](현재 출력)는 2026-12에 추가됨. 예전 오른쪽 펌웨어는 2바이트만
     * 보내므로 그땐 UNKNOWN으로 두고 예전 표시 방식(계속 켜짐)을 씀. */
    uint8_t output = (len >= 3) ? bytes[2] : KSN1_OUTPUT_UNKNOWN;
    apply_state(bytes[0] != 0, bytes[1], output);
    return len;
}

/* Declared as plain struct instances (not passed inline) so that the
 * brace-init-list produced by KSN1_CONN_STATUS_*_UUID never has to flow
 * through another macro's argument list - the C preprocessor only tracks
 * parentheses (not braces) when splitting macro arguments, so passing the
 * brace-init form directly into BT_GATT_PRIMARY_SERVICE/BT_GATT_CHARACTERISTIC
 * causes the commas inside the UUID byte array to be misread as extra
 * arguments. Taking the address of a named variable sidesteps that. */
static const struct bt_uuid_128 ksn1_conn_status_svc_uuid = KSN1_CONN_STATUS_SERVICE_UUID;
static const struct bt_uuid_128 ksn1_conn_status_char_uuid = KSN1_CONN_STATUS_CHAR_UUID;

BT_GATT_SERVICE_DEFINE(ksn1_conn_status_svc,
                        BT_GATT_PRIMARY_SERVICE(&ksn1_conn_status_svc_uuid.uuid),
                        BT_GATT_CHARACTERISTIC(&ksn1_conn_status_char_uuid.uuid,
                                                BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                                                BT_GATT_PERM_WRITE_ENCRYPT, NULL, on_write, NULL));

static int ksn1_conn_status_relay_peripheral_init(void) {
    k_work_init_delayable(&blink_work, blink_work_handler);
    k_work_init_delayable(&stale_work, stale_work_handler);
    k_work_reschedule(&stale_work, K_MSEC(KSN1_STALE_CHECK_MS));

    /* Assume "not connected" (blinking) until the central actually tells
     * us otherwise - matches reality on cold boot, before the split link
     * and the host link are both up. */
    host_connected = false;
    /* Fast diagnostic flicker until the first byte ever arrives from
     * central - blink_work_handler's `!ever_heard_from_central` branch
     * keeps rescheduling at this same rate until then. */
    set_led(true);
    k_work_reschedule(&blink_work, K_MSEC(KSN1_CONN_STATUS_SILENT_MS));

    return 0;
}

/* 연락 끊김 감시 - 파일 상단 "오래된 상태 표시 방지" 주석 참고.
 * 한 번이라도 상태를 받은 뒤에만 동작함 (받기 전엔 기존의 빠른 진단
 * 깜빡임이 이미 "아무것도 못 받음"을 보여주고 있음). */
static void stale_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    if (going_to_sleep) {
        return;
    }
    if (ever_heard_from_central && !split_lost &&
        (k_uptime_get() - last_write_ms) > KSN1_STALE_MS) {
        LOG_WRN("ksn1_conn_status: nothing from central for %dms -> split lost", KSN1_STALE_MS);
        split_lost = true;
        /* 호스트 연결도 모르는 상태로 취급 (연결됨으로 자리잡지 않게) */
        apply_state(false, current_profile, KSN1_OUTPUT_NONE);
    }
    k_work_reschedule(&stale_work, K_MSEC(KSN1_STALE_CHECK_MS));
}

/* 잠들기 직전 LED 끄기 - 파일 상단 "절전(deep sleep) 대응" 주석 참고.
 * ZMK는 ZMK_ACTIVITY_SLEEP 이벤트를 보낸 직후 같은 작업 안에서
 * sys_poweroff()를 호출하므로, 여기서 끄면 꺼진 상태로 잠듦. */
static int status_led_sleep_listener(const zmk_event_t *eh) {
    const struct zmk_activity_state_changed *ev = as_zmk_activity_state_changed(eh);
    if (ev == NULL || ev->state != ZMK_ACTIVITY_SLEEP) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    going_to_sleep = true;
    k_work_cancel_delayable(&blink_work);
    k_work_cancel_delayable(&stale_work);
    set_led(false);
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(ksn1_status_led_sleep, status_led_sleep_listener);
ZMK_SUBSCRIPTION(ksn1_status_led_sleep, zmk_activity_state_changed);

SYS_INIT(ksn1_conn_status_relay_peripheral_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

#endif /* !CONFIG_ZMK_SPLIT_ROLE_CENTRAL && status_led alias exists */
