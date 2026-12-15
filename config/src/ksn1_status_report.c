/*
 * 상태 보고 behavior (&status_report) - 디버깅용 (2026-12 추가).
 *
 * 메모장 같은 곳에 커서를 두고 이 키(기본: FN+I)를 누르면, 키보드가 지금
 * 상태를 한 줄로 직접 타이핑해 줌. 예:
 *
 *   ksn1 out=usb pref=usb usb=hid bt=2 profiles 1p 2c 3- 4- 5- split=ok
 *   bat=r87 l80 mac=off up=42m build=dec 14 2026 06.41.10
 *
 * 각 항목 뜻:
 *   out      지금 키 입력이 실제로 나가는 곳 (usb / bt / none)
 *   pref     FN+6으로 골라 둔 선호 출력 (usb / bt). out과 다르면 선호
 *            출력이 연결돼 있지 않아 다른 쪽으로 대신 나가는 중이라는 뜻
 *   usb      USB 상태: none=안 꽂힘, power=전원만(충전), hid=PC가 키보드로 인식
 *   bt       지금 선택된 블루투스 프로필 번호 (FN+1..5와 같은 1~5 번호)
 *   sec      지금 프로필의 BT 보안 레벨 (2026-12-15 추가). 1=링크만 붙고
 *            암호화 안 됨 -> 키 입력이 PC에 전달 안 됨, 2 이상=정상,
 *            -=연결 없음
 *   profiles 프로필별 상태: c=연결됨, p=페어링은 돼 있지만 지금 연결 안 됨,
 *            -=비어 있음(페어링 안 됨)
 *   split    왼쪽 하프와의 연결: ok / lost
 *   bat      배터리 %: r=오른쪽, l=왼쪽 (l?=아직 못 받아옴)
 *   mac      Mac 레이어(FN+tog 1) 켜짐 여부
 *   up       오른쪽 하프가 켜진 뒤(또는 절전에서 깨어난 뒤) 지난 시간(분)
 *   boot     오른쪽 하프가 마지막으로 왜 시작됐는지 (2026-12-15 추가):
 *            wake=절전에서 깨어남, power=전원 켬, pin=리셋 버튼,
 *            soft=소프트웨어 재시작(펌웨어 업데이트 등), wdt=멈춤 감지 후
 *            강제 재시작, lockup=펌웨어 오류로 멈춰서 재시작. 여러 개면 '.'로
 *            이어 붙임. wdt/lockup이 보이면 펌웨어 버그로 재시작한 것.
 *   build    이 펌웨어가 빌드된 시각 (UTC) - 어떤 펌웨어가 올라가 있는지 확인용
 *
 * 왜 소문자/숫자/몇몇 기호만 쓰나: Shift가 필요한 글자(대문자, ':' 등)를
 * 빼면 Shift를 누르고 떼는 동작이 필요 없어 더 단순하고 확실하게 입력됨.
 *
 * 주의:
 *   - 한글 입력 상태에서 누르면 영문 글자가 한글로 바뀌어 찍힘. 반드시
 *     영문 상태에서 누를 것.
 *   - 글자는 지금 선택된 출력(out)으로 나감. USB와 BT가 서로 다른 기기에
 *     연결돼 있다면 지금 출력이 향하는 기기에 찍힘.
 *   - 한 줄 입력에 3~4초 걸림. 그동안 다른 키를 누르면 섞일 수 있음.
 *
 * 구현: 상태를 문자열로 만든 뒤 글자마다 &kp 누르기/떼기를 ZMK 공식 비동기
 * 큐(zmk_behavior_queue_add)에 넣음 - ksn1_word_flip.c와 같은 방식.
 * 누르기+떼기로 글자당 큐 칸 2개를 쓰므로 ksn_1_right.conf에서
 * CONFIG_ZMK_BEHAVIORS_QUEUE_SIZE를 기본 64에서 늘려 둠.
 *
 * central(오른쪽)에서만 빌드됨 - 출력/BT/USB 상태는 central만 알고 있음.
 */

#define DT_DRV_COMPAT ksn_behavior_status_report

#include <stdio.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/bluetooth/conn.h>

#include <drivers/behavior.h>
#include <dt-bindings/zmk/keys.h>

#include <zmk/behavior.h>
#include <zmk/behavior_queue.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if defined(CONFIG_ZMK_SPLIT_ROLE_CENTRAL) && DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

#include <zmk/endpoints.h>
#include <zmk/ble.h>
#include <zmk/keymap.h>
#include <zmk/battery.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/init.h>
#if IS_ENABLED(CONFIG_ZMK_USB)
#include <zmk/usb.h>
#endif
#if IS_ENABLED(CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING)
#include <zmk/split/central.h>
#endif

/* 한 글자 누르는 시간 / 다음 글자까지 기다리는 시간. BLE 리포트 큐
 * (기본 20칸)가 넘치지 않을 정도로 여유를 둠. */
#define STATUS_TAP_MS 15
#define STATUS_WAIT_MS 15
/* 문자열 최대 길이. 글자당 큐 2칸 + 마지막 Enter 2칸이 들어가야 하므로
 * CONFIG_ZMK_BEHAVIORS_QUEUE_SIZE(ksn_1_right.conf)를 이 값*2보다 크게
 * 유지할 것. */
#define STATUS_MAX_LEN 220

/* Mac 레이어 번호 - ksn_1.keymap의 mac_layer (레이어 순서 주석 참고) */
#define STATUS_MAC_LAYER 1

/* 부팅 시 한 번 읽어 둔 재시작 이유 (hwinfo). 읽은 뒤 바로 지워야 다음
 * 재시작 때 이번 이유가 섞이지 않음 (nRF의 RESETREAS 레지스터는 지우기
 * 전까지 이유가 누적됨). */
static uint32_t boot_cause;

static int status_report_read_boot_cause(void) {
    if (hwinfo_get_reset_cause(&boot_cause) != 0) {
        boot_cause = 0;
    }
    hwinfo_clear_reset_cause();
    return 0;
}

SYS_INIT(status_report_read_boot_cause, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

static void queue_tap(struct zmk_behavior_binding_event *event, uint32_t keycode) {
    struct zmk_behavior_binding binding = {
        /* devicetree 라벨 "kp"가 아니라 노드 이름 "key_press"로 찾아야 함
         * (ksn1_word_flip.c의 같은 주석 참고) */
        .behavior_dev = "key_press",
        .param1 = keycode,
        .param2 = 0,
    };
    zmk_behavior_queue_add(event, binding, true, STATUS_TAP_MS);
    zmk_behavior_queue_add(event, binding, false, STATUS_WAIT_MS);
}

/* 글자 하나를 키코드로 변환. Shift 없이 칠 수 있는 글자만 지원하고,
 * 그 외 글자는 0을 돌려줘서 건너뜀. */
static uint32_t char_to_keycode(char c) {
    if (c >= 'a' && c <= 'z') {
        return A + (uint32_t)(c - 'a'); /* A..Z는 HID usage가 연속 */
    }
    if (c >= '1' && c <= '9') {
        return N1 + (uint32_t)(c - '1'); /* 1..9 연속, 0은 9 다음 */
    }
    switch (c) {
    case '0':
        return N0;
    case ' ':
        return SPACE;
    case '=':
        return EQUAL;
    case '-':
        return MINUS;
    case '.':
        return DOT;
    case ',':
        return COMMA;
    case '/':
        return FSLH;
    default:
        return 0;
    }
}

static const char *transport_str(enum zmk_transport t) {
    switch (t) {
    case ZMK_TRANSPORT_USB:
        return "usb";
    case ZMK_TRANSPORT_BLE:
        return "bt";
    default:
        return "none";
    }
}

static const char *usb_str(void) {
#if IS_ENABLED(CONFIG_ZMK_USB)
    switch (zmk_usb_get_conn_state()) {
    case ZMK_USB_CONN_HID:
        return "hid";
    case ZMK_USB_CONN_POWERED:
        return "power";
    default:
        return "none";
    }
#else
    return "off";
#endif
}

/* 왼쪽 하프와의 연결 찾기: 오른쪽은 왼쪽에 대해 BLE "central" 역할이고,
 * PC에 대해서는 "peripheral" 역할이라 역할로 구분 가능
 * (ksn1_conn_status_relay_central.c의 conn_is_peripheral_link와 같은 방법) */
static void count_split_cb(struct bt_conn *conn, void *data) {
    struct bt_conn_info info;
    if (bt_conn_get_info(conn, &info) == 0 && info.role == BT_CONN_ROLE_CENTRAL) {
        (*(int *)data)++;
    }
}

/* 빌드 시각: __DATE__ = "Dec 14 2026", __TIME__ = "06:41:10".
 * Shift 없이 치려고 소문자로, ':'는 '.'로 바꿈. */
static void build_str(char *out, size_t len) {
    snprintf(out, len, "%s %s", __DATE__, __TIME__);
    for (char *p = out; *p; p++) {
        if (*p >= 'A' && *p <= 'Z') {
            *p = (char)(*p - 'A' + 'a');
        } else if (*p == ':') {
            *p = '.';
        }
    }
}

static size_t build_report(char *buf, size_t len) {
    size_t n = 0;
#define APPEND(...)                                                                                \
    do {                                                                                           \
        if (n < len) {                                                                             \
            int w = snprintf(buf + n, len - n, __VA_ARGS__);                                       \
            if (w > 0) {                                                                           \
                n += (size_t)w;                                                                    \
            }                                                                                      \
        }                                                                                          \
    } while (0)

    APPEND("ksn1 out=%s pref=%s usb=%s", transport_str(zmk_endpoint_get_selected().transport),
           transport_str(zmk_endpoint_get_preferred_transport()), usb_str());

    /* 사용자에게 익숙한 FN+1..5 번호에 맞춰 1부터 표시 */
    APPEND(" bt=%d", zmk_ble_active_profile_index() + 1);

    /* 지금 프로필의 보안 레벨 - 위 sec 설명 참고. zmk_ble_active_profile_conn()은
     * 참조를 늘려서 돌려주므로 다 쓰면 unref 필수. */
    struct bt_conn *active = zmk_ble_active_profile_conn();
    if (active != NULL) {
        APPEND(" sec=%d", (int)bt_conn_get_security(active));
        bt_conn_unref(active);
    } else {
        APPEND(" sec=-");
    }

    APPEND(" profiles");
    for (uint8_t i = 0; i < ZMK_BLE_PROFILE_COUNT; i++) {
        char state = zmk_ble_profile_is_connected(i) ? 'c' : (zmk_ble_profile_is_open(i) ? '-' : 'p');
        APPEND(" %d%c", i + 1, state);
    }

    int split_links = 0;
    bt_conn_foreach(BT_CONN_TYPE_LE, count_split_cb, &split_links);
    APPEND(" split=%s", split_links > 0 ? "ok" : "lost");

    APPEND(" bat=r%d", zmk_battery_state_of_charge());
#if IS_ENABLED(CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING)
    uint8_t left_level = 0;
    if (zmk_split_central_get_peripheral_battery_level(0, &left_level) == 0) {
        APPEND(" l%d", left_level);
    } else {
        APPEND(" l?");
    }
#endif

    APPEND(" mac=%s", zmk_keymap_layer_active(STATUS_MAC_LAYER) ? "on" : "off");
    /* %lld는 Zephyr 최소 printf 설정에서 지원이 안 될 수 있어 int로 변환 */
    APPEND(" up=%dm", (int)(k_uptime_get() / 60000));

    /* 재시작 이유 - 위 boot 설명 참고 */
    static const struct {
        uint32_t bit;
        const char *name;
    } causes[] = {
        {RESET_LOW_POWER_WAKE, "wake"}, {RESET_POR, "power"},       {RESET_PIN, "pin"},
        {RESET_SOFTWARE, "soft"},       {RESET_WATCHDOG, "wdt"},    {RESET_CPU_LOCKUP, "lockup"},
        {RESET_BROWNOUT, "brownout"},   {RESET_DEBUG, "debug"},
    };
    APPEND(" boot=");
    bool any = false;
    for (size_t i = 0; i < ARRAY_SIZE(causes); i++) {
        if (boot_cause & causes[i].bit) {
            APPEND("%s%s", any ? "." : "", causes[i].name);
            any = true;
        }
    }
    if (!any) {
        APPEND("power"); /* 이유 비트가 없으면 보통 최초 전원 투입 */
    }

    char build[24];
    build_str(build, sizeof(build));
    APPEND(" build=%s", build);
#undef APPEND

    return MIN(n, len - 1);
}

static int on_status_report_pressed(struct zmk_behavior_binding *binding,
                                    struct zmk_behavior_binding_event event) {
    char buf[STATUS_MAX_LEN + 1];
    size_t n = build_report(buf, sizeof(buf));
    LOG_INF("status_report: %s", buf);

    for (size_t i = 0; i < n; i++) {
        uint32_t keycode = char_to_keycode(buf[i]);
        if (keycode) {
            queue_tap(&event, keycode);
        }
    }
    queue_tap(&event, RET); /* 줄바꿈 - 여러 번 눌러 비교하기 쉽게 */

    return ZMK_BEHAVIOR_OPAQUE;
}

static int on_status_report_released(struct zmk_behavior_binding *binding,
                                     struct zmk_behavior_binding_event event) {
    return ZMK_BEHAVIOR_OPAQUE;
}

static const struct behavior_driver_api status_report_driver_api = {
    .binding_pressed = on_status_report_pressed,
    .binding_released = on_status_report_released,
};

static int status_report_init(const struct device *dev) { return 0; }

BEHAVIOR_DT_INST_DEFINE(0, status_report_init, NULL, NULL, NULL, POST_KERNEL,
                        CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &status_report_driver_api);

#endif /* CONFIG_ZMK_SPLIT_ROLE_CENTRAL && DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT) */
