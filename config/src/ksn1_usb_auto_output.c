/*
 * USB 케이블을 PC에 꽂으면 출력을 자동으로 USB로 전환하는 모듈.
 *
 * 배경(2026-12 사용자 제보)
 * -------------------------
 * 블루투스로 PC에 연결된 상태에서 오른쪽(central)에 USB를 꽂으면 동작이
 * 이상해지고, FN+6(&out OUT_TOG)을 눌러도 눈에 보이는 변화가 없었음.
 *
 * 원인
 * ----
 * ZMK는 "어느 출력으로 보낼지"를 '선호 출력(preferred transport)' 하나로
 * 결정하고, 이 값을 플래시(settings)에 저장해 재부팅 후에도 유지함
 * (zmk/app/src/endpoints.c 의 get_selected_transport() 참고).
 *   - 선호 = USB : USB가 준비돼 있으면 USB, 아니면 BT로 대체
 *   - 선호 = BT  : BT가 연결돼 있으면 BT,  아니면 USB로 대체
 * 즉 예전에 한 번이라도 FN+6으로 BT를 선택해 두었다면, 그 뒤로는 USB를
 * 꽂아도 키 입력이 계속 BT로만 나감. 같은 PC에 BT와 USB가 동시에 붙어
 * 있으니 어느 쪽으로 나가든 타이핑 결과는 똑같아 보여서 FN+6을 눌러도
 * "아무 변화가 없는" 것처럼 보였던 것. 이 키보드는 오른쪽에 출력 상태를
 * 보여줄 LED가 없어 현재 출력이 무엇인지 확인할 방법도 없었음.
 * (ZMK Studio가 USB로 안 붙는 것도 같은 이유 - Studio는 현재 선택된
 *  출력 쪽으로만 응답함.)
 *
 * 동작
 * ----
 * USB 연결 상태가 "PC가 키보드로 인식 완료(ZMK_USB_CONN_HID)"로 바뀌는
 * 순간에만 선호 출력을 USB로 바꿔줌.
 *   - USB 꽂음  -> 자동으로 USB 출력 (BT 연결은 끊지 않고 대기만 함)
 *   - USB 뽑음  -> ZMK 기본 동작으로 자동으로 BT로 돌아감 (코드 추가 없음)
 *   - 꽂은 상태에서 FN+6 -> 지금처럼 수동으로 BT/USB 전환 가능.
 *     다음에 케이블을 다시 꽂거나 PC가 절전에서 깨어나 USB를 다시
 *     인식하면 그때 다시 USB로 돌아옴.
 *   - 충전기/보조배터리처럼 전원만 들어오는 경우(ZMK_USB_CONN_POWERED)는
 *     키보드로 인식된 게 아니므로 건드리지 않음 -> BT 그대로 사용.
 *
 * 선호 출력이 실제로 바뀔 때만 플래시에 저장됨(endpoints.c가 같은 값이면
 * 바로 리턴함). 케이블을 꽂을 때마다 최대 한 번이라 플래시 수명 영향은
 * 무시할 수준.
 *
 * central(오른쪽)에서만 빌드됨 - USB HID 장치로 인식되는 쪽이 central뿐이라
 * (CONFIG_ZMK_USB는 ZMK_SPLIT_ROLE_CENTRAL에 의존). 왼쪽/settings_reset
 * 빌드에서는 빈 번역 단위가 됨.
 */

#include <zephyr/kernel.h>

#if defined(CONFIG_ZMK_SPLIT_ROLE_CENTRAL) && defined(CONFIG_ZMK_USB)

#include <zephyr/logging/log.h>

#include <zmk/endpoints.h>
#include <zmk/event_manager.h>
#include <zmk/events/usb_conn_state_changed.h>
#include <zmk/usb.h>

LOG_MODULE_REGISTER(ksn1_usb_auto_output, CONFIG_ZMK_LOG_LEVEL);

/* 직전 USB 상태. "HID가 아니었다가 HID가 된 순간"만 잡기 위해 기억해 둠.
 * 같은 HID 상태 이벤트가 반복해서 와도 매번 USB로 되돌리면, 꽂은 채로
 * FN+6으로 BT를 고른 사용자의 선택을 덮어써 버리기 때문. */
static enum zmk_usb_conn_state last_state = ZMK_USB_CONN_NONE;

static int usb_auto_output_listener(const zmk_event_t *eh) {
    const struct zmk_usb_conn_state_changed *ev = as_zmk_usb_conn_state_changed(eh);
    if (ev == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    enum zmk_usb_conn_state prev = last_state;
    last_state = ev->conn_state;

    if (ev->conn_state == ZMK_USB_CONN_HID && prev != ZMK_USB_CONN_HID) {
        LOG_INF("USB HID 연결됨 -> 선호 출력을 USB로 전환");
        zmk_endpoint_set_preferred_transport(ZMK_TRANSPORT_USB);
    }

    /* 다른 리스너(endpoints.c 등)도 이 이벤트를 받아야 하므로 항상 통과시킴 */
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(ksn1_usb_auto_output, usb_auto_output_listener);
ZMK_SUBSCRIPTION(ksn1_usb_auto_output, zmk_usb_conn_state_changed);

#endif /* CONFIG_ZMK_SPLIT_ROLE_CENTRAL && CONFIG_ZMK_USB */
