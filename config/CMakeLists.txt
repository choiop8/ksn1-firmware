# KSN1 config module. See config/src/ksn1_peripheral_indicators.c for why this
# exists: ZMK's core zmk,indicator-leds driver can't drive an LED that is
# physically wired to a split peripheral (the left half here), because it
# links against central-only endpoint/HID-indicator symbols.
target_sources(app PRIVATE src/ksn1_peripheral_indicators.c)

# status_led central<->PC connection relay: one file per side, each is a
# no-op (empty translation unit) on the side it doesn't apply to - see the
# big comment block at the top of ksn1_conn_status_relay_peripheral.c for
# why this exists.
target_sources(app PRIVATE src/ksn1_conn_status_relay_peripheral.c)
target_sources(app PRIVATE src/ksn1_conn_status_relay_central.c)

# 한/영 오타 자동 되돌리기 트리거 behavior (&word_flip) - config/src/ksn1_word_flip.c
# 참고. DT_HAS_COMPAT_STATUS_OKAY로 자체 게이팅되므로 devicetree에 노드가
# 없는 빌드(예: settings_reset)에서는 그냥 빈 번역 단위가 됨.
target_sources(app PRIVATE src/ksn1_word_flip.c)

# USB를 PC에 꽂으면 출력(BT/USB)을 자동으로 USB로 전환 - config/src/ksn1_usb_auto_output.c
# 참고. central(오른쪽)에서만 동작하고 다른 빌드에서는 빈 번역 단위가 됨.
target_sources(app PRIVATE src/ksn1_usb_auto_output.c)

# 디버깅용 상태 보고 behavior (&status_report, FN+I) - config/src/ksn1_status_report.c
# 참고. central(오른쪽)에서만 동작하고 다른 빌드에서는 빈 번역 단위가 됨.
target_sources(app PRIVATE src/ksn1_status_report.c)
