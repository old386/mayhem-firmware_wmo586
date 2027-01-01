// SPDX-License-Identifier: GPL-2.0-or-later
#include "standalone_application.hpp"

extern "C" {
__attribute__((section(".standalone_application_information"), used))
standalone_application_information_t _standalone_application_information = {
    /*.header_version = */ CURRENT_STANDALONE_APPLICATION_API_VERSION,

    /*.app_name = */ "Digital Scan",
    /*.bitmap_data = */ {
        0x00, 0x00, 0x7F, 0xFE, 0x40, 0x02, 0x48, 0x12,
        0x48, 0x12, 0x4A, 0x52, 0x4A, 0x52, 0x5A, 0x5A,
        0x5A, 0x5A, 0x4A, 0x52, 0x48, 0x12, 0x40, 0x02,
        0x55, 0xAA, 0x7F, 0xFE, 0x00, 0x00, 0x00, 0x00,
    },
    /*.icon_color = 16 bit: 5R 6G 5B*/ 0x07FF,  // Ciano
    /*.menu_location = */ app_location_t::RX,

    /*.initialize = */ initialize,
    /*.on_event = */ on_event,
    /*.shutdown = */ shutdown,
    /*.PaintViewMirror = */ PaintViewMirror,
    /*.OnTouchEvent = */ OnTouchEvent,
    /*.OnFocus = */ OnFocus,
    /*.OnKeyEvent = */ OnKeyEvent,
    /*.OnEncoder = */ OnEncoder,
    /*.OnKeyboad = */ OnKeyboad,
};
}
