#ifndef CODE_DISPLAY_S_CORE_H_
#define CODE_DISPLAY_S_CORE_H_

#include "zf_common_typedef.h"

#define DISP_IMG_X               (0)
#define DISP_IMG_Y               (0)
#define DISP_TEXT_Y_START        (180)
#define DISP_TEXT_LINE_H         (20)

#define DISP_CROSSHAIR_LEN       (8)
#define DISP_HEADING_DRAW_LEN    (16)
#define DISP_CROSSHAIR_COLOR     (RGB565_RED)

void display_S_core_init(void);
void display_S_core_update(void);

#endif
