#include "zf_common_headfile.h"
#include "camera_track_S_core.h"
#include "display_S_core.h"

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);
    debug_info_init();

    cam_detect_init();
    display_S_core_init();

    while(true)
    {
        cam_detect_step();
        //display_S_core_update();
    }
}
