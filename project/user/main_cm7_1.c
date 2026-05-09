#include "zf_common_headfile.h"
#include "camera_track_S_core.h"
#include "display_S_core.h"
#define LED1                    (P19_0)


int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);
    debug_info_init();

    cam_detect_init();
    display_S_core_init();

    
    gpio_init(LED1, GPO, GPIO_LOW, GPO_PUSH_PULL);  // 输出模式
 //   gpio_init(LED2, GPO, GPIO_LOW, GPO_PUSH_PULL);

    while(true)
    {
        gpio_set_level(LED1, 1);
        cam_detect_step();
        //display_S_core_update();
    }
}
