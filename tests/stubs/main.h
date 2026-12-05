#ifndef HOST_MAIN_H
#define HOST_MAIN_H
#include <stdint.h>
typedef struct { uint32_t IDR; } HostGpio;
extern HostGpio g_host_gpio_b;
#define GPIOB (&g_host_gpio_b)
uint32_t HAL_GetTick(void);
#endif
