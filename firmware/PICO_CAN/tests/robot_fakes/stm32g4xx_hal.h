/* Motor RX timestamps use the shared TIM2 counter. */
#include "../fakes/stm32g4xx_hal.h"
#define FDCAN_NO_TX_EVENTS 0U
typedef struct { uint32_t CNT; } FakeTimer;
extern FakeTimer fake_timer;
#define TIM2 (&fake_timer)
