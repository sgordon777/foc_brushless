#include <Arduino.h>
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_gpio.h"
#include "stm32g4xx_ll_tim.h"


void init_tim3_encoder();

int16_t read_tim3_encoder();