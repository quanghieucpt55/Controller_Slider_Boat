#include <stdio.h>
#include <stdlib.h>
#include "stm32f4xx_hal.h"
#include "main.h"
#include "Can_Slider.h"

void control_trace_run(int scenario, FILE *out);

int main(int argc, char **argv)
{
    const int sc = (argc > 1) ? atoi(argv[1]) : 0;
    Can_Slider_Init(&hcan1);
    control_trace_run(sc, stdout);
    return 0;
}
