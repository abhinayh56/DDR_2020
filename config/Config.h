#ifndef CONFIG_ROBOT_PARAM_H
#define CONFIG_ROBOT_PARAM_H

#include <Arduino.h>

/* 1. select the DDR type */
#define DDR_2020_TYPE_1
// #define DDR_2020_TYPE_2

/* 2. select the dev / deploy */
// #define DDR_DEVELOP
#define DDR_DEPLOY

#if defined(DDR_2020_TYPE_1)
    #define DDR_ID 0x01
    #include "config_time_1.h"
    #include "config_elec_connections_1.h"
    #include "config_robot_specs_1.h"
    #include "config_controller_param_1.h"
#elif defined(DDR_2020_TYPE_2)
    #define DDR_ID 0x02
    #include "config_time_2.h"
    #include "config_elec_connections_2.h"
    #include "config_robot_specs_2.h"
    #include "config_controller_param_2.h"
#endif

#if defined(DDR_DEVELOP)
    #define SERIAL_UART_I Serial
#elif defined(DDR_DEPLOY)
    #define SERIAL_UART_I Serial2
#endif

#endif // CONFIG_ROBOT_PARAM_H