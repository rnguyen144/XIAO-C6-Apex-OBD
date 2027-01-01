#pragma once
#include <Arduino.h>
#ifdef APEX_SIM
#define OBD_FW "obd-1.3.0-sim"
#else
#define OBD_FW "obd-1.3.0"
#endif
// the GPS board's network (XIAO-C6-Apex, src/config.h)
#define APEX_SSID    "Apex"
#define APEX_PASS    "apextimer1"
#define APEX_CHANNEL 11
#ifndef APEX_IP
#define APEX_IP      192, 168, 77, 1
#endif
#define APEX_PORT    4210          // UDP, both ways

#define PIN_CAN_TX D2              // to the transceiver's CTX / TXD
#define PIN_CAN_RX D10             // from its CRX / RXD
#define PIN_LED    LED_BUILTIN     // active low
