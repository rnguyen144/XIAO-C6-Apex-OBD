// link.h - text lines to and from the Apex GPS board (Wi-Fi, UDP) and the USB port.
#pragma once
#include <Arduino.h>
namespace Link {
void begin();
void poll(void (*onLine)(char* text));       // call often: joins the network again, hands over what came in
void send(const char* text, size_t n);       // one or more whole lines
bool up();                                   // someone is listening: the GPS board's network, or USB
bool wifi();
}
