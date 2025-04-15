#include <Arduino.h>
#if !defined(ARDUINO_ESP32C3_DEV)  // This is due to a bug in RISC-V compiler, which requires unused function sections :-(.
#define DISABLE_CODE_FOR_RECEIVER  // Disables static receiver code like receive timer ISR handler and static IRReceiver and irparams data. Saves 450 bytes program memory and 269 bytes RAM if receiving functions are not required.
#endif

#include <ClosedCube_HDC1080.h>
#include <DHTesp.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <SPI.h>

#include "PinDefinitionsAndMore.h"  // Define macros for input and output pin etc.
#include <IRremote.hpp>

#define SEND_PWM_BY_TIMER

#define HUMIDIFIER_OFF_PIN 4
#define dip_switch_d 12
#define dip_switch_c 11
#define dip_switch_b 10
#define dip_switch_a 9
#define HEATER_MODE 8
#define ac_disabled_pin 7
#define humidifier_indication 14


IRsend irsend;
ClosedCube_HDC1080 hdc1080;
DHTesp dht;
LiquidCrystal_I2C lcd(0x27, 16, 4);

const int KEY_UP_TIME = 250;
const int KEY_DOWN_TIME = 50;
const int TEMP_UP_STEPS = 16;
const int temp_down_steps = 4;
const float HC_MAX_HIDEX = 27.2;
const float HC_MIN_HIDEX = 26.8;
const float ABOVE_ZERO_LEVEL_HUMD = 33;
const float ZERO_LEVEL_HUMD = 30;
const float MIN_HUMD = 65;
const float MAX_HUMD = 69;
const int MAX_BOUNCE_COUNT = 6;
const int BUTTON_BOUNCE_COUNT = 1;
const long REPEAT_ACTION_INTERVAL = 600000;
bool HEATER_MODE_SELECTOR;
unsigned long repeatActionOldTime = 0;
int bounce_count = 0;


const PROGMEM uint16_t heat_16_a[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t heat_16_b[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 41, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t heat_17_a[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t heat_17_b[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t heat_22_a[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t heat_22_b[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t heat_off_a[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t heat_off_b[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 41, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t cool_25_a[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t cool_25_b[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t cool_27_a[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t cool_27_b[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t cool_30_a[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t cool_30_b[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t cool_off_a[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41 };
const PROGMEM uint16_t cool_off_b[] = { 0, 109, 114, 0, 117, 60, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 12, 19, 41, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 12, 19, 41, 19, 12, 19, 41, 19, 41, 19, 41, 19, 41, 19, 41, 19, 41, 19, 41, 19, 41 };


uint16_t pronto_buffer[232];

void sendProntoFromProgmem(uint16_t button_code[]) {
  for (int k = 0; k < 232; k++) {
    pronto_buffer[k] = pgm_read_dword(&button_code[k]);
  }

  irsend.sendPronto(pronto_buffer, 232, 0);
  delay(67);
}

float Dip_Switch_Offset() {
  int a_button = !digitalRead(dip_switch_a);  // 0.5
  int b_button = !digitalRead(dip_switch_b);  // 1.0
  int c_button = !digitalRead(dip_switch_c);  // 2.0
  int minus_button = !digitalRead(dip_switch_d);
  float result = (a_button * 0.5 + b_button * 1 + c_button * 2);
  if (minus_button) {
    result = result * -1;
  }
  return result;

  return result;
}

enum AcStates {
  AC_OFF,              // AC is off
  BOUNCING_FOR_AC_ON,  // Temperature getting High
  AC_ON,
  BOUNCING_FOR_AC_OFF,  // Temperature Getting Low
  BOUNCING_FOR_AC_DISABLE,
  AC_DISABLED,
  BOUNCING_FOR_AC_ENABLE,
  COOL_TEMPERATURE_SENSOR_FAULT,
  HEAT_MODE
};

enum HeaterStates {
  HEATING_DISABLE,              // AC is off
  BOUNCING_FOR_HEATING_ENABLE,  // Temperature getting High
  HEATING_ENABLE,
  BOUNCING_FOR_HEATING_DISABLE,  // Temperature Getting Low
  BOUNCING_FOR_HEATER_OFF,
  HEATER_OFF,
  BOUNCING_FOR_HEATER_ON,
  HEATER_TEMPERATURE_SENSOR_FAULT,
  COOL_MODE
};
enum HumidifierStates {
  HUMIDIFIER_OFF,
  HUMIDIFIER_ON_BOUNCE,
  HUMIDIFIER_ON,
  HUMIDIFIER_OFF_BOUNCE

};

unsigned char heater_state = HEATING_DISABLE;
unsigned char ac_state = AC_OFF;
unsigned char humidifier_state = HUMIDIFIER_OFF;
String ac_state_lcd() {
  String result = "";
  switch (ac_state) {
    case AC_OFF:
      result = "AC_OFF";
      break;
    case BOUNCING_FOR_AC_ON:
      result = "BOUNCE_FOR_AC_ON";
      break;
    case AC_ON:
      result = "AC_ON";
      break;
    case BOUNCING_FOR_AC_OFF:
      result = "BOUNC_FOR_AC_OFF";
      break;
    case BOUNCING_FOR_AC_DISABLE:
      result = "BOUNC_FOR_DISABL";
      break;
    case AC_DISABLED:
      result = "AC_DISABLED";
      break;
    case BOUNCING_FOR_AC_ENABLE:
      result = "BOUN_FO_AC_ENABL";
      break;
    case COOL_TEMPERATURE_SENSOR_FAULT:
      result = "!SENSOR_FAULT!";
      break;
  }
  return result;
}
String heater_state_lcd() {
  String result = "";
  switch (heater_state) {
    case HEATING_DISABLE:
      result = "HEATER_OFF";
      break;
    case BOUNCING_FOR_HEATING_ENABLE:
      result = "BONC_FOR_HEAT_ON";
      break;
    case HEATING_ENABLE:
      result = "HEATER_ON";
      break;
    case BOUNCING_FOR_AC_OFF:
      result = "BONC_FOR_HEAT_OF";
      break;
    case BOUNCING_FOR_HEATER_OFF:
      result = "BOUNC_FOR_DISABL";
      break;
    case HEATER_OFF:
      result = "HEATER_DISABLED";
      break;
    case BOUNCING_FOR_HEATER_ON:
      result = "BOUN_FOR_ENABLE";
      break;
    case HEATER_TEMPERATURE_SENSOR_FAULT:
      result = "!SENSOR_FAULT!";
      break;
  }
  return result;
}



void ac_on_sensor_fault() {

  sendProntoFromProgmem((uint16_t*)(cool_27_a));
  sendProntoFromProgmem((uint16_t*)(cool_27_b));
}
void heater_on_sensor_fault() {

  sendProntoFromProgmem((uint16_t*)(heat_17_a));
  sendProntoFromProgmem((uint16_t*)(heat_17_b));
  // sendProntoFromProgmem((uint16_t*)(heat_17));

  //Serial.println("HEATER mode sensor fault");
}

void heating_enable() {
  sendProntoFromProgmem((uint16_t*)(heat_22_a));
  sendProntoFromProgmem((uint16_t*)(heat_22_b));
  // sendProntoFromProgmem((uint16_t*)(heat_16));

  //Serial.println("HEATER_DISABLE buffer");
}
void heating_disable() {
  sendProntoFromProgmem((uint16_t*)(heat_16_a));
  sendProntoFromProgmem((uint16_t*)(heat_16_b));
  // sendProntoFromProgmem((uint16_t*)(heat_22));

  //Serial.println("HEATER_DISABLE buffer");
}
void ac_cooling_enable() {

  sendProntoFromProgmem((uint16_t*)(cool_25_a));
  sendProntoFromProgmem((uint16_t*)(cool_25_b));


  //Serial.println("COOLING_ENABLE buffer");
}
void ac_cooling_disable() {

  sendProntoFromProgmem((uint16_t*)(cool_30_a));
  sendProntoFromProgmem((uint16_t*)(cool_30_b));
}
void ac_power_toggle() {

  sendProntoFromProgmem((uint16_t*)(cool_off_a));
  sendProntoFromProgmem((uint16_t*)(cool_off_b));
}

float Heater_Dip_Switch_Offset() {
  int a_button = !digitalRead(dip_switch_a);  // 0.5
  int b_button = !digitalRead(dip_switch_b);  // 1.0
  int c_button = !digitalRead(dip_switch_c);  // 2.0
  int minus_button = !digitalRead(dip_switch_d);
  float result = (a_button * 0.5 + b_button * 1 + c_button * 2);
  if (minus_button) {
    result = result * -1;
  }
  return result;
}

void humidifier_on() {
  digitalWrite(HUMIDIFIER_OFF_PIN, HIGH);
}

void humidifier_off() {
  digitalWrite(HUMIDIFIER_OFF_PIN, LOW);
}

String repeat_action_remaining_time_string_get() {
  int repeatActionRemainingTimeInSeconds = (REPEAT_ACTION_INTERVAL - (millis() - repeatActionOldTime)) / 1000;
  int minutes = repeatActionRemainingTimeInSeconds / 60;
  int seconds = repeatActionRemainingTimeInSeconds % 60;

  return String(minutes) + ":" + String(seconds < 10 ? "0" : "") + String(seconds);
}
void setup() {


  Serial.begin(115200);
  while (!Serial)
    ;  // Wait for Serial to become available. Is optimized away for some cores.


  Serial.println(F("START " __FILE__ " from " __DATE__ "\r\nUsing library version " VERSION_IRREMOTE));

  IrSender.begin();


  hdc1080.begin(0x40);

  delay(300);

  pinMode(dip_switch_d, INPUT_PULLUP);
  pinMode(dip_switch_c, INPUT_PULLUP);
  pinMode(dip_switch_b, INPUT_PULLUP);
  pinMode(dip_switch_a, INPUT_PULLUP);
  pinMode(HEATER_MODE, INPUT_PULLUP);
  pinMode(ac_disabled_pin, INPUT_PULLUP);
  pinMode(HUMIDIFIER_OFF_PIN, OUTPUT);

  delay(100);

  lcd.init();
  lcd.print("     WELCOME    ");
  // Serial.println("     WELCOME    ");
  // Serial.println(!digitalRead(ac_disabled_pin));
  HEATER_MODE_SELECTOR = digitalRead(HEATER_MODE);
  lcd.setCursor(0, 1);
  if (digitalRead(ac_disabled_pin)) {
    lcd.print("indoor is off");
    // Serial.println("     bisable    ");
    ac_state = AC_DISABLED;
    heater_state = HEATER_OFF;
  } else {
    lcd.print("indoor is on");
    // Serial.println("enable");
  }
  lcd.setCursor(0, 2);

  if (HEATER_MODE_SELECTOR) {
    lcd.print("ac = Heater");
    heating_disable();
    // Serial.println("Heater");
  } else {
    lcd.print("ac = Cooler");

    Serial.println("ac_cooling_disable");

    ac_cooling_disable();
    Serial.println("Cooler");
  }

  delay(100);
  lcd.clear();
  humidifier_off();
}

void heater_processing(float min_temp, float max_temp, float room_temp, bool reading_error, bool ac_on_button_on_box)

{
  static String lcd_message = "";
  static int lcd_location = 0;

  lcd_location = 0;
  lcd.setCursor(lcd_location, 0);

  if (reading_error) {
    if (heater_state != HEATER_OFF) {
      ac_state = HEATER_TEMPERATURE_SENSOR_FAULT;
    }
  }
  switch (heater_state) {
    case HEATING_DISABLE:
      //Serial.println("HEATING_DISABLE");
      if (!ac_on_button_on_box) {
        lcd_location = 0;

        lcd_message = "ON           OFF";
        heater_state = BOUNCING_FOR_HEATER_OFF;
      } else {
        if (room_temp < min_temp) {
          lcd_location = 0;

          lcd_message = "Dis           En";
          heater_state = BOUNCING_FOR_HEATING_ENABLE;
          bounce_count = 0;
        } else {
          lcd_message = ("Heating OFF " + repeat_action_remaining_time_string_get());
          if (millis() - repeatActionOldTime >= REPEAT_ACTION_INTERVAL) {
            heating_disable();
            repeatActionOldTime = millis();
          }
        }
      }
      break;
    case BOUNCING_FOR_HEATING_ENABLE:
      //Serial.println("BOUNCING_FOR_HEATING_ENABLE");

      if (!ac_on_button_on_box) {
        lcd_location = 0;

        lcd_message = "ON           OFF";
        heater_state = BOUNCING_FOR_HEATER_OFF;
      } else {
        if (room_temp < min_temp) {
          bounce_count++;

          lcd_location = 3 + bounce_count;
          lcd_message = ">";

          if (bounce_count > MAX_BOUNCE_COUNT) {
            lcd_location = 0;

            lcd_message = "                ";
            heater_state = HEATING_ENABLE;
            heating_enable();
            //Serial.println("heating_enable");
            repeatActionOldTime = millis();
          }
        } else {
          //Serial.println("False alarm");
          bounce_count = 0;
          heater_state = HEATING_DISABLE;
        }
      }
      break;
    case HEATING_ENABLE:
      //Serial.println("HEATING_ENABLE");
      if (!ac_on_button_on_box) {
        lcd_location = 0;

        lcd_message = "ON           OFF";
        heater_state = BOUNCING_FOR_HEATER_OFF;
      } else {

        if (room_temp > max_temp) {
          lcd_location = 0;

          lcd_message = "En           Dis";
          heater_state = BOUNCING_FOR_HEATING_DISABLE;
          bounce_count = 0;
        } else {

          lcd_message = ("Heating  ON " + repeat_action_remaining_time_string_get());
          if (millis() - repeatActionOldTime >= REPEAT_ACTION_INTERVAL) {
            heating_enable();
            repeatActionOldTime = millis();
          }
        }
      }
      break;
    case BOUNCING_FOR_HEATING_DISABLE:
      //Serial.println("BOUNCING_FOR_HEATING_DISABLE");

      if (!ac_on_button_on_box) {
        lcd_location = 0;

        lcd_message = "ON           OFF";
        heater_state = BOUNCING_FOR_HEATER_OFF;
      } else {

        if (room_temp > max_temp) {
          bounce_count++;
          lcd_location = 3 + bounce_count;
          lcd_message = ">";
          if (bounce_count > MAX_BOUNCE_COUNT) {
            lcd_location = 0;

            lcd_message = "                ";
            heater_state = HEATING_DISABLE;

            repeatActionOldTime = millis();
            // turn off AC, turn OFF LED
            heating_disable();
            //Serial.println("heating_disable");
          }
        } else {
          //Serial.println("False alarm");
          bounce_count = 0;
          heater_state = HEATING_ENABLE;
        }
      }
      break;

      ///////////////////////////////

    case BOUNCING_FOR_HEATER_OFF:
      //Serial.println("BOUNCING_FOR_HEATER_OFF");
      bounce_count++;

      if (!ac_on_button_on_box) {
        lcd_location = 3 + bounce_count;
        lcd_message = ">";

        if (bounce_count > BUTTON_BOUNCE_COUNT) {
          lcd_location = 0;
          lcd_message = "       OFF      ";
          heating_disable();
          ac_power_toggle();
          bounce_count = 0;
          heater_state = HEATER_OFF;
          //Serial.println("HEATER_OFF");
        }
      } else {
        //Serial.println("False alarm");
        bounce_count = 0;
        heater_state = HEATING_DISABLE;
      }
      break;

    case HEATER_OFF:
      lcd_location = 0;

      lcd_message = "       OFF      ";

      //Serial.println("HEATER_OFF");

      if (ac_on_button_on_box) {
        lcd_location = 0;
        lcd_message = "OFF           ON";
        heater_state = BOUNCING_FOR_HEATER_ON;
        bounce_count = 0;
      }
      break;
      //////////////////////////

    case BOUNCING_FOR_HEATER_ON:
      //Serial.println("BOUNCING_FOR_HEATER_ON");
      bounce_count++;
      if (ac_on_button_on_box) {
        lcd_location = 3 + bounce_count;
        lcd_message = ">";
        if (bounce_count > BUTTON_BOUNCE_COUNT) {
          lcd_location = 0;
          lcd_message = "       ON       ";
          ac_power_toggle();
          //Serial.println("AC_DISABLED BUTTON RELEASED");
          heater_state = HEATING_DISABLE;
        }
      } else {
        //Serial.println("False alarm");
        bounce_count = 0;
        heater_state = HEATER_OFF;
      }
      break;

    case HEATER_TEMPERATURE_SENSOR_FAULT:
      //Serial.println("HEATER_TEMPERATURE_SENSOR_FAULT");
      heater_on_sensor_fault();
      if (!reading_error) {
        lcd_message = "  SENSOR_FAULT  ";
        heater_state = HEATING_DISABLE;
      }
      break;
    case COOL_MODE:

      break;
  }
  if (lcd_message != "") {
    // lcd.setCursor(lcd_location, 0);
    // lcd.print(lcd_message);
  }
}

void ac_processing(float min_hidx, float max_hidx, float room_temp, float room_humd, float room_hidx, bool reading_error, bool ac_on_button_on_box) {

  if (reading_error) {
    if (ac_state != AC_DISABLED && ac_state != BOUNCING_FOR_AC_DISABLE) {
      ac_state = COOL_TEMPERATURE_SENSOR_FAULT;
    }
  }

  switch (ac_state) {
    case AC_OFF:
      //Serial.println("AC_OFF");

      if (!ac_on_button_on_box) {
        ac_state = BOUNCING_FOR_AC_DISABLE;
      } else {
        if (room_hidx > max_hidx && room_humd > ABOVE_ZERO_LEVEL_HUMD) {
          ac_state = BOUNCING_FOR_AC_ON;
          bounce_count = 0;
        } else {
          ac_state = AC_OFF;
          //Serial.println((REPEAT_ACTION_INTERVAL - (millis() - repeatActionOldTime)) / 1000);
          if (millis() - repeatActionOldTime >= REPEAT_ACTION_INTERVAL) {
            ac_cooling_disable();
            repeatActionOldTime = millis();
          }
        }
      }
      break;
    case BOUNCING_FOR_AC_ON:
      //Serial.println("BOUNCING_FOR_AC_ON");

      if (ac_on_button_on_box == false) {
        ac_state = BOUNCING_FOR_AC_DISABLE;
      } else {

        if (room_hidx > max_hidx && room_humd > ABOVE_ZERO_LEVEL_HUMD) {
          bounce_count++;
          if (bounce_count > MAX_BOUNCE_COUNT) {
            ac_state = AC_ON;
            // turn on AC, turn on LED
            ac_cooling_enable();
            repeatActionOldTime = millis();
          }
        } else {
          //Serial.println("False alarm");
          bounce_count = 0;
          ac_state = AC_OFF;
        }
      }
      break;
    case AC_ON:
      //Serial.println("AC_ON");
      if (!ac_on_button_on_box) {
        ac_state = BOUNCING_FOR_AC_DISABLE;
      } else {

        if (room_hidx < min_hidx || room_humd < ZERO_LEVEL_HUMD) {
          ac_state = BOUNCING_FOR_AC_OFF;
          bounce_count = 0;
        } else {
          ac_state = AC_ON;

          // Serial.println((millis() - repeatActionOldTime) / 1000);
          if (millis() - repeatActionOldTime >= REPEAT_ACTION_INTERVAL) {
            ac_cooling_enable();
            repeatActionOldTime = millis();
          }
        }
      }
      break;
    case BOUNCING_FOR_AC_OFF:
      //Serial.println("BOUNCING_FOR_AC_OFF");

      if (!ac_on_button_on_box) {
        ac_state = BOUNCING_FOR_AC_DISABLE;
      } else {

        if (room_hidx < min_hidx || room_humd < ZERO_LEVEL_HUMD) {
          bounce_count++;
          if (bounce_count > MAX_BOUNCE_COUNT) {
            ac_state = AC_OFF;

            repeatActionOldTime = millis();
            // turn off AC, turn OFF LED
            ac_cooling_disable();
          }
        } else {
          //Serial.println("False alarm");
          bounce_count = 0;
          ac_state = AC_ON;
        }
      }
      break;
    case BOUNCING_FOR_AC_DISABLE:
      //Serial.println("BOUNCING_FOR_AC_DISABLE");
      bounce_count++;
      if (!ac_on_button_on_box) {
        if (bounce_count > BUTTON_BOUNCE_COUNT) {
          // ac_cooling_disable();
          ac_power_toggle();
          ac_state = AC_DISABLED;
        }
      } else {
        //Serial.println("False alarm");
        bounce_count = 0;
        ac_state = AC_OFF;
      }
      break;
    case AC_DISABLED:
      if (ac_on_button_on_box) {
        ac_state = BOUNCING_FOR_AC_ENABLE;
        bounce_count = 0;
      }
      break;
    case BOUNCING_FOR_AC_ENABLE:
      //Serial.println("BOUNCING_FOR_AC_ENABLE");
      bounce_count++;
      if (ac_on_button_on_box) {
        if (bounce_count > BUTTON_BOUNCE_COUNT) {
          ac_cooling_disable();

          //Serial.println("AC_DISABLED BUTTON RELEASED");
          ac_state = AC_OFF;
        }
      } else {
        //Serial.println("False alarm");
        bounce_count = 0;
        ac_state = AC_DISABLED;
      }
      break;

    case COOL_TEMPERATURE_SENSOR_FAULT:
      ac_on_sensor_fault();
      if (!reading_error) {
        ac_state = AC_OFF;
      }
      break;
  }
}

void humidifier_processing(float room_humd, bool air_conditioner_button_is_on) {

  switch (humidifier_state) {
    case HUMIDIFIER_OFF:
      if (air_conditioner_button_is_on) {
        if (room_humd < MIN_HUMD) {
          humidifier_state = HUMIDIFIER_ON_BOUNCE;
        }
      }
      break;

    case HUMIDIFIER_ON_BOUNCE:
      if (air_conditioner_button_is_on) {
        if (room_humd < MIN_HUMD) {
          humidifier_state = HUMIDIFIER_ON;
          humidifier_on();
        } else
          humidifier_state = HUMIDIFIER_OFF;
      } else {
        humidifier_state = HUMIDIFIER_OFF_BOUNCE;
      }
      break;

    case HUMIDIFIER_ON:
      if (air_conditioner_button_is_on) {
        if (room_humd > MAX_HUMD) {
          humidifier_state = HUMIDIFIER_OFF_BOUNCE;
        }
      } else {
        humidifier_state = HUMIDIFIER_OFF_BOUNCE;
      }

      break;
    case HUMIDIFIER_OFF_BOUNCE:
      if (air_conditioner_button_is_on) {
        if (room_humd > MAX_HUMD) {
          humidifier_off();
          humidifier_state = HUMIDIFIER_OFF;
        }
      } else {
        humidifier_off();
        humidifier_state = HUMIDIFIER_OFF;
      }
      break;
  }
}
void clearLine() {
}

void loop() {
  static float room_humd = 0;
  static float room_temp = 0;
  static float room_hidx = 0;
  static float max_hidx = 0;
  static float min_hidx = 0;
  static float dip_switch_offset = 0;
  static bool reading_error = false;
  room_temp = hdc1080.readTemperature();  // Read Temperature
  room_humd = hdc1080.readHumidity();     // Read Humidity
  if ((room_temp > 10 && room_temp < 60) && (room_humd > 20 && room_humd < 95)) {
    room_hidx = dht.computeHeatIndex(room_temp, room_humd, false);
    if (room_hidx >= 1 && room_hidx <= 95) {
      reading_error = false;
    } else {
      reading_error = true;
    }
  } else {
    reading_error = true;
  }

  bool ac_on_button = !digitalRead(ac_disabled_pin);
  float min_temp = 0;
  float max_temp = 0;
  float disier_hidx = 0;


  static String oldstate = "";
  String newstate = "";



  if (HEATER_MODE_SELECTOR) {
    dip_switch_offset = Dip_Switch_Offset();
    min_temp = 19.8 + dip_switch_offset;
    max_temp = 20.2 + dip_switch_offset;
    heater_processing(min_temp, max_temp, room_temp, reading_error, ac_on_button);
    newstate = heater_state_lcd();
    if (oldstate != newstate) {
      lcd.setCursor(0, 0);
      lcd.print("                   ");
      oldstate = heater_state_lcd();
    }
    lcd.setCursor(0, 0);
    lcd.print(heater_state_lcd());
    lcd.setCursor(16, 0);
    lcd.print("*" + String((min_temp + .2), 1));
  } else {
    // Serial.print("HEATER_MODE_SELECTOR=");
    // Serial.println(HEATER_MODE_SELECTOR);
    dip_switch_offset = Dip_Switch_Offset();
    // dip_switch_offset = Heater_Dip_Switch_Offset();
    max_hidx = HC_MAX_HIDEX + dip_switch_offset;
    min_hidx = HC_MIN_HIDEX + dip_switch_offset;
    ac_processing(min_hidx, max_hidx, room_temp, room_humd, room_hidx, reading_error, ac_on_button);
    newstate = ac_state_lcd();
    if (oldstate != newstate) {
      lcd.setCursor(0, 0);
      lcd.print("                   ");
      oldstate = ac_state_lcd();
    }
    lcd.setCursor(0, 0);
    lcd.print(ac_state_lcd());
    disier_hidx = max_hidx - 0.2;
    lcd.setCursor(7, 2);
    lcd.print("*" + String(disier_hidx, 1));
  }




  disier_hidx = max_hidx - 0.2;
  lcd.setCursor(11, 1);
  lcd.print("#" + String(room_hidx, 1));

  humidifier_processing(room_humd, ac_on_button);


  if (ac_state == AC_ON || ac_state == AC_OFF) {
    lcd.setCursor(11, 0);
    lcd.print(repeat_action_remaining_time_string_get());
  }
  if (heater_state == HEATING_DISABLE || heater_state == HEATING_ENABLE) {
    lcd.setCursor(11, 0);
    lcd.print(repeat_action_remaining_time_string_get());
  }
  lcd.setCursor(0, 1);
  lcd.print("T" + String(room_temp, 1) + " H" + String(room_humd, 0) + "%");

  lcd.setCursor(0, 3);
  lcd.print("SOGO = " + String(digitalRead(HUMIDIFIER_OFF_PIN)));
  delay(1000);
}
