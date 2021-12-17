#include "DHTesp.h"
#include <Wire.h>
#include "DFRobot_SHT20.h"
#include <TM1637.h>
#include <printf.h>
#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

#define CLK 2
#define DIO 3
#define temp_up_rc_button 17
#define temp_down_rc_button 5
#define ac_on_off_rc_button 16
#define ir_pin 4
#define dip_switch_c 6
#define dip_switch_b 7
#define dip_switch_a 8
#define CE 9
#define CSN 10
#define humidifier_indication 14
#define ac_disabled_pin A6

DHTesp dht;
TM1637 tm(CLK, DIO);
RF24 radio(CE, CSN); //Set CE and CSN pins
DFRobot_SHT20 sht20;

const uint64_t MY_RADIO_PIPE_FOR_READING = 0xE8E8F0F0E1LL;
const uint64_t MY_RADIO_PIPE_FOR_WRITING = 0xE8E8F0F0E111;
const int KEY_UP_TIME = 250;
const int KEY_DOWN_TIME = 50;
const int TEMP_UP_STEPS = 16;
const int TEMP_DOWN_STEPS = 5;
bool fresh_start = 1;
const float HC_MAX_HIDEX = 27.2;
const float HC_MIN_HIDEX = 26.8;
const float ABOVE_ZERO_LEVEL_HUMD = 33;
const float ZERO_LEVEL_HUMD = 30;
const float MIN_HUMD = 45;
const float MAX_HUMD = 48;
const int MAX_BOUNCE_COUNT = 6;

float outside_temp = 0;
float outside_humd = 0;
long outside_battery = 0;
unsigned long lastRecvTime = 0;
int bounce_count = 0;

float Dip_Switch_Offset() {

  int a_button = !digitalRead(dip_switch_a); // 0.5
  int b_button = !digitalRead(dip_switch_b); // 1.0
  int minus_button = !digitalRead(dip_switch_c);

  float result = (a_button * 0.5 + b_button * 1);
  if (minus_button)
  {
    result = result * -1;
  }
  return result;
}

struct Radio_Data
{
  float ch1;
  float ch2;
  long ch3;
};

struct Radio_Humd
{
  int ch1;
};

Radio_Humd radio_humd;
Radio_Data radio_data;

enum AcStates
{
  AC_OFF,             // AC is off
  BOUNCING_FOR_AC_ON, // Temperature getting High
  AC_ON,
  BOUNCING_FOR_AC_OFF, // Temperature Getting Low
  AC_DISABLING,
  AC_DISABLED,
  TEMPERATURE_SENSOR_FAULT
};

enum HumidifierStates
{
  HUMIDIFIER_OFF,
  HUMIDIFIER_ON
};
enum RadioStates
{
  RADIO_ON,
  RADIO_READY_FOR_SENDING,
  RADIO_READY_FOR_RECEVING
};
enum DisplayStates
{
  DISPLAY_ERROR,
  DISPLAY_ON,
  DISPLAY_TEMPERATURE,
  DISPLAY_HUMD,
  DISPLAY_HIX,
  DISPLAY_OUTDOOR_TEMPERATURE,
  DISPLAY_OUTDOOR_HUMD,
  DISPLAY_OUTDOOR_HIX
};
unsigned char ac_state = AC_OFF;

void reset_the_Data()
{
  radio_data.ch1 = 0;
  radio_data.ch2 = 0;
  radio_data.ch3 = 0;
}

void press_rc_button(int rc_button_pin,bool enable_led)//remoteKey
{
  if(enable_led){
    digitalWrite(ir_pin, HIGH);
    Serial.println("ir on");    
    delay(10);
  }
  digitalWrite(rc_button_pin, HIGH);
  delay(KEY_DOWN_TIME);
  digitalWrite(rc_button_pin, LOW);
  delay(KEY_UP_TIME);
  if(enable_led){
    digitalWrite(ir_pin, LOW);
  }
}

void ac_on_sensor_fault()
{

  for (int i = 0; i < 30; i++)
  {
    press_rc_button(temp_up_rc_button,false);
  }
  
  for (int i = 0; i < 2; i++)
  {
    press_rc_button(temp_down_rc_button,false);
  }
  press_rc_button(temp_down_rc_button,true);
}

void ac_cooling_enable()
{
  for (int i = 0; i < TEMP_UP_STEPS; i++) //steps = 16
  {
    press_rc_button(temp_up_rc_button,false);
  }
  for (int i = 0; i < TEMP_DOWN_STEPS; i++) // steps 5
  {
    press_rc_button(temp_down_rc_button,false);
  }
  press_rc_button(temp_down_rc_button,true);
}

void ac_cooling_disable()
{
  for (int i = 0; i < TEMP_UP_STEPS; i++) //step =16
  {
    press_rc_button(temp_up_rc_button,false);
  }
  press_rc_button(temp_up_rc_button,true);
}

void ac_power_toggle()
{
  press_rc_button(ac_on_off_rc_button,true);
}

void humidifier_on()
{
  digitalWrite(humidifier_indication, HIGH);
}

void humidifier_off()
{
  digitalWrite(humidifier_indication, LOW);
}

void setup()
{
  Serial.begin(115200);
  printf_begin();
  sht20.initSHT20(); // Init SHT20 Sensor
  delay(300);
  sht20.checkSHT20(); // Check SHT20 Sensor
  pinMode(temp_up_rc_button, OUTPUT);
  pinMode(temp_down_rc_button, OUTPUT);
  pinMode(ac_on_off_rc_button, OUTPUT);
  pinMode(humidifier_indication, OUTPUT);
  pinMode(ir_pin, OUTPUT);
  pinMode(dip_switch_c, INPUT);
  pinMode(dip_switch_b, INPUT);
  pinMode(dip_switch_a, INPUT);
  pinMode(ac_disabled_pin, INPUT);
  tm.init();
  tm.setBrightness(7);
  ac_cooling_disable();
}

unsigned char radio_processing(float room_temp, float room_humd, float room_hidx, unsigned char radio_states, int humidifier_state)
{

  switch (radio_states)

  {

    case RADIO_ON:
      Serial.println("RADIO_SET_FOR_RX");
      radio.begin();
      radio.setAutoAck(true);
      radio.setDataRate(RF24_250KBPS);
      radio.openReadingPipe(0, MY_RADIO_PIPE_FOR_READING);
      radio.openWritingPipe(MY_RADIO_PIPE_FOR_WRITING);
      radio.startListening(); //We start the radio comunication
      radio.printDetails();
      radio_states = RADIO_READY_FOR_RECEVING;
      break;

    case RADIO_READY_FOR_SENDING:

      Serial.println("RADIO_READY_FOR_SENDING");
      radio.stopListening();
      radio_humd.ch1 = humidifier_state;
      radio.write(&radio_humd, sizeof(Radio_Humd));
      radio_states = RADIO_READY_FOR_RECEVING;

      break;

    case RADIO_READY_FOR_RECEVING:

      radio.startListening();

      Serial.println("RADIO_READY_FOR_RECEVING");

      while (radio.available())

      {
        radio.read(&radio_data, sizeof(Radio_Data));
        Serial.println("RADIO READING");
        lastRecvTime = millis(); //Here we receive the data
      }

      delay(100);

      unsigned long now = millis();
      if (now - lastRecvTime > 20000)
      {

        reset_the_Data();
      }

      outside_temp = radio_data.ch1;    //room_temp
      outside_humd = radio_data.ch2;    //room_humd
      outside_battery = radio_data.ch3; // battery
      radio_states = RADIO_READY_FOR_SENDING;

      break;
  }

  return radio_states;
}

void ac_processing(float min_hidx, float max_hidx, float room_temp, float room_humd, float room_hidx, bool reading_error)
{
  if (reading_error)
  {
    if (ac_state != AC_DISABLED && ac_state != AC_DISABLING)

    {
      ac_state = TEMPERATURE_SENSOR_FAULT;
    }
  }

  switch (ac_state)
  {
    case AC_OFF:
      Serial.println("AC_OFF");
      fresh_start = 0;
      if (room_hidx > max_hidx && room_humd > ABOVE_ZERO_LEVEL_HUMD)
      {
        ac_state = BOUNCING_FOR_AC_ON;
        bounce_count = 0;
      }

      break;
    case BOUNCING_FOR_AC_ON:
      Serial.println("BOUNCING_FOR_AC_ON");
      if (room_hidx > max_hidx && room_humd > ABOVE_ZERO_LEVEL_HUMD)
      {
        bounce_count++;
        if (bounce_count > MAX_BOUNCE_COUNT)
        {
          ac_state = AC_ON;
          // turn on AC, turn on LED
          ac_cooling_enable();
        }
      }
      else
      {
        Serial.println("False alarm");
        bounce_count = 0;
        ac_state = AC_OFF;
      }
      break;
    case AC_ON:
      Serial.println("AC_ON");
      if (room_hidx < min_hidx || room_humd < ZERO_LEVEL_HUMD)
      {
        ac_state = BOUNCING_FOR_AC_OFF;
        bounce_count = 0;
      }
      else
      {
        ac_state = AC_ON;
      }
      break;
    case BOUNCING_FOR_AC_OFF:
      Serial.println("BOUNCING_FOR_AC_OFF");
      if (room_hidx < min_hidx || room_humd < ZERO_LEVEL_HUMD)
      {
        bounce_count++;
        if (bounce_count > MAX_BOUNCE_COUNT)
        {
          ac_state = AC_OFF;
          // turn off AC, turn OFF LED
          ac_cooling_disable();
        }
      }
      else
      {
        Serial.println("False alarm");
        bounce_count = 0;
        ac_state = AC_ON;
      }
      break;
    case AC_DISABLING:
      Serial.println("AC_DISABLING");
      if (fresh_start)
      {

        fresh_start = 0;
      }
      else
      {
        ac_cooling_disable();
        ac_power_toggle();
      }

      ac_state = AC_DISABLED;

      break;
    case AC_DISABLED:
      Serial.println("AC_DISABLED");
      if (analogRead(ac_disabled_pin) < 100)
      {

        ac_power_toggle();
        ac_state = AC_OFF;
        Serial.println("AC_DISABLED BUTTON RELEASED");
      }
      break;
    case TEMPERATURE_SENSOR_FAULT:

      ac_on_sensor_fault();
      if (!reading_error)
      {
        ac_state = AC_OFF;
      }
      break;
  }
}

unsigned char humidifier_processing(float room_humd, unsigned char humidifier_state)
{

  switch (humidifier_state)
  {
    case HUMIDIFIER_OFF:
      Serial.println("HUMIDIFIER_OFF");
      if (room_humd < MIN_HUMD)
      {
        humidifier_state = HUMIDIFIER_ON;
        humidifier_on();
      }
      break;
    case HUMIDIFIER_ON:
      Serial.println("HUMIDIFIER_ON");
      if (room_humd > MAX_HUMD)
      {
        humidifier_off();
        humidifier_state = HUMIDIFIER_OFF;
      }
      break;
  }
  return humidifier_state;
}
unsigned char display_processing(unsigned char display_state, String stringTemperature, String stringHumidity, String stringHidx, String stringOutdoorTemperature, String stringOutdoorHumidity, String stringOutdoorHidx, int display_select, bool reading_error)
{
  if (reading_error)
  {

    stringTemperature = "t---";
    stringHumidity = "h---";
    stringHidx = "_---";
  }

  switch (display_state)
  {

    case DISPLAY_ON:

      Serial.println("DISPLAY_ON");
      if (display_select == 0)
      {
        display_state = DISPLAY_TEMPERATURE;
      }
      else if (display_select == 1)
      {
        display_state = DISPLAY_HUMD;
      }
      else if (display_select == 2)
      {
        display_state = DISPLAY_HIX;
      }
      else if (display_select == 3)
      {
        display_state = DISPLAY_OUTDOOR_TEMPERATURE;
      }
      else if (display_select == 4)
      {
        display_state = DISPLAY_OUTDOOR_HUMD;
      }
      else if (display_select == 5)
      {
        display_state = DISPLAY_OUTDOOR_HIX;
      }

      break;

    case DISPLAY_TEMPERATURE:
      tm.display(stringTemperature);
      display_state = DISPLAY_ON;
      break;

    case DISPLAY_HUMD:
      tm.display(stringHumidity);
      display_state = DISPLAY_ON;
      break;
    case DISPLAY_HIX:
      tm.display(stringHidx);
      display_state = DISPLAY_ON;
      break;
    case DISPLAY_OUTDOOR_TEMPERATURE:
      tm.display(stringOutdoorTemperature);
      display_state = DISPLAY_ON;
      break;
    case DISPLAY_OUTDOOR_HUMD:
      tm.display(stringOutdoorHumidity);
      display_state = DISPLAY_ON;
      break;
    case DISPLAY_OUTDOOR_HIX:
      tm.display(stringOutdoorHidx);
      display_state = DISPLAY_ON;
      break;
  }
  return display_state;
}
void loop()
{
  static float room_humd = 0;
  static float room_temp = 0;
  static float room_hidx = 0;
  float outside_offset = 0;
  float max_hidx = 0;
  float min_hidx = 0;
  float radio_hidx = 0;
  float dip_switch_offset = 0;
  static unsigned char humidifier_state = HUMIDIFIER_OFF;
  static unsigned char radio_states = RADIO_ON;
  static unsigned char display_state = DISPLAY_ON;
  static unsigned long previousMillis = 0;
  // static unsigned long previousMillisUpdateData = 0;
  const long DISPLAY_INTERVAL = 2500;
  unsigned long currentMillis = millis();
  static int display_selector = 0;
  static bool reading_error = false;
  static bool OutDoorRadioActive = false;
  int displayChangerCount = 0;
  room_temp = sht20.readTemperature(); // Read Temperature
  room_humd = sht20.readHumidity();    // Read Humidity
  if ((room_temp > 10 && room_temp < 60) && (room_humd > 20 && room_humd < 80)) {
    room_hidx = dht.computeHeatIndex(room_temp, room_humd, false);
    if (room_hidx >= 10 && room_hidx <= 70) {
      reading_error = false;
    }
    else {
      reading_error = true;
    }
  }
  else {
    reading_error = true;
  }

  if (outside_temp > 5)
  {
    radio_hidx = dht.computeHeatIndex(outside_temp, outside_humd, false);
//    Serial.println("_________________OUT DOOR________________");Serial.print("Time:");Serial.print(millis());Serial.print(" T:");Serial.print(outside_temp, 1);Serial.print("C");Serial.print(" H:");Serial.print(outside_humd, 1);Serial.print("%");Serial.print(" I:");Serial.print(radio_hidx, 1);Serial.print("    battery voltage = ");Serial.println(outside_battery);
    OutDoorRadioActive = true;
  }
  else
  {
    OutDoorRadioActive = false;
  }

  if (radio_hidx > 5)
  {
    Serial.println("out door data processing");
    if ((radio_hidx - room_hidx) > 10) {
      Serial.println("out door +10");
      Serial.println("outside_offset temprature high");
      outside_offset = radio_hidx - room_hidx - 10;
    }
    else if ((radio_hidx - room_hidx) <= -2) {
      Serial.println("out door -2");
      outside_offset = radio_hidx - room_hidx - 1;
      Serial.println("outside_offset tempreture low");
      Serial.print("outside_offset = ");
      Serial.println(outside_offset);
    }
  }
  else {
    Serial.println("out door sensor out of range");
  }

  dip_switch_offset = Dip_Switch_Offset();
  max_hidx = HC_MAX_HIDEX + dip_switch_offset + outside_offset;
  min_hidx = HC_MIN_HIDEX + dip_switch_offset + outside_offset;
  //Serial.println("_________________IN DOOR________________");Serial.print("Time:");Serial.print(millis());Serial.print(" T:");Serial.print(room_temp, 1);Serial.print("C");Serial.print(" H:");Serial.print(room_humd, 1);Serial.print("%");Serial.print(" I:");Serial.print(room_hidx, 1);Serial.println("c");Serial.print("target hidx max = ");Serial.print(max_hidx);Serial.print("    target hidx min = ");Serial.println(min_hidx);

  if (analogRead(ac_disabled_pin) > 900 && ac_state != AC_DISABLED)
  {
    ac_state = AC_DISABLING;
  }

  String stringTemperature = 't' + String(int(room_temp * 10));
  String stringHumidity = 'h' + String(int(room_humd * 10));
  String stringHidx = '_' + String(int(room_hidx * 10));
  String stringOutdoorTemperature = 'L' + String(int(outside_temp * 10));
  String stringOutdoorHumidity = 'H' + String(int(outside_humd * 10));
  String stringOutdoorHidx = '=' + String(int(radio_hidx * 10));
  
  ac_processing(min_hidx, max_hidx, room_temp, room_humd, room_hidx, reading_error);
  humidifier_state = humidifier_processing(room_humd, humidifier_state);
  radio_states = radio_processing(room_temp, room_humd, room_hidx, radio_states, humidifier_state);
  display_state = display_processing(display_state, stringTemperature , stringHumidity, stringHidx, stringOutdoorTemperature, stringOutdoorHumidity, stringOutdoorHidx, display_selector, reading_error);
  if (OutDoorRadioActive)  {
    displayChangerCount = 6;
  }
  else  {
    displayChangerCount = 3;
  }

  if (currentMillis - previousMillis >= DISPLAY_INTERVAL)  {
    previousMillis = currentMillis;
    display_selector++;
    display_selector = display_selector % displayChangerCount;
  }
  delay(1000);
}
