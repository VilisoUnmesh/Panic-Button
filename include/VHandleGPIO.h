#ifndef __V_HANDLEGPIO_H__
#define __V_HANDLEGPIO_H__

#include <Arduino.h>

#include "VDelay.h"

enum button{
    NO_SWITCH_ENABLED = 0,

    ESP32_MODE_SW_ENABLED,
    DOUBLE_PRESS_DETECTED,
};

#define ESP32_MODE_SW_PIN   32

#define PANIC_BUTTON_PIN 14

#define SOUND_SENSOR_PIN 34

#define BUILDER_BUTTON_PIN 2

#define RELAY_BUTTON_PIN 4

class Button: public DELAY
{
protected:
    byte gpio_pin;
    bool currentState;
    uint32_t b_delay;

public:
    Button(uint32_t pin, uint32_t delay);
    byte getPin();

    void setCurrentState(bool newState);
    bool getCurrentState();
};

void gpio_initGPIO();
uint32_t gpio_readGPIO();
bool readDigitalPins();


#endif