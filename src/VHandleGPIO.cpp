
#include "VHandleGPIO.h"
#include "VDefines.h"



#define LONG_PRESS      5000    //@ 5 Sec(in MS)

// Constants for timing
const unsigned long DOUBLE_PRESS_INTERVAL = 500;  // Interval for double press in milliseconds
unsigned long lastPressTime = 0;                  // Stores the time of the last button press
bool firstPressDetected = false;                  // Flag to track first press

Button::Button(uint32_t pin, uint32_t delay){
    gpio_pin = pin;
    currentState = HIGH;
    b_delay = delay;
}

byte Button::getPin(){
    return gpio_pin;
}

void Button::setCurrentState(bool newState){
    if((currentState == HIGH) &&
        (newState == LOW)){
        this->setDelay(b_delay); 
    }
    currentState = newState;
}
    
bool Button::getCurrentState(){
    return currentState;
}

Button ESP32_MODE_SW(ESP32_MODE_SW_PIN, LONG_PRESS);


void gpio_initGPIO(){
    pinMode(ESP32_MODE_SW.getPin(), INPUT_PULLUP);

    // Set the pin modes for Input/Output pin
    pinMode(COMM_LED, OUTPUT);
    digitalWrite(COMM_LED, 1);

    pinMode(RED_LIGHT_PIN, OUTPUT);
    digitalWrite(RED_LIGHT_PIN, HIGH);

    pinMode(GREEN_LIGHT_PIN, OUTPUT);
    digitalWrite(GREEN_LIGHT_PIN, HIGH);

    pinMode(BLUE_LIGHT_PIN, OUTPUT);
    digitalWrite(BLUE_LIGHT_PIN, HIGH);

    analogSetAttenuation(ADC_11db); // Set attenuation for the ADC pin to read higher voltage (up to 3.3V)

    // pinMode(SOUND_SENSOR_PIN, INPUT);
    pinMode(RELAY_BUTTON_PIN, OUTPUT);
    digitalWrite(RELAY_BUTTON_PIN, LOW);  // OFF initially

    pinMode(BUILDER_BUTTON_PIN, OUTPUT);
    digitalWrite(BUILDER_BUTTON_PIN, LOW);


}

// uint32_t gpio_readGPIO(){

//     ESP32_MODE_SW.setCurrentState(digitalRead(ESP32_MODE_SW.getPin()));
  
//     if ((ESP32_MODE_SW.getCurrentState() == LOW) && 
//                             ESP32_MODE_SW.isTimeOut()){
//         return ESP32_MODE_SW_ENABLED;
//     }
//     return NO_SWITCH_ENABLED;
// }

uint32_t gpio_readGPIO() {
    
    ESP32_MODE_SW.setCurrentState(digitalRead(ESP32_MODE_SW.getPin()));

    // Get the current time
    unsigned long currentTime = millis();

    // Check if the button is pressed
    if (ESP32_MODE_SW.getCurrentState() == LOW) {
        // If it's the first press, set the flag and record the time
        if (!firstPressDetected) {
            firstPressDetected = true;
            lastPressTime = currentTime;
        } 
        // If it's the second press within the time interval, detect a double-press
        else if (firstPressDetected && (currentTime - lastPressTime <= DOUBLE_PRESS_INTERVAL)) {
            // Reset for the next double-press detection
            firstPressDetected = false;
            lastPressTime = 0;
            return DOUBLE_PRESS_DETECTED;  // Define a constant for double-press detection
        }
    } 
    // Reset if the time interval has passed without a second press
    else if (firstPressDetected && (currentTime - lastPressTime > DOUBLE_PRESS_INTERVAL)) {
        firstPressDetected = false;  // Reset flag
        lastPressTime = 0;           // Reset the last press time
    }

    // Single press check
    if ((ESP32_MODE_SW.getCurrentState() == LOW) && ESP32_MODE_SW.isTimeOut()) {
        return ESP32_MODE_SW_ENABLED;
    }

    return NO_SWITCH_ENABLED;
}

bool readDigitalPins() {
  // Create an array to store pin states

  if ((digitalRead(PANIC_BUTTON_PIN) == HIGH) ){
        return 1;
    }
    return 0;

}

int readSound() {
    int sum = 0;
    for (int i = 0; i < 5; i++) {
        sum += analogRead(SOUND_SENSOR_PIN);
        vTaskDelay(2 / portTICK_PERIOD_MS);
    }
    return sum / 5;
}

// // Task to control the buzzer based on flags (Level 1, 2, 3)
// void SensorReadTask(void *parameter) {

//   // Initialize all Sensors
//   sensor_initAllSensors();

//   // objReadSensorReadingDelay.setDelay(SENSOR_READING_DELAY);

//   while (true) {

//    #if defined(IOT)
//     if (!isWebPageAccessed)
//     {
//       if(objReadSensorReadingDelay.isTimeOut())
//       {
//         objReadSensorReadingDelay.setDelay(IOT_SENSOR_READING_DELAY);
//         // Get Sensor Readings..we might comment this too in calibration mode, for now let it be as it is.
//         sensor_getSensorReadings(mapDeviceValues);
//       }
//     }
//   #elif
//     if(objReadSensorReadingDelay.isTimeOut())
//     {
//       objReadSensorReadingDelay.setDelay(SENSOR_READING_DELAY);
//       // Get Sensor Readings..we might comment this too in calibration mode, for now let it be as it is.
//       sensor_getSensorReadings(mapDeviceValues);
//     }
//   #endif
//     // Short delay before checking the state again
//     vTaskDelay(100 / portTICK_PERIOD_MS);
//   }
// }