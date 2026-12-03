#include <Arduino.h>
#include "blob.h"
#include "thermal.h"
#include <Wire.h>
#include "MLX_files/MLX90640_API.h"
#include "MLX_files/MLX90640_I2C_Driver.h"

#include "WirelessCommunication.h"
#include "sharedVariable.h"
#include "Preferences.h"

#define BUTTON_PIN 0//boot button

uint32_t is_pressed();
void init_non_vol_storage();
void update_counts();
void update_button_count();
void update_non_vol_count();
void init_non_vol_count();

volatile uint32_t wifi_count = 0;
volatile shared_uint32 x;
Preferences nonVol;//used to store the count in nonvolatile memory
volatile bool flag;

void setup() {
  // put your setup code here, to run once:
  thermalsetup();
  pinMode(BUTTON_PIN, INPUT);
  init_wifi_task();
  init_non_vol_count();//initializes nonvolatile memory and retrieves latest count
  INIT_SHARED_VARIABLE(x, wifi_count);//init shared variable used to tranfer info to WiFi core
}

void loop() {
  // put your main code here, to run repeatedly:
  //check if count changed
  wifi_count = thermalloop();
  Serial.println(wifi_count);

  // if(is_pressed())
  // {
  //   ++wifi_count;
  // }


  if (flag) {
    wifi_count=0;
    count_set(0);
    flag=false;
  }

  update_non_vol_count();
  update_button_count();
 // update_counts();

  Serial.println(wifi_count);
}

/*
// i know it's not a physical button bear with me
uint32_t is_pressed()
{
  thermalloop();
  if(!digitalRead(BUTTON_PIN))
  {
    delay(10);//software debouncing
    if(!digitalRead(BUTTON_PIN))
    {
      while(!digitalRead(BUTTON_PIN));//make sure button is depressed
      return 1;
    }
  }
  return 0;
}
*/

//initializes nonvolatile memory and retrieves latest count
void init_non_vol_count()
{
  nonVol.begin("nonVolData", false);//Create a “storage space” in the flash memory called "nonVolData" in read/write mode
  wifi_count = nonVol.getUInt("count", 0);//attempts to retrieve "count" from nonVolData, sets it 0 if not found
}

// update count to send over wifi
/*void update_counts() {
  if (flag) {
    wifi_count=0;
    count_set(0);
    flag=false;
  }
  nonVol.putUInt("count", wifi_count);//write count to nonvolatile memory

  //minimized time spend holding semaphore
  LOCK_SHARED_VARIABLE(x);
  x.value = wifi_count;
  UNLOCK_SHARED_VARIABLE(x);  
}*/

//updates nonvolatile memery with lates value of count
void update_non_vol_count()
{
  if (flag) {
    wifi_count=0;
    flag=false;
  }
  nonVol.putUInt("count", wifi_count);//write count to nonvolatile memory
}

//example code that updates a shared variable (which is printed to server)
//under the hood, this implementation uses a semaphore to arbitrate access to x.value
void update_button_count()
{
  if (flag) {
    wifi_count=0;
    flag=false;
  }

  //minimized time spend holding semaphore
  LOCK_SHARED_VARIABLE(x);
  x.value = wifi_count;
  UNLOCK_SHARED_VARIABLE(x);   
}