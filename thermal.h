#include "Arduino.h"
#include <Wire.h>
#include "MLX_files/MLX90640_API.h"
#include "MLX_files/MLX90640_I2C_Driver.h"
#include "WirelessCommunication.h"


void thermalsetup();
void calculate_baseline();
uint32_t thermalloop(void); 
void count_set(int value);
void readTempValues();
void readTemp_and_PrintOutput();
void readTemp_and_PrintPixCt();
void Device_Scan();
void convertTempValuesToGrid(int tempValues[24][32], float tempValuesFloat[32*24]);
bool person_detected();
void readBlobs_from_Frame();