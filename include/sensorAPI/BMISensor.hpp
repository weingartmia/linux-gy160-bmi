// #pragma once
#ifndef BMI_SENSOR_H
#define BMI_SENSOR_H

#include "SettingDefinition.h"
#include "Core.hpp"

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/kernel.h>
#else
#include <stdint.h>
#include <stddef.h>

#endif

// class FOCHandling{
//     public:
//         //Set calibration if isn't factory set
//         int8_t startFoc(const struct bmi160_foc_conf *foc_conf,struct bmi160_offsets *offset, struct bmi160Setting const *dev);

//         int8_t bmi160_set_offsets(const struct bmi160_foc_conf *foc_conf,
//                           const struct bmi160_offsets *offset,
//                           struct bmi160_dev const *dev);

//     private:

// };

class BMISensor{
    public:
        BMISensor(Setting setting );
        void init();
        SensorData read();

      // typedef int8_t (*_read)(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);

    private:

        I2CBus* i2c;
        SPIBus* spi;
        FIFOHandling  fifoHandling;
        IntEvent intEvent;
        

        // ****Init functions****
        StatusType _initBMI(); // Selecting i2c/spi and reading chip id
        StatusType _setPower(); // Set power to normal for full rate sampling for given frequency
        StatusType _setInterface(); 
        bool _isConfigValid(); 
        StatusType _checkValidSensorsSettings();

    
   
        // ****Global Setting Operations**** 
        StatusType _SoftReset();

        // self tests
       

        protected:
        // **** Usefull for gyro and accel sensor****
            Register* reg;
            Setting _setting;
            StatusType _setConfig(const uint8_t configAdress, const uint8_t rangeAdress);
            StatusType _prepareBuffer(uint8_t *data, const uint8_t adress);
            StatusType _processBitSetting(uint8_t *data, const uint8_t mask, const uint8_t threshold, uint8_t settingValue);
           


            

};


class GyroSensor : public BMISensor{
    public:
        uint8_t cachedPower = BMI160_GYRO_SUSPEND_MODE;
      
        StatusType setGyroPower();

        

};
class AccelSensor: public BMISensor{
    public:
        uint8_t cachedPower = BMI160_ACCEL_SUSPEND_MODE;
        StatusType setAccelPower();
     
};

#endif
