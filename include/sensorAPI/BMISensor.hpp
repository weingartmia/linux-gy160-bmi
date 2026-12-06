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

        Bus* bus;
        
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
       

      
       
        Register* reg;
        Setting _setting;
      


            

};



#endif
