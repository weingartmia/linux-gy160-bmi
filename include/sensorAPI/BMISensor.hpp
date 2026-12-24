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
        SensorData readAccel();
        SensorData readGyro();

        NoMotion* enableNoMotionEvent(Route route);
        AnyMotion* enableAnyMotionEvent(Route route);
        SigMotion * enableSigMotionEvent(Route route);
        StepDetect * enableStepDetectEvent(Route route);
        Tap * enableTapEvent(Route route);
        Orient * enableOrientEvent(Route route);
        Flat * enableFlatEvent(Route route);
        LowG * enableLowGEvent(Route route);
        HighG * enableHighGEvent(Route route);



 
    private:

        Bus* bus;

        DataReady * _makeDataReadyEvent(Route route);
        
        // ****Init functions****
        StatusType _initBMI(); // Selecting i2c/spi and reading chip id
        StatusType _setPower(); // Set power to normal for full rate sampling for given frequency
        StatusType _setInterface(); 
        bool _isConfigValid(); 
        StatusType _checkValidSensorsSettings();

        StatusType _setDefaultSensor();
   
        // ****Global Setting Operations**** 
        StatusType _softReset();
       
        Register* reg;
        Setting _setting;

        AccelStrategy accel;
        GyroStrategy gyro;
        FIFOHandling fifo;
        
};



#endif
