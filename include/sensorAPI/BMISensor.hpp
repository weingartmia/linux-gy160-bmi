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
#include <functional>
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
        typedef int8_t (*_write)(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len);
        typedef std::function<int8_t(uint8_t, uint8_t, uint8_t*, uint16_t)> _read;

    private:

        I2CBus* i2c;
        SPIBus* spi;
        FIFOHandling  fifoHandling;

        // ****Init functions****
        StatusType _initBMI(); // Selecting i2c/spi and reading chip id
        StatusType _setPower(); // Set power to normal for full rate sampling for given frequency
        StatusType _setInterface(); 
        bool _isConfigValid(); 
        // **** INT pin output setting ****

        StatusType _MapFeatureInterrupt(const struct bmi160_int_settg *int_config, const struct bmi160_dev *dev);


        // ****General API for reading and writing data to chip****

        _read busReadAction; // typedef for definition in action 
        _write busWriteAction;

        int8_t _read(uint8_t dev_addr, uint8_t reg_addr, uint8_t* data, uint16_t len);
        int8_t _write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len);

        
        // ****Global Setting Operations**** 
        StatusType _SoftReset();
       

        protected:
        // **** Usefull for gyro and accel sensor****

            Setting _setting;

            StatusType _BMISetRegs(uint8_t reg_addr, uint8_t *data, uint16_t len);
            StatusType _BMIGetRegs(uint8_t reg_addr, uint8_t *data, uint16_t len);

            void delay(uint32_t ms);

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
