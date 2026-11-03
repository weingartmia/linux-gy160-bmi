#include <stdint.h>
#include <stddef.h>
#include "include/sensorAPI/SettingDefinition.h"
#include "include/sensorAPI/bufferDefinition.h"



class I2CBus{

    public:
        int8_t linuxI2CRead(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);
        int8_t linuxI2CWrite(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len);


};

class SPIBus{
    public:
        int8_t linuxSPIRead(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);
        int8_t linuxSPIWrite(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len);

};

class FIFOHandling{


    public:
        int8_t getFIFOData();
        

};


class IntEvent{
    public:
    StatusType MapFeatureInterrupt(const struct bmi160_int_settg *int_config, const struct bmi160_dev *dev);
};

class CalibrationFOC{

};
