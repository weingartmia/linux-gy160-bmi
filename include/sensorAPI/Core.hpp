#include <stdint.h>
#include <stddef.h>
#include "include/sensorAPI/SettingDefinition.h"
#include "include/sensorAPI/bufferDefinition.h"
#include <functional>

class Register{
    public:
        Register(Setting* setting);


        StatusType BMISetRegs(uint8_t reg_addr, uint8_t *data, uint16_t len);
        StatusType BMIGetRegs(uint8_t reg_addr, uint8_t *data, uint16_t len);

        // typedef StatusType (*_write)(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len);
        typedef std::function<StatusType(uint8_t, uint8_t, uint8_t*, uint16_t)> _read;
        typedef std::function<StatusType(uint8_t, uint8_t, uint8_t*, uint16_t)> _write;

        StatusType setCallback(_write write, _read read);

        _read busReadAction; // typedef for definition in action 
        _write busWriteAction;

        StatusType read(uint8_t dev_addr, uint8_t reg_addr, uint8_t* data, uint16_t len);
        StatusType write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len);

        void delay(uint32_t ms);

   
    private:
        Setting * _setting;


};

class I2CBus{

    public:
        StatusType linuxI2CRead(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);
        StatusType linuxI2CWrite(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len);


};

class SPIBus{
    public:
        StatusType linuxSPIRead(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);
        StatusType linuxSPIWrite(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len);

};

class FIFOHandling{


    public:
        FIFOHandling(Register* reg);
        int8_t getFIFOData();
    private:
        Register* reg;
        

};


class IntEvent{

    public:
        IntEvent(Register* reg);
        StatusType MapFeatureInterrupt(const struct bmi160_int_settg *int_config, const struct bmi160_dev *dev);
    private:
        Register* reg;
};

class CalibrationFOC{

};
