#include "include/sensorAPI/BMISensor.hpp"
#include "include/sensorAPI/SettingDefinition.h"
#include "include/sensorAPI/bufferDefinition.h"



// #include "BMI160_SensorAPI/bmi160.h"
// #include "BMI160_SensorAPI/bmi160_defs.h"

BMISensor::BMISensor(Setting setting): 
_setting(setting)

{
    
    
}
// --------------- Public API --------------
void BMISensor::init(){
    _initBMI();
  

}

SensorData BMISensor::read(){

}

// --------------- Init--------------
StatusType BMISensor::_initBMI(){
    StatusType rslt = BMI160_OK;
    uint8_t data;
    uint8_t tryFails = 3;

    if (!_isConfigValid()) return BMI160_E_INVALID_CONFIG;

    rslt =_setInterface();
    if (rslt != BMI160_OK) return  rslt;

    
    if (rslt == BMI160_OK)
    {
        /* Assign chip id as zero */
        this->_setting.chipId = 0;

        while ((tryFails--) && (this->_setting.chipId != BMI160_CHIP_ID))
        {
            /* Read chip_id */
            rslt = reg->BMIGetRegs(BMI160_CHIP_ID_ADDR, &this->_setting.chipId, 1);
        }

        if ((rslt == BMI160_OK) && (this->_setting.chipId == BMI160_CHIP_ID))
        {
            this->_setting.any_sig_sel = BMI160_BOTH_ANY_SIG_MOTION_DISABLED;

            /* Soft reset */
            rslt = _SoftReset();
        }
        else
        {
            rslt = BMI160_E_DEV_NOT_FOUND;
        }
    }

    

    return rslt;


}

StatusType BMISensor::_setInterface(){
    StatusType rslt  = BMI160_OK;
    if (this->_setting.interface == I2C){
        this->bus = new I2CBus();
        this->_setting.id= BMI160_I2C_INTF;
        
      
        // busReadAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){ return this->i2c->linuxI2CRead(dev_addr, reg_addr,data, len);};
        // reg->busWriteAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){ return this->i2c->linuxI2CWrite(dev_addr,reg_addr, read_data, len);};
        reg->setCallback([this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){ return this->bus->linuxWrite(dev_addr,reg_addr, read_data, len);},[this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){ return this->bus->linuxRead(dev_addr, reg_addr,data, len);} );
    }
    else if  (this->_setting.interface == SPI){
        this->_setting.id = BMI160_SPI_INTF;

        this->bus = new SPIBus();
        // busReadAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){return this->spi->linuxSPIRead(dev_addr,reg_addr,data,len);};
        // busWriteAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){return this->spi->linuxSPIWrite(dev_addr,reg_addr,read_data,len);};

        reg->setCallback([this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){return this->bus->linuxWrite(dev_addr,reg_addr,read_data,len);},[this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){return this->bus->linuxRead(dev_addr,reg_addr,data,len);});

        uint8_t data = 0; // spi needs dummy test
        StatusType rslt = reg->BMIGetRegs(BMI160_SPI_COMM_TEST_ADDR, &data, 1);
        if (rslt != BMI160_OK) return rslt;
    }

    return rslt;

}

StatusType BMISensor::_setPower(){

}

// ----------Validation----------

bool BMISensor::_isConfigValid(){ 
   
    if ((this->_setting.interface == NULL )  || (this->_setting.fifo == NULL) || (this->_setting.any_sig_sel== NULL))
    {
        return false;
    }
        /* Device structure is fine */
    return true;
 
    
}

StatusType BMISensor:: _checkValidSensorsSettings(){
    StatusType rslt;
    uint8_t data = 0;

    /* read the error reg */
    rslt = reg->BMIGetRegs(BMI160_ERROR_REG_ADDR, &data, 1);
    data = data >> 1;
    data = data & BMI160_ERR_REG_MASK;
    if (data == 1)
    {
        rslt = BMI160_E_ACCEL_ODR_BW_INVALID;
    }
    else if (data == 2)
    {
        rslt = BMI160_E_GYRO_ODR_BW_INVALID;
    }
    else if (data == 3)
    {
        rslt = BMI160_E_LWP_PRE_FLTR_INT_INVALID;
    }
    else if (data == 7)
    {
        rslt = BMI160_E_LWP_PRE_FLTR_INVALID;
    }

    return rslt;

}




