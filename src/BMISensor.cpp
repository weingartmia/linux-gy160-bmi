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



}

SensorData BMISensor::read(){

}
// ----------Private API----------
// --------------- Init--------------
StatusType BMISensor::_initBMI(){
    StatusType rslt;
    uint8_t data;
    uint8_t try = 3;

    
    /* Dummy read of 0x7F register to enable SPI Interface
     * if SPI is used */
    if (this->_setting.interface == SPI)
    {
        rslt = bmi160_get_regs(BMI160_SPI_COMM_TEST_ADDR, &data, 1, dev);
    }

    if (rslt == BMI160_OK)
    {
        /* Assign chip id as zero */
        this->_setting.chipId = 0;

        while ((try--) && (this->_setting.chipId != BMI160_CHIP_ID))
        {
            /* Read chip_id */
            rslt = _BMIGetRegs(BMI160_CHIP_ID_ADDR, &this->_setting.chipId, 1, dev);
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

// ----------Validation----------

bool BMISensor::_isConfigValid(){ 
   
    if ((this->_setting.interface == NULL ) || (this->_setting.chipId == NULL) || (this->_setting.fifo == NULL) || (this->_setting.any_sig_sel== NULL))
    {
        return false;
    }
        /* Device structure is fine */
    return true;
    
}
StatusType BMISensor::_BMISetRegs(uint8_t reg_addr, uint8_t *data, uint16_t len){
   int8_t rslt = BMI160_OK;


    if (len == 0)
    {
        rslt = BMI160_E_READ_WRITE_LENGTH_INVALID;
    }
    else
    {
        /* Configuring reg_addr for SPI Interface */
        if (this->_setting.interface == SPI)
        {
            reg_addr = (reg_addr | BMI160_SPI_RD_MASK);
        }

        rslt = dev->read(dev->id, reg_addr, data, len);
    }

    return rslt;

}