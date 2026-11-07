#include "include/sensorAPI/BMISensor.hpp"
#include "include/sensorAPI/SettingDefinition.h"
#include "include/sensorAPI/bufferDefinition.h"



// #include "BMI160_SensorAPI/bmi160.h"
// #include "BMI160_SensorAPI/bmi160_defs.h"

BMISensor::BMISensor(Setting setting): 
_setting(setting),

fifoHandling(reg),
intEvent(reg)
{
    
    
}
// --------------- Public API --------------
void BMISensor::init(){
    _initBMI();
    intEvent.MapFeatureInterrupt(,this->_setting.channel);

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
        this->i2c = new I2CBus();
        this->_setting.id= BMI160_I2C_INTF;
        
      
        // busReadAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){ return this->i2c->linuxI2CRead(dev_addr, reg_addr,data, len);};
        // reg->busWriteAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){ return this->i2c->linuxI2CWrite(dev_addr,reg_addr, read_data, len);};
        reg->setCallback([this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){ return this->i2c->linuxI2CWrite(dev_addr,reg_addr, read_data, len);},[this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){ return this->i2c->linuxI2CRead(dev_addr, reg_addr,data, len);} );
    }
    else if  (this->_setting.interface == SPI){
        this->_setting.id = BMI160_SPI_INTF;

        this->spi = new SPIBus();
        // busReadAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){return this->spi->linuxSPIRead(dev_addr,reg_addr,data,len);};
        // busWriteAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){return this->spi->linuxSPIWrite(dev_addr,reg_addr,read_data,len);};

        reg->setCallback([this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){return this->spi->linuxSPIWrite(dev_addr,reg_addr,read_data,len);},[this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){return this->spi->linuxSPIRead(dev_addr,reg_addr,data,len);});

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



StatusType BMISensor :: _setConfig(const uint8_t configAdress, const uint8_t rangeAdress){
    
    uint8_t data[2] = { 0 };

    StatusType rslt = _prepareBuffer(data, configAdress);
    if (rslt == BMI160_OK)
    {
        /* Write output data rate and bandwidth */
        rslt = reg->BMIGetRegs(configAdress, &data[0], 1);
        if (rslt == BMI160_OK)
        {
            dev->prev_gyro_cfg.odr = dev->gyro_cfg.odr;
            dev->prev_gyro_cfg.bw = dev->gyro_cfg.bw;

            /* Write range */
            rslt = reg->BMIGetRegs(rangeAdress, &data[1], 1);
            if (rslt == BMI160_OK)
            {
                dev->prev_gyro_cfg.range = dev->gyro_cfg.range;
            }
        }
    }

    return rslt;
}

StatusType BMISensor::_prepareBuffer(uint8_t * data,const uint8_t adress){
    StatusType rslt;

    /* read gyro Output data rate and bandwidth */
    rslt = reg->BMIGetRegs(adress, data, 2);
    if (rslt != BMI160_OK)
        return rslt;

    if (adress == Gyro::reg::BMI160_GYRO_CONFIG_ADDR){
    {
        rslt = _processBitSetting(&data[0],Gyro::mask::BMI160_GYRO_ODR_MASK,Gyro::dataRate::BMI160_GYRO_ODR_3200HZ, this->_setting.gyroConfig.outputDataRange);
        if (rslt != BMI160_OK)
            return rslt;
       
        rslt = _processBitSetting(&data[0],Gyro::mask::BMI160_GYRO_RANGE_MASK,Gyro::range::BMI160_GYRO_RANGE_125_DPS, this->_setting.gyroConfig.rate);
        if (rslt != BMI160_OK)
            return rslt;    
        rslt = _processBitSetting(&data[1],Gyro::mask::BMI160_GYRO_BW_MASK,Gyro::bandWidth::BMI160_GYRO_BW_NORMAL_MODE, this->_setting.gyroConfig.bandwidth);
         
        }
    }
    else if (adress == Accel::reg::BMI160_ACCEL_CONFIG_ADDR){
        rslt = _processBitSetting(&data[0],Accel::mask::BMI160_ACCEL_ODR_MASK,Accel::dataRate::BMI160_ACCEL_ODR_1600HZ, this->_setting.accelConfig.outputDataRange);
        if (rslt != BMI160_OK)
            return rslt;
       
        rslt = _processBitSetting(&data[0],Accel::mask::BMI160_ACCEL_RANGE_MASK,Accel::range::BMI160_ACCEL_RANGE_16G, this->_setting.accelConfig.rate);
        if (rslt != BMI160_OK)
            return rslt;    
        rslt = _processBitSetting(&data[1],Accel::mask::BMI160_ACCEL_BW_MASK,Accel::bandWidth::BMI160_ACCEL_BW_RES_AVG128, this->_setting.accelConfig.bandwidth);
         
        

    }


    return rslt;

}

StatusType BMISensor::_processBitSetting(uint8_t *data, const uint8_t mask, const uint8_t threshold, uint8_t settingsValue){
    StatusType rslt = BMI160_OK;
    uint8_t temp = 0;
    uint8_t odr = 0;

    if (settingsValue <= threshold)
    {
        if (dev->gyro_cfg.odr != dev->prev_gyro_cfg.odr)
        {
            odr = (uint8_t)settingsValue;
            temp = (*data & ~mask);

         
            if (settingsValue ==) *data = temp | ((odr << 4) & mask); // for bandwidth bytes have to be moved
            else *data = temp | (odr & mask);
            
        }
    }
    else
    {
        rslt = BMI160_E_OUT_OF_RANGE;
    }

    return rslt;
}


// -----------Gyro and Accel sensors definition ------------

StatusType GyroSensor::setGyroPower(){
   StatusType rslt;

    // if ((this->_setting.gyro_cfg.power == BMI160_GYRO_SUSPEND_MODE) || (dev->gyro_cfg.power == BMI160_GYRO_NORMAL_MODE) ||(dev->gyro_cfg.power == BMI160_GYRO_FASTSTARTUP_MODE))
    // {
    //     if (dev->gyro_cfg.power != dev->prev_gyro_cfg.power)
    //     {
            /* Write gyro power */
            rslt = reg->BMISetRegs(BMI160_COMMAND_REG_ADDR, &this->_setting.gyroConfig.power, 1);
            if (cachedPower == BMI160_GYRO_SUSPEND_MODE)
            {
                /* Delay of 80 ms - datasheet Table 24 */
                reg->delay(BMI160_GYRO_DELAY_MS);
            }
            else if ((dev->prev_gyro_cfg.power == BMI160_GYRO_FASTSTARTUP_MODE) &&(dev->gyro_cfg.power == BMI160_GYRO_NORMAL_MODE)){
                /* This delay is required for transition from
                 * fast-startup mode to normal mode - datasheet Table 3 */
                reg->delay(10);
            }
            // else
            // {
            //     /* do nothing */
            // }

            cachedPower = this->_setting.gyroConfig.power;
        // }
    // }
    // else
    // {
    //     rslt = BMI160_E_INVALID_CONFIG;
    // }

    return rslt;

}




