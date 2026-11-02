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

int8_t BMISensor::_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){
    if (this->busReadAction){
        this->busReadAction(dev_addr,reg_addr,data,len);
    }

}

int8_t BMISensor::_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){
    if (busWriteAction){
        busWriteAction(dev_addr,reg_addr,read_data,len);
    }

}

void BMISensor:: delay(uint32_t ms){
    usleep(mx*1000);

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
            rslt = _BMIGetRegs(BMI160_CHIP_ID_ADDR, &this->_setting.chipId, 1);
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
        
      
        busReadAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){ return this->i2c->linuxI2CRead(dev_addr, reg_addr,data, len);};
        busWriteAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){ return this->i2c->linuxI2CWrite(dev_addr,reg_addr, read_data, len);};
    }
    else if  (this->_setting.interface == SPI){
        this->_setting.id = BMI160_SPI_INTF;

        this->spi = new SPIBus();
        busReadAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){return this->spi->linuxSPIRead(dev_addr,reg_addr,data,len);};
        busWriteAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){return this->spi->linuxSPIWrite(dev_addr,reg_addr,read_data,len);};

        rslt = _BMIGetRegs(BMI160_SPI_COMM_TEST_ADDR, &data, 1);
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
StatusType BMISensor::_BMISetRegs(uint8_t reg_addr, uint8_t *data, uint16_t len){

    StatusType rslt = BMI160_OK;
    uint8_t count = 0;

    if (len == 0)
    {
        rslt = BMI160_E_READ_WRITE_LENGTH_INVALID;
    }
    else
    {
        /* Configuring reg_addr for SPI Interface */
        if (this->_setting.interface== BMI160_SPI_INTF)
        {
            reg_addr = (reg_addr & BMI160_SPI_WR_MASK);
        }
        if ((this->_setting.prev_accel_cfg.power == BMI160_ACCEL_NORMAL_MODE) ||(this->_setting.prev_gyro_cfg.power == BMI160_GYRO_NORMAL_MODE))
        {
            rslt = _write(dev->id, reg_addr, data, len);
            /* Kindly refer bmi160 data sheet section 3.2.4 */
            dev->delay_ms(1);
        }
        else
        {
            /*Burst write is not allowed in
             * suspend & low power mode */
            for (; count < len; count++)
            {
                rslt = _write(this->_setting.id, reg_addr, &data[count], 1);
                reg_addr++;
                /* Kindly refer bmi160 data sheet section 3.2.4 */
                dev->delay_ms(1);
            }
        }

        if (rslt != BMI160_OK)
        {
            rslt = BMI160_E_COM_FAIL;
        }
    }

    return rslt;

}

StatusType BMISensor::_BMIGetRegs(uint8_t reg_addr, uint8_t *data, uint16_t len){
    StatusType rslt = BMI160_OK;
    if (len == 0)
    {
        rslt = BMI160_E_READ_WRITE_LENGTH_INVALID;
        return rslt;
    }
 
        /* Configuring reg_addr for SPI Interface */
    if (this->_setting.interface == SPI)
    {
        reg_addr = (reg_addr | BMI160_SPI_RD_MASK);
    }

    rslt = _read(this->_setting.id, reg_addr, data, len);
   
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
            rslt = _BMISetRegs(BMI160_COMMAND_REG_ADDR, &this->_setting.gyroConfig.power, 1);
            if (cachedPower == BMI160_GYRO_SUSPEND_MODE)
            {
                /* Delay of 80 ms - datasheet Table 24 */
                dev->delay_ms(BMI160_GYRO_DELAY_MS);
            }
            else if ((dev->prev_gyro_cfg.power == BMI160_GYRO_FASTSTARTUP_MODE) &&
                     (dev->gyro_cfg.power == BMI160_GYRO_NORMAL_MODE))
            {
                /* This delay is required for transition from
                 * fast-startup mode to normal mode - datasheet Table 3 */
                dev->delay_ms(10);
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




