#include "include/sensorAPI/Core.hpp"
#include "include/sensorAPI/bufferDefinition.h"
#include "include/sensorAPI/SettingDefinition.h"

Register::Register(Setting* setting):
_setting(setting)
{

};
FIFOHandling::FIFOHandling(Register * reg):
reg(reg)
{

};
IntEvent::IntEvent(Register* reg):
reg(reg)
{

};


// ------------REgister buffer operations-----------

StatusType Register::setCallback(_write write, _read read){

    // busReadAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){ return read(dev_addr, reg_addr,data, len);};
    // busWriteAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){ return this->i2c->linuxI2CWrite(dev_addr,reg_addr, read_data, len);};
    
    if (!write || !read) return BMI160_E_NULL_PTR;   // works for function pointers and std::function
    busWriteAction = std::move(write);
    busReadAction  = std::move(read);
    
    return BMI160_OK;

}

StatusType Register::BMIGetRegs(uint8_t reg_addr, uint8_t *data, uint16_t len){
    StatusType rslt = BMI160_OK;
    uint8_t count = 0;

    if (len == 0)
    {
        rslt = BMI160_E_READ_WRITE_LENGTH_INVALID;
    }
    else
    {
        /* Configuring reg_addr for SPI Interface */
        if (this->_setting->interface== BMI160_SPI_INTF)
        {
            reg_addr = (reg_addr & BMI160_SPI_WR_MASK);
        }
        if ((this->_setting->prev_accel_cfg->power == BMI160_ACCEL_NORMAL_MODE) ||(this->_setting->prev_gyro_cfg->power == BMI160_GYRO_NORMAL_MODE))
        {
            rslt = write(this->_setting->id, reg_addr, data, len);
            /* Kindly refer bmi160 data sheet section 3.2.4 */
            delay(1);
        }
        else
        {
            /*Burst write is not allowed in
             * suspend & low power mode */
            for (; count < len; count++)
            {
                rslt = write(this->_setting->id, reg_addr, &data[count], 1);
                reg_addr++;
                /* Kindly refer bmi160 data sheet section 3.2.4 */
                delay(1);
            }
        }

        if (rslt != BMI160_OK)
        {
            rslt = BMI160_E_COM_FAIL;
        }
    }

    return rslt;

}

StatusType Register::BMISetRegs(uint8_t reg_addr, uint8_t *data, uint16_t len){
    StatusType rslt = BMI160_OK;
    if (len == 0)
    {
        rslt = BMI160_E_READ_WRITE_LENGTH_INVALID;
        return rslt;
    }
 
        /* Configuring reg_addr for SPI Interface */
    if (this->_setting->interface == SPI)
    {
        reg_addr = (reg_addr | BMI160_SPI_RD_MASK);
    }

    rslt = read(this->_setting->id, reg_addr, data, len);
   
    return rslt;


}

StatusType Register:: read(uint8_t dev_addr, uint8_t reg_addr, uint8_t* data, uint16_t len){
    StatusType rslt;
    if (this->busReadAction){
       rslt  =    this->busReadAction(dev_addr,reg_addr,data,len);
    }
    return rslt;
}

StatusType Register ::write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){
    StatusType rslt;
    if (busWriteAction){
        rslt =busWriteAction(dev_addr,reg_addr,read_data,len);
    }
    return rslt;
}

void Register::delay(uint32_t ms){
    usleep(mx*1000);
}


StatusType IntEvent :: MapFeatureInterrupt(const EventMap& m, Route route ){
    
    const bool isINT1 = (route == Route::Int1 || route == Route::Both);
    const bool isINT2 = (route == Route::Int2 || route == Route::Both);

    uint8_t d[3];
    reg->BMIGetRegs(INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, d, 3);

    auto apply = [&](uint8_t r, uint8_t mask, bool on) {
        uint8_t& b = d[r -INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR];
        b = on ? (b | mask) : (b & ~mask);
    };
    apply(m.reg1, m.mask1, isINT1);                 // clears the bit when the event is not routed there
    apply(m.reg2, m.mask2, isINT2);

    reg->BMISetRegs(INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, d, 3);
}
