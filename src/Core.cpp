#include "include/sensorAPI/Core.hpp"
#include "include/sensorAPI/bufferDefinition.h"
#include "include/sensorAPI/SettingDefinition.h"


#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <linux/i2c-dev.h>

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


Interrupt::Interrupt(Register* reg):
reg(reg)
{

};
NoMotion::NoMotion(Register* reg):
reg(reg),
Interrupt(reg)
{

};

BaseDescriptor::BaseDescriptor(uint8_t enableReg, uint8_t enableMask, event::des::RegBit map1, event::des::RegBit map2,uint8_t enablePos):
enableReg(enableReg),
enableMask(enableMask),
map1(map1),
map2(map2),
enablePos(enablePos)
{
    
};

PositionDescriptor::PositionDescriptor(uint8_t enableReg, uint8_t enableMask, event::des::RegBit map1, event::des::RegBit map2,uint8_t enablePos, uint8_t source, uint8_t sourcePos):

BaseDescriptor(enableReg,enableMask,map1, map2,enablePos),
source(source),
sourcePos(sourcePos)

{

};


// ------------REgister buffer operations-----------

StatusType Register::setCallback(_write write, _read read){ // setting callback for writing and reading from chip

    // busReadAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){ return read(dev_addr, reg_addr,data, len);};
    // busWriteAction = [this](uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len){ return this->i2c->linuxI2CWrite(dev_addr,reg_addr, read_data, len);};
    
    if (!write || !read) return BMI160_E_NULL_PTR;   // works for function pointers and std::function
    busWriteAction = std::move(write);
    busReadAction  = std::move(read);
    
    return BMI160_OK;

}

StatusType Register::BMIGetRegs(uint8_t reg_addr, uint8_t *data, uint16_t len){ // reading from buffer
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

StatusType Register::BMISetRegs(uint8_t reg_addr, uint8_t *data, uint16_t len){ // writing to buffer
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

//------- INT provider ---------

void IntMediator::setContext(){
    if (this->_handler == nullptr) _handler = new IntSettingHandler();
    if (this->_pins== nullptr) _pins = new INTPinConfiguration();
}

IntSettingHandler * IntMediator::getHandler (){
    return this->_handler;
}

INTPinConfiguration * IntMediator::getPins(){
    return this->_pins;
}



//  ------Shared API for each interrupt--------

StatusType IntEvent::configureInt(Interrupt event,Route route ){

    return event.configureInt(route);

}

StatusType IntEvent::configureDataReady(INTPin pin){


}



StatusType Interrupt :: _mapFeatureInterrupt(BaseDescriptor* m, Route route ){
    
    const bool isINT1 = (route == Route::Int1 || route == Route::Both);
    const bool isINT2 = (route == Route::Int2 || route == Route::Both);

    uint8_t d[3];
    StatusType rslt=reg->BMIGetRegs(INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, d, 3);
    if (rslt != BMI160_OK)
        return rslt;

    INTAdress::apply(m->map1.reg, m->map1.mask, isINT1);  // clears the bit when the event is not routed there
    INTAdress::apply(m->map2.reg, m->map2.mask, isINT2);

    rslt=reg->BMISetRegs(INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, d, 3);
    return rslt;
}


//---- default implentation by abstract class-----

uint8_t Interrupt::_maskOperator(BaseDescriptor* des){
    return ((1 << des->enablePos) & des->enableMask);
}



StatusType Interrupt::configureInt(Route route){ // default configuration for interrupt
    namespace d = event::des;
    PositionDescriptor * des = this->_describe();
    StatusType rslt =this->_enableEvent(des);
    if (rslt != BMI160_OK) return rslt;
    rslt=this->_mapFeatureInterrupt(des,route);
    if (rslt != BMI160_OK) return rslt;
    rslt = this->_setSource(des);
    if (rslt != BMI160_OK) return rslt;
    rslt = this->_setDuration(des);
    // Register * r = new Register();
    // IntEvent* e = new IntEvent(r);
    // e->configureInt( NoMotion(r),Route::Both);

    return rslt;

}

StatusType Interrupt::_enableEvent(BaseDescriptor* des){

    StatusType rslt;
    uint8_t data = 0;
    uint8_t temp = 0;


    rslt = reg->BMIGetRegs(des->enableReg, &data, 1);
    if (rslt == BMI160_OK)
    {
        temp = data & ~des->enableMask;
      
        data = temp | this->_maskOperator(des);

      
        rslt = reg->BMISetRegs(des->enableReg, &data, 1);
    }

    return rslt;


}

StatusType Interrupt::_setSource(PositionDescriptor * des){
    
    StatusType rslt;
    uint8_t data = 0;
    uint8_t temp = 0;


    rslt = reg->BMIGetRegs(des->enableReg, &data, 1);
    if (rslt == BMI160_OK)
    {
        temp = data & ~des->source;
      
        data = temp | ((0 << des->sourcePos) & des->source);

      
        rslt = reg->BMISetRegs(des->enableReg, &data, 1);
    }

    return rslt;

 
}


StatusType Interrupt::_setDuration(PositionDescriptor * des){

}
 // ------Descripiting each interrupt ---------

BaseDescriptor*  DataReady ::_describe(){

    return new BaseDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_1_ADDR,
        INTAdress::enable::intEn1::BMI160_DATA_RDY_INT_EN_MASK,
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT1_DATA_READY_MASK},
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT2_DATA_READY_MASK},
        INTAdress::pos::dataReadyEnable
    );

}

BaseDescriptor*  NoMotion::_describe(){
    event::des::RegBit mask1 ={INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR,INTAdress::mask::BMI160_INT1_NO_MOTION_MASK};
    event::des::RegBit mask2 ={INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR,INTAdress::mask::BMI160_INT2_NO_MOTION_MASK};

    const uint8_t axes = (this->currentEvent.x ? INTAdress::enable::dim::BMI160_X_INT_EN_MASK : 0)
            | (this->currentEvent.y ? INTAdress::enable::dim::BMI160_Y_INT_EN_MASK : 0)
            | (this->currentEvent.z ? INTAdress::enable::dim::BMI160_Z_INT_EN_MASK : 0);

    return new PositionDescriptor (INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR,
            axes,
            mask1,
            mask2,
            INTAdress::intDataReg::BMI160_MOTION_SRC_INT_MASK,
            INTAdress::pos::noDataEnable,
            INTAdress::pos::motionsSource

    );
}

BaseDescriptor* SigMotion::_describe(){
    event::des::RegBit mask1 ={INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR,INTAdress::mask::BMI160_INT1_NO_MOTION_MASK};
    event::des::RegBit mask2 ={INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR,INTAdress::mask::BMI160_INT2_NO_MOTION_MASK};


    return new PositionDescriptor (INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR, 
        INTAdress::enable::intEn0::BMI160_SIG_MOTION_INT_EN_MASK,
            mask1,
            mask2,
            INTAdress::intDataReg::BMI160_MOTION_SRC_INT_MASK,
            INTAdress::pos::noDataEnable,
            INTAdress::pos::motionsSource

    );


}

BaseDescriptor* AnyMotion::_describe(){

    event::des::RegBit mask1 ={INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR,INTAdress::mask::BMI160_INT1_NO_MOTION_MASK};
    event::des::RegBit mask2 ={INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR,INTAdress::mask::BMI160_INT2_NO_MOTION_MASK};

    const uint8_t axes = (this->currentEvent.x ? INTAdress::enable::dim::BMI160_X_INT_EN_MASK : 0)
            | (this->currentEvent.y ? INTAdress::enable::dim::BMI160_Y_INT_EN_MASK : 0)
            | (this->currentEvent.z ? INTAdress::enable::dim::BMI160_Z_INT_EN_MASK : 0);

    return new PositionDescriptor( INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR, 
            axes,
            mask1,
            mask2,
            INTAdress::intDataReg::BMI160_MOTION_SRC_INT_MASK,
            INTAdress::pos::noDataEnable,
            INTAdress::pos::motionsSource

    );

}

event::des::Descriptor  StepDetect(Route route){
 return {{INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR, INTAdress::enable::intEn2::BMI160_STEP_DETECT_INT_EN_MASK},
        {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_LOW_STEP_DETECT_MASK},
        {INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_LOW_STEP_DETECT_MASK}};

}

//  ------- Setting functions for specific events ---------


StatusType DataReady::configureInt(Route route){
    

    BaseDescriptor *des = this->_describe();
    StatusType rslt = this->_enableEvent(des);

    if (rslt != BMI160_OK) return rslt;
    rslt = mediator.getPins()->setIntSignal(route);
    if (rslt != BMI160_OK) return rslt;
    rslt = _mapHardwareInterrupt(des, route);

    return rslt;

}

StatusType DataReady::_mapHardwareInterrupt(BaseDescriptor * des, Route route){
   
    uint8_t data = 0;
    uint8_t temp = 0;

    StatusType rslt = reg->BMIGetRegs(des->map1.reg, &data, 1);
    if (rslt == BMI160_OK)
    {
        temp = data & ~des->map2.mask;
        temp = temp & ~des->map1.mask;
        switch (route)
        {
            case Route::None:
                data = temp;
                break;
            case Route::Int1:
                data = temp | des->map1.mask;
                break;
            case Route::Int2:
                data = temp | des->map2.mask;
                break;
            case Route::Both:
                data = temp | des->map2.mask;
                data = data | des->map1.mask;
                break;
            default:
                return BMI160_E_OUT_OF_RANGE;
        }
        rslt = reg->BMISetRegs(des->map1.reg, &data, 1);
        
    }

    return rslt;

}


StatusType NoMotion::_enableEvent(BaseDescriptor* des){
   
    uint8_t data = 0;

 
   StatusType rslt = reg->BMIGetRegs(des->enableReg, &data, 1);

    if (rslt == BMI160_OK)
    {
     
        data = (data & ~INTAdress::enable::dim::NO_MOTION_AXES_MASK) | des->enableMask;
       
        rslt = reg->BMISetRegs(des->enableReg, &data, 1);
    }

    return rslt;
}

StatusType NoMotion::_setDuration(PositionDescriptor * des){
   
    uint8_t data = 0;
    uint8_t temp = 0;
    uint8_t temp_1 = 0;
    uint8_t data_array[2] = { 0 };

    /* Configuring INT_MOTION register */
    uint8_t reg_addr = INTAdress::interruptAdress::BMI160_INT_MOTION_0_ADDR;
    StatusType rslt = reg->BMIGetRegs(reg_addr, &data, 1);
    if (rslt == BMI160_OK)
    {
        temp = data & ~INTAdress::intDataPos::BMI160_NO_MOTION_INT_DUR_MASK;

        /* Adding no_motion duration */
        data = temp | ((currentEvent.duration << 2) &INTAdress::intDataPos::BMI160_NO_MOTION_INT_DUR_MASK);

        /* Write data to NO_MOTION 0 address */
        rslt = reg->BMISetRegs(reg_addr, &data, 1);
        if (rslt == BMI160_OK)
        {
            reg_addr = INTAdress::interruptAdress::BMI160_INT_MOTION_3_ADDR;
            rslt = reg->BMIGetRegs(reg_addr, &data, 1);
            if (rslt == BMI160_OK)
            {
                temp = data & ~INTAdress::intDataPos::BMI160_NO_MOTION_SEL_BIT_MASK;

                /* Adding no_motion_sel bit */
                temp_1 = (currentEvent.mode & INTAdress::intDataPos::BMI160_NO_MOTION_SEL_BIT_MASK);
                data = (temp | temp_1);
                data_array[1] = data;

                /* Adding no motion threshold */
                data_array[0] = currentEvent.threshold;
                reg_addr = INTAdress::interruptAdress::BMI160_INT_MOTION_2_ADDR;

                /* writing data to INT_MOTION 2 and INT_MOTION 3
                 * address simultaneously */
                rslt = reg->BMISetRegs(reg_addr, data_array, 2);
            }
        }
    }

    return rslt;

}

uint8_t SigMotion::_maskOperator(BaseDescriptor *des ){
    return (7 & des->enableMask);
}

StatusType SigMotion::_setDuration(PositionDescriptor* des){

}

StatusType StepDetect::configureInt(Route route ){
    
    BaseDescriptor* des = this->_describe();
    StatusType rslt =this->_enableEvent(des);
    if (rslt != BMI160_OK) return rslt;
    rslt = _setMode(des);

    return rslt;

}

StatusType StepDetect::_setMode(BaseDescriptor * des){
    StatusType rslt;
    uint8_t temp = 0;
    uint8_t data_array[2] = { 0 };

    switch (this->currentEvent.mode){
        case StepModes::Normal:
            data_array[0] = 0x15;
            data_array[1] = 0x03;
            break;
        case StepModes::Sensitive:
            data_array[0] = 0x2D;
            data_array[1] = 0x00;
            break;
        case StepModes::Robust:
            data_array[0] = 0x1D;
            data_array[1] = 0x07;
            break;
        case StepModes::UserDefine:
            rslt = reg->BMIGetRegs(BMI160_INT_STEP_CONFIG_0_ADDR, &data_array[0], 2, dev);
            if (rslt == BMI160_OK)
            {
                temp = data_array[0] & ~BMI160_STEP_DETECT_MIN_THRES_MASK;

                /* Adding min_threshold */
                data_array[0] = temp | ((step_detect_int_cfg->min_threshold << 3) & BMI160_STEP_DETECT_MIN_THRES_MASK);
                temp = data_array[0] & ~BMI160_STEP_DETECT_STEPTIME_MIN_MASK;

                /* Adding steptime_min */
                data_array[0] = temp | ((step_detect_int_cfg->steptime_min) & BMI160_STEP_DETECT_STEPTIME_MIN_MASK);
                temp = data_array[1] & ~BMI160_STEP_MIN_BUF_MASK;

                /* Adding steptime_min */
                data_array[1] = temp | ((step_detect_int_cfg->step_min_buf) & BMI160_STEP_MIN_BUF_MASK);
         }

    }

    rslt = reg->BMISetRegs(BMI160_INT_STEP_CONFIG_0_ADDR, data_array, 2);

    return rslt;

}

//-------Pin Setting for Interrupts --------

StatusType INTPinConfiguration:: _configIntOut(Route route){// set pin behaviour
  
    uint8_t temp = 0;
    uint8_t data = 0;

    /* Configuration of output interrupt signals on pins INT1 and INT2 are
     * done in BMI160_INT_OUT_CTRL_ADDR register*/
   StatusType rslt = reg->BMIGetRegs(INTAdress::interruptAdress::BMI160_INT_OUT_CTRL_ADDR, &data, 1);
    if (rslt != BMI160_OK)
    return rslt;
    
    if (route == Route::Int1 || route == Route::Both){
        data = static_cast<uint8_t>((data & ~_allBits(INTAdress::kInt1)) | _pinBits(INTAdress::kInt1, *_intConfig));

    }
        if (route== Route::Both||route==Route::Int2){
        data = static_cast<uint8_t>((data & ~_allBits(INTAdress::kInt2)) | _pinBits(INTAdress::kInt2, *_intConfig));
    }

    rslt = reg->BMIGetRegs(INTAdress::interruptAdress::BMI160_INT_OUT_CTRL_ADDR, &data, 1);
    return rslt;

}

uint8_t INTPinConfiguration::  _allBits(const INTAdress::PinMasks& m) 
{ 
    return m.out_en | m.mode | m.type | m.edge; 
}

uint8_t INTPinConfiguration:: _pinBits(const INTAdress::PinMasks& m, const event::INTPinConfig& c) { // aply settings to pin 
    uint8_t bits = m.out_en;                                  // an interrupt pin is always an output
    if (c.drive    == Drive::OpenDrain)     bits |= m.mode;
    if (c.polarity == Polarity::ActiveHigh) bits |= m.type;
    if (c.trigger  == Trigger::Edge)        bits |= m.edge;
    return bits;
}

StatusType INTPinConfiguration::_configLatch(){// setting how long an interrupt stays asserted
    uint8_t data = 0;
    StatusType rslt = reg->BMIGetRegs(INTAdress::interruptAdress::BMI160_INT_LATCH_ADDR, &data, 1);
    if (rslt != BMI160_OK) return rslt;

    data = static_cast<uint8_t>((data & ~INTAdress::latch::BMI160_INT_LATCH_MASK)
    | (static_cast<uint8_t>(_intConfig->latch) & INTAdress::latch::BMI160_INT_LATCH_MASK));

    return reg->BMISetRegs(INTAdress::interruptAdress::BMI160_INT_LATCH_ADDR, &data, 1);
}

StatusType INTPinConfiguration::setIntSignal(Route route){

    StatusType rslt = _configIntOut(route);
    if (rslt != BMI160_OK)
    return rslt;

    rslt = _configLatch();

    return rslt;

}