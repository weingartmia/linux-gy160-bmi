#include "sensorAPI/Core.hpp"
#include "sensorAPI/bufferDefinition.h"
#include "sensorAPI/SettingDefinition.h"



#include <unistd.h>


Register::Register(Setting* setting):
_setting(setting)
{

};

SensorStrategy::SensorStrategy(DataReady*r):
_reader(r),
reg(Register::getInstance())
{

};

BaseDescriptor::BaseDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1, RegBit map2,uint8_t enablePos, read::info read):
enableReg(enableReg),
enableMask(enableMask),
map1(map1),
map2(map2),
enablePos(enablePos),
read(read)
{
    
};


PositionDescriptor::PositionDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1, RegBit map2,uint8_t enablePos,read::info read, uint8_t source, uint8_t sourcePos):
source(source),
sourcePos(sourcePos),
BaseDescriptor(enableReg,enableMask,map1, map2,enablePos,read)
{

};

FIFOHandling::FIFOHandling(FIFOWatermark * wm,FIFOFull * fl, bool isGyro):
_watermark(wm),
_full(fl),
_isGyro(isGyro),
reg(Register::getInstance())
{

};
        
 



// ------------REgister buffer operations-----------
void Register::makeInstance(Setting* setting){
    _instance = new Register(setting);

}
Register * Register::getInstance(){
    return _instance;
}

StatusType Register::BMIGetRegs(uint8_t reg_addr, uint8_t *data, uint16_t len){ // reading from buffer
    StatusType rslt = BMI160_OK;
    uint8_t count = 0;

    if (len == 0) return BMI160_E_READ_WRITE_LENGTH_INVALID;
    
    
    
        /* Configuring reg_addr for SPI Interface */
    if (_setting->interface== BMI160_SPI_INTF) reg_addr = (reg_addr & BMI160_SPI_WR_MASK);
        
    if ((_setting->accelConfig.power == Accel::powerMode::BMI160_ACCEL_NORMAL_MODE) ||(_setting->gyroConfig.power == Gyro::powerMode::BMI160_GYRO_NORMAL_MODE)){
            rslt = _bus->linuxWrite( reg_addr, data, len);
            /* Kindly refer bmi160 data sheet section 3.2.4 */
            delay(1);
    }
    else{
            /*Burst write is not allowed in
             * suspend & low power mode */
            for (; count < len; count++)
            {
                rslt = _bus->linuxWrite( reg_addr, &data[count], 1);
                reg_addr++;
                /* Kindly refer bmi160 data sheet section 3.2.4 */
                delay(1);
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
    if (_setting->interface == SPI)
    {
        reg_addr = (reg_addr | BMI160_SPI_RD_MASK);
    }

    rslt = _bus->linuxRead( reg_addr, data, len);
   
    return rslt;


}


void Register::delay(uint32_t ms){
    usleep(ms*1000);
}

StatusType I2CBus::linuxWrite( uint8_t reg, uint8_t *data, uint16_t len){
    if (!data || len == 0) return BMI160_E_NULL_PTR;
        if (_fd < 0) return BMI160_E_COM_FAIL;

        std::vector<uint8_t> buf(1 + len);
        buf[0] = reg;
        std::memcpy(buf.data() + 1, data, len);

        i2c_msg msg = {};
        msg.addr  = _addres;
        msg.flags = 0;
        msg.len   = static_cast<uint16_t>(buf.size());
        msg.buf   = buf.data();

        i2c_rdwr_ioctl_data txn{};
        txn.msgs  = &msg;
        txn.nmsgs = 1;

        return (::ioctl(_fd, I2C_RDWR, &txn) == 1) ? BMI160_OK : BMI160_E_COM_FAIL;
}

StatusType I2CBus ::linuxRead(uint8_t reg, uint8_t* data, uint16_t len){
        if (!data || len == 0) return BMI160_E_NULL_PTR;
        if (_fd < 0) return BMI160_E_COM_FAIL;

        i2c_msg msgs[2] = {};
        msgs[0].addr  = _addres;
        msgs[0].flags = 0;                  // write: the register address
        msgs[0].len   = 1;
        msgs[0].buf   = &reg;

        msgs[1].addr  = _addres;
        msgs[1].flags = I2C_M_RD;           // read: the data
        msgs[1].len   = len;
        msgs[1].buf   = data;

        i2c_rdwr_ioctl_data txn{};
        txn.msgs  = msgs;
        txn.nmsgs = 2;

        return (::ioctl(_fd, I2C_RDWR, &txn) == 2) ? BMI160_OK : BMI160_E_COM_FAIL;
}

StatusType RegWriter::flush(){
        Register * reg = Register::getInstance();

        std::sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.adress < b.adress; });
        size_t i = 0;
        while (i < items.size()) {

            const uint8_t first = items[i].adress;
            uint8_t last = first;
            size_t j = i;

            while (j < items.size() && items[j].adress <= last + 1) last = items[j++].adress;   // continuous run

            const uint8_t n = last - first + 1;
            if (n > 4) return BMI160_E_OUT_OF_RANGE;
            uint8_t buf[4] = {};

            StatusType r = reg->BMIGetRegs(first, buf, n);          // one read for the run
            if (r != BMI160_OK) return r;

            for (; i < j; ++i)
                buf[items[i].adress - first] = helper::setField(buf[items[i].adress - first],
                                                items[i].mask, __builtin_ctz(items[i].mask), items[i].value);

            r = reg->BMISetRegs(first, buf, n);                     // one write for the run
            if (r != BMI160_OK) return r;

            
        }
        items.clear();
   
        return BMI160_OK;
}


// -------Sensor gyro/accel implementation------

SensorData* SensorStrategy::read(){
   if (_reader->fired) _readData(_cachedData);
   return _cachedData;

}

StatusType SensorStrategy :: _setConfig(uint8_t configAdress, uint8_t rangeAdress){
    
    uint8_t data[2] = { 0 };

    StatusType rslt = _prepareBuffer(data, configAdress);
    if (rslt != BMI160_OK) return rslt;
    
        /* Write output data rate and bandwidth */
    rslt = reg->BMIGetRegs(configAdress, &data[0], 1);
    if (rslt == BMI160_OK) return rslt;
                 /* Write range */
    rslt = reg->BMIGetRegs(rangeAdress, &data[1], 1);
          

    return rslt;
}

constexpr uint8_t maskPos(uint8_t mask){
    return mask ? static_cast<uint8_t>(__builtin_ctz(mask)) : 0; }

    StatusType SensorStrategy::_processBitSetting(uint8_t *data, const uint8_t mask, const uint8_t threshold, uint8_t settingsValue){
 
    if (settingsValue <= threshold)
    {
        *data = helper::setField(*data, mask, maskPos(mask), settingsValue);
        return BMI160_OK;             
    }

        return  BMI160_E_OUT_OF_RANGE;
}

StatusType SensorStrategy ::_readBufferData(SensorData* out, const int16_t size, uint8_t adress ){
    std::vector<uint8_t> dataArray(size);

    int16_t len = (_config->readTime)? size:6;
 
    StatusType rslt = reg->BMIGetRegs(adress, dataArray.data(), len);
    if (rslt != BMI160_OK) return rslt;
    
    out->x = static_cast<int16_t>((dataArray[1] << 8) | dataArray[0]); // x axis data
    out->y = static_cast<int16_t>((dataArray[3] << 8) | dataArray[2]); // y axis data
    out->z = static_cast<int16_t>((dataArray[5] << 8) | dataArray[4]); // z axis data

    out->sensorTime = (_config->readTime)
        ? (static_cast<uint32_t>(dataArray[6])
         | static_cast<uint32_t>(dataArray[7]) << 8
         | static_cast<uint32_t>(dataArray[8]) << 16)
        : 0;
           
    return rslt;

}

StatusType AccelStrategy::_prepareBuffer(uint8_t * data,uint8_t adress){
   StatusType rslt = reg->BMIGetRegs(adress, data, 2);
    if (rslt != BMI160_OK)
        return rslt;
        rslt = _processBitSetting(&data[0],Accel::mask::BMI160_ACCEL_ODR_MASK,Accel::dataRate::BMI160_ACCEL_ODR_1600HZ, _config->outputDataRate);
        if (rslt != BMI160_OK)
            return rslt;
       
        rslt = _processBitSetting(&data[0],Accel::mask::BMI160_ACCEL_RANGE_MASK,Accel::range::BMI160_ACCEL_RANGE_16G, _config->range);
        if (rslt != BMI160_OK)
            return rslt;    
        return _processBitSetting(&data[1],Accel::mask::BMI160_ACCEL_BW_MASK,Accel::bandWidth::BMI160_ACCEL_BW_RES_AVG128, _config->bandwidth);
         
        
}

StatusType AccelStrategy::_processUnderSampling(uint8_t * data){
  
    uint8_t preFilter[2] = { 0 };

    uint8_t disable = (_config->power == Accel::powerMode::BMI160_ACCEL_LOWPOWER_MODE ) ? 1:0;

    StatusType rslt = reg->BMIGetRegs(Accel::reg::BMI160_ACCEL_CONFIG_ADDR, data, disable);

    if (rslt != BMI160_OK) return rslt;
 
    *data = helper::setField(*data,Accel::mask::BMI160_ACCEL_UNDERSAMPLING_MASK,7,1);

    rslt = reg->BMISetRegs(Accel::reg::BMI160_ACCEL_CONFIG_ADDR, data, 1);
    if (rslt != BMI160_OK) return rslt;

   if (_config->power == Accel::powerMode::BMI160_ACCEL_LOWPOWER_MODE) return reg->BMISetRegs(INTAdress::interruptAdress::BMI160_INT_DATA_0_ADDR, preFilter, 2); // setting pre-filter for low power mode


    return rslt;
}
StatusType AccelStrategy::_setPower(){
   
    uint8_t data = 0;
   

    StatusType rslt = _processUnderSampling(&data);
    if (rslt != BMI160_OK) return rslt;
            
    // Write accel power 
    rslt = reg->BMISetRegs(BMI160_COMMAND_REG_ADDR, &_config->power, 1);

                //  Add delay of 3.8 ms - refer data sheet table 24
    if (_cachedPower == Accel::powerMode::BMI160_ACCEL_SUSPEND_MODE) reg->delay(BMI160_ACCEL_DELAY_MS);

    _cachedPower= _config->power;
            
    return rslt;
    
}

StatusType AccelStrategy::init(Setting * setting){
    _config =&setting->accelConfig;
 
    uint8_t data[2] ={0};
    StatusType rslt=_prepareBuffer(data,Accel::reg::BMI160_ACCEL_CONFIG_ADDR);
    if (rslt != BMI160_OK) return rslt;
    rslt = reg->BMISetRegs(Accel::reg::BMI160_ACCEL_CONFIG_ADDR, data,2);
    return rslt;

}

StatusType AccelStrategy::_readData(SensorData* out){
    
  return _readBufferData(out,9,Accel::reg::BMI160_ACCEL_DATA_ADDR);
}


StatusType GyroStrategy::_prepareBuffer(uint8_t * data,uint8_t adress ){
    StatusType rslt = reg->BMIGetRegs(adress, data, 2);
    if (rslt != BMI160_OK)
        return rslt;


    rslt = _processBitSetting(&data[0],Gyro::mask::BMI160_GYRO_ODR_MASK,Gyro::dataRate::BMI160_GYRO_ODR_3200HZ, _config->outputDataRate);
    if (rslt != BMI160_OK)
        return rslt;
       
    rslt = _processBitSetting(&data[0],Gyro::mask::BMI160_GYRO_RANGE_MASK,Gyro::range::BMI160_GYRO_RANGE_125_DPS, _config->range);
    if (rslt != BMI160_OK)
        return rslt;    
    return _processBitSetting(&data[1],Gyro::mask::BMI160_GYRO_BW_MASK,Gyro::bandWidth::BMI160_GYRO_BW_NORMAL_MODE, _config->bandwidth);
         

}

StatusType GyroStrategy::_setPower(){ // write power mode for gyro
           StatusType rslt = reg->BMISetRegs(BMI160_COMMAND_REG_ADDR, &_config->power, 1);
            if (_cachedPower == Gyro::powerMode::BMI160_GYRO_SUSPEND_MODE)
            {
                // Delay of 80 ms - datasheet Table 24 
                reg->delay(BMI160_GYRO_DELAY_MS);
            }
            else if ((_cachedPower == Gyro::powerMode::BMI160_GYRO_FASTSTARTUP_MODE) &&(_config->power == Gyro::powerMode::BMI160_GYRO_NORMAL_MODE)){
                //  This delay is required for transition from
                //   fast-startup mode to normal mode - datasheet Table 3 
                reg->delay(10);
            }
   
            _cachedPower = _config->power;
 

    return rslt;

}
StatusType GyroStrategy ::init(Setting * setting){
    _config= &setting->gyroConfig;

    uint8_t data[2] ={0};
    StatusType rslt=_prepareBuffer(data,Gyro::reg::BMI160_GYRO_CONFIG_ADDR);
    if (rslt != BMI160_OK) return rslt;
    rslt = reg->BMISetRegs(Gyro::reg::BMI160_GYRO_CONFIG_ADDR, data,2);
    return rslt;

}

StatusType GyroStrategy::_readData(SensorData * out){
   
    return _readBufferData(out,15,Gyro::reg::BMI160_GYRO_DATA_ADDR);

}



//  ------Shared API for each interrupt--------
template<class Event>
Event* InterruptCreator<Event>::make(Route route){
    
    _prototype = new Event();
    _prototype->descibeIntPin(route);
    if ( _handler.control(_prototype->getPinInfo()) != h::OK) {
        delete _prototype;
        return BMI160_E_INVALID_INPUT;
    }
    _reader.updateStatusInt(_prototype->getDes().read);

    StatusType rslt=configureInt(route);

    if (rslt == BMI160_OK) _reader.attach(_prototype);
    
    return _prototype;
    
}

template<class instance>
StatusType AbstractInterruptFactory<instance>::mapFeatureInterrupt(BaseDescriptor* m, Route route){// map pins to interrupt event
  
    const bool isINT1 = (route == Route::Int1 || route == Route::Both);
    const bool isINT2 = (route == Route::Int2 || route == Route::Both);

    uint8_t d[3];
    StatusType rslt=reg->BMIGetRegs(INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, d, 3);
    if (rslt != BMI160_OK)
        return rslt;

    helper::apply(m->map1.reg, m->map1.mask, isINT1,d);  // clears the bit when the event is not routed there
    helper::apply(m->map2.reg, m->map2.mask, isINT2,d);

    rslt=reg->BMISetRegs(INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, d, 3);
    return rslt;

}

template <class instance>
StatusType AbstractInterruptFactory<instance>::enableEvent(BaseDescriptor* des, uint8_t d){

    StatusType rslt;
    uint8_t data = 0;
    
    rslt = reg->BMIGetRegs(des->enableReg, &data, 1);
    if (rslt == BMI160_OK){
      
        data = helper::setField(data,des->enableMask,0,d);
        rslt = reg->BMISetRegs(des->enableReg, &data, 1);
    }

    return rslt;

}


StatusType SystemInterruptFactory::mapHardwareInterrupt(BaseDescriptor * des, Route route){
   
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


StatusType PositionInterruptFactory::enableEvent(BaseDescriptor* des, uint8_t d){
   
    uint8_t data = 0;

 
   StatusType rslt = reg->BMIGetRegs(des->enableReg, &data, 1);

    if (rslt == BMI160_OK)
    {
     
        data = (data & ~INTAdress::enable::dim::MOTIONS_AXES_MASK) | des->enableMask;
       
        rslt = reg->BMISetRegs(des->enableReg, &data, 1);
    }

    return rslt;
}

StatusType PositionInterruptFactory::setSource(PositionDescriptor * des){
    
    StatusType rslt;
    uint8_t data = 0;
    // uint8_t temp = 0;

    rslt = reg->BMIGetRegs(des->enableReg, &data, 1);
    if (rslt == BMI160_OK)
    {
        data = helper::setField(data,des->source,des->sourcePos,0);
      
        rslt = reg->BMISetRegs(des->enableReg, &data, 1);
    }

    return rslt;

 
}



StatusType DataReadyCreator::configureInt(Route route ){
    SystemInterruptFactory * factory = SystemInterruptFactory::getInstance();
    BaseDescriptor * des = _prototype->getDes();
    factory->enableEvent(des, _maskOperator(des));
    _pins.setIntSignal(route);
   return factory->mapHardwareInterrupt(des, route);

}

void NoMotionCreator::writeReg(){
    event::NoMotion * e= _prototype->getSetting();

    _writer->add(INTAdress::intDataPos::BMI160_NO_MOTION_INT_DUR_MASK,INTAdress::interruptAdress::BMI160_INT_MOTION_0_ADDR, e->duration);
    _writer->add(0xFF,INTAdress::interruptAdress::BMI160_INT_MOTION_2_ADDR,e->threshold);
    _writer->add(INTAdress::intDataPos::BMI160_NO_MOTION_SEL_BIT_MASK,INTAdress::interruptAdress::BMI160_INT_MOTION_3_ADDR, e->mode);
 
}

StatusType NoMotionCreator::configureInt(Route route ){
    PositionInterruptFactory * factory = new PositionInterruptFactory();
    PositionDescriptor * des = _prototype->getDes();
    writeReg();
    
    _standartConfig(des,route,factory);
    factory->setSource(des);
   return _writer->flush(); // write no motion duration

}
void SigMotionCreator::writeReg(){
    event::SigMotion * e  = _prototype->getSetting();
    using namespace INTAdress;

    _writer->add(0xFF,                           interruptAdress::BMI160_INT_MOTION_1_ADDR, static_cast<uint8_t>(e->thresholdMG));  // raw 0..255, shared with any-motion
    _writer->add(BMI160_SIG_MOTION_SEL_MASK,     interruptAdress::BMI160_INT_MOTION_3_ADDR, 1);             // 0x02, 1 = significant motion
    _writer->add(BMI160_SIG_MOTION_SKIP_MASK,    interruptAdress::BMI160_INT_MOTION_3_ADDR, static_cast<uint8_t>(e->skip));       // 0x0C, 0..3
    _writer->add(BMI160_SIG_MOTION_PROOF_MASK,   interruptAdress::BMI160_INT_MOTION_3_ADDR, static_cast<uint8_t>(e->proof));      // 0x30, 0..3
}

StatusType SigMotionCreator::configureInt(Route route){
   PositionInterruptFactory * factory = PositionInterruptFactory::getInstance();
    SystemInterruptFactory * factorySys = SystemInterruptFactory::getInstance();

    PositionDescriptor * des= _prototype->getDes();
    writeReg();
    factorySys->enableEvent(des,_maskOperator(des));
    _pins.setIntSignal(route);
    factory->mapFeatureInterrupt(des,route);
    factory->setSource(des);
   
  return _writer->flush(); // set significant motion duration
}

StatusType AnyMotionCreator::configureInt(Route route){
    PositionInterruptFactory * factory = PositionInterruptFactory::getInstance();
    PositionDescriptor * des = _prototype->getDes();
    writeReg();
    _standartConfig(des, route, factory);
    factory->setSource(des);
   return  _writer->flush();

}

void AnyMotionCreator::writeReg(){
    event::AnyMotion * e =_prototype->getSetting();
    _writer->add(INTAdress::intDataPos::BMI160_SLOPE_INT_DUR_MASK, INTAdress::interruptAdress::BMI160_INT_MOTION_0_ADDR, e->duration);    // 0x03 in INT_MOTION_0
    _writer->add(0xFF,  INTAdress::interruptAdress::BMI160_INT_MOTION_0_ADDR + 1, e->threshold);   // INT_MOTION_1, whole byte

}

StatusType StepDetectCreator::configureInt(Route route){
   SystemInterruptFactory * factory = SystemInterruptFactory::getInstance();
   BaseDescriptor * des = _prototype->getDes();
   writeReg(); // set step detect parametres
   _standartConfig(des,route,factory); 
   return _writer->flush();// write step detect parametres

}

void StepDetectCreator::writeReg(){
    event::StepDetect * e = _prototype->getSetting();
    using namespace INTAdress;

   
    static constexpr event::StepPreset kStepPresets[3] = {
    {0x15, 0x03},   // Normal
    {0x2D, 0x00},   // Sensitive
    {0x1D, 0x07},   // Robust
    };

    if (e->mode != StepModes::UserDefine) {
        const event::StepPreset& p = kStepPresets[static_cast<uint8_t>(e->mode)];
        _writer->add(0xFF,mask::BMI160_INT_STEP_CONFIG_0_ADDR, p.conf0);   // whole byte
        _writer->add(0x07, mask::BMI160_INT_STEP_CONFIG_1_ADDR, p.conf1);   // buffer bits only
    } else {
        _writer->add(BMI160_STEP_DETECT_MIN_THRES_MASK,    mask::BMI160_INT_STEP_CONFIG_0_ADDR, e->minThreshold);
        _writer->add(BMI160_STEP_DETECT_STEPTIME_MIN_MASK, mask::BMI160_INT_STEP_CONFIG_0_ADDR, e->stepTimeMin);
        _writer->add(BMI160_STEP_MIN_BUF_MASK,            mask::BMI160_INT_STEP_CONFIG_1_ADDR, e->stepMinBuf);
    }
}

StatusType OrientCreator::configureInt(Route route){
    SystemInterruptFactory * factory=  SystemInterruptFactory::getInstance();
    BaseDescriptor * des= _prototype->getDes();
    writeReg();
    _standartConfig(des,route, factory);
    return _writer->flush();

}

void OrientCreator::writeReg(){
    event::Orientation * e = _prototype->getSetting();
  // INT_ORIENT_0
    _writer->add(BMI160_ORIENT_MODE_MASK,  INTAdress::interruptAdress::BMI160_INT_ORIENT_0_ADDR, e->mode);            // bits 1:0
    _writer->add(BMI160_ORIENT_BLOCK_MASK, INTAdress::interruptAdress::BMI160_INT_ORIENT_0_ADDR, e->blocking);        // bits 3:2
    _writer->add(BMI160_ORIENT_HYST_MASK,  INTAdress::interruptAdress::BMI160_INT_ORIENT_0_ADDR, e->hysteresisRaw);   // bits 7:4

    // INT_ORIENT_1
    _writer->add(BMI160_ORIENT_THETA_MASK, INTAdress::interruptAdress::BMI160_INT_ORIENT_1_ADDR, e->thetaRaw);        // bits 5:0
    _writer->add(BMI160_ORIENT_UD_ENABLE,  INTAdress::interruptAdress::BMI160_INT_ORIENT_1_ADDR, e->upDown);          // bit 6
    _writer->add(BMI160_AXES_EN_MASK,      INTAdress::interruptAdress::BMI160_INT_ORIENT_1_ADDR, e->axesExchange);    // bit 7


}

StatusType TapCreator::configureInt(Route route){
    PositionInterruptFactory * factory=  PositionInterruptFactory::getInstance();
    SystemInterruptFactory * factorySys = SystemInterruptFactory::getInstance();
    PositionDescriptor * des= _prototype->getDes();
    writeReg();
    factorySys->enableEvent(des,_maskOperator(des));
    _pins.setIntSignal(route);
    factory->mapFeatureInterrupt(des, route);
    factory->setSource(des);
    return _writer->flush(); // write tap params


}

void TapCreator::writeReg(){
    event::Tap * e = _prototype->getSetting();
    if( e->double_tap)
        _writer->add(BMI160_TAP_DUR_MASK,INTAdress::interruptAdress::BMI160_INT_TAP_0_ADDR, static_cast<uint8_t>(e->window));
    _writer->add(BMI160_TAP_SHOCK_DUR_MASK,INTAdress::interruptAdress::BMI160_INT_TAP_0_ADDR, static_cast<uint8_t>(e->shock));
    _writer->add(BMI160_TAP_THRES_MASK,INTAdress::interruptAdress::BMI160_INT_TAP_1_ADDR,e->thresholdMG);
    _writer->add(BMI160_TAP_QUIET_DUR_MASK,INTAdress::interruptAdress::BMI160_INT_TAP_0_ADDR,static_cast<uint8_t>(e->quiet));
  

}

StatusType FlatCreator::configureInt(Route route){
    SystemInterruptFactory * factory=  SystemInterruptFactory::getInstance();
    BaseDescriptor * des= _prototype->getDes();
    writeReg();
    _standartConfig(des,route, factory);
    return _writer->flush();

    
}
void FlatCreator::writeReg(){
    event::Flat * e = _prototype->getSetting();
    _writer->add(BMI160_FLAT_HOLD_TIME_MASK,INTAdress::interruptAdress::BMI160_INT_FLAT_0_ADDR,e->hold);
    _writer->add(BMI160_FLAT_HYST_MASK,INTAdress::interruptAdress::BMI160_INT_FLAT_0_ADDR,e->hysteresis_raw);
    _writer->add(BMI160_FLAT_THRES_MASK, INTAdress::interruptAdress::BMI160_INT_FLAT_1_ADDR, e->theta_raw);

}

StatusType LowGCreator ::configureInt(Route route){
    PositionInterruptFactory * factory=  PositionInterruptFactory::getInstance();
    SystemInterruptFactory * factorySys = SystemInterruptFactory::getInstance();
    PositionDescriptor * des= _prototype->getDes();
    writeReg();
    factorySys->enableEvent(des,_maskOperator(des));
    _pins.setIntSignal(route);
    factory->mapFeatureInterrupt(des, route);
    factory->setSource(des);
    return _writer->flush(); // write low g params and duration

}

void LowGCreator ::writeReg(){
    event::LowG * e = _prototype->getSetting();
    _writer->add(BMI160_LOW_G_HYST_MASK,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_2_ADDR,e->hysteresisRaw);
    _writer->add(BMI160_LOW_G_LOW_MODE_MASK,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_2_ADDR, e->allAxes);
    _writer->add(0xFF,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_0_ADDR, e->durationMs);
    _writer->add(0xFF,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_1_ADDR, e->thresholdMg);
}

StatusType HighGCreator::configureInt(Route route){
  PositionInterruptFactory * factory=  PositionInterruptFactory::getInstance();
  
    PositionDescriptor * des= _prototype->getDes();
    writeReg();
    factory->enableEvent(des,_maskOperator(des));
    _pins.setIntSignal(route);
    factory->mapFeatureInterrupt(des, route);
    factory->setSource(des);
   return _writer->flush(); // write high g params

}

void HighGCreator :: writeReg(){
    event::HighG * e = _prototype->getSetting();
    _writer->add(BMI160_HIGH_G_HYST_MASK,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_0_ADDR,e->hysteresisRaw );
    _writer->add(0xFF,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_1_ADDR,e->durationMs);
    _writer->add(0xFF,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_2_ADDR,e->thresholdMg);
}


StatusType FIFOFullCreator ::configureInt(Route route){
    SystemInterruptFactory * factory = SystemInterruptFactory::getInstance();
    BaseDescriptor * des = _prototype->getDes();
    factory->enableEvent(des,_maskOperator(des));
    _pins.setIntSignal(route);
    return factory->mapHardwareInterrupt(des, route);

}

StatusType FIFOWatermarkCreator::configureInt(Route route){
    SystemInterruptFactory * factory = SystemInterruptFactory::getInstance();
    BaseDescriptor * des = _prototype->getDes();
    factory->enableEvent(des,_maskOperator(des));
    _pins.setIntSignal(route);
    return factory->mapHardwareInterrupt(des, route);

}

StatusType FIFOWatermarkCreator::_setConfigWM(uint8_t data){

    uint8_t regAddr = fifo::BMI160_FIFO_CONFIG_0_ADDR;

    return Register::getInstance()->BMISetRegs(regAddr, &data, fifo::BMI160_ONE);
}


 // ------Descripiting each interrupt ---------

void DataReady ::describe(){

    _des= new BaseDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_1_ADDR,
        INTAdress::enable::intEn1::BMI160_DATA_RDY_INT_EN_MASK,
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT1_DATA_READY_MASK},
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT2_DATA_READY_MASK},
        INTAdress::pos::dataReadyEnable,
        {read::ST_DRDY,read::BMI160_INT_STATUS_0}
    );

}

void NoMotion::describe(){
    RegBit mask1 ={INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR,INTAdress::mask::BMI160_INT1_NO_MOTION_MASK};
    RegBit mask2 ={INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR,INTAdress::mask::BMI160_INT2_NO_MOTION_MASK};

    const uint8_t axes = (currentEvent.x ? INTAdress::enable::dim::BMI160_X_INT_EN_MASK : 0)
            | (currentEvent.y ? INTAdress::enable::dim::BMI160_Y_INT_EN_MASK : 0)
            | (currentEvent.z ? INTAdress::enable::dim::BMI160_Z_INT_EN_MASK : 0);

    _des=new PositionDescriptor(INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR,
            axes,
            mask1,
            mask2,
            INTAdress::pos::noDataEnable,
            {read::ST_NO_MOTION,read::BMI160_INT_STATUS_1},
            INTAdress::intDataReg::BMI160_MOTION_SRC_INT_MASK,
            INTAdress::pos::motionsSource
      

    );
 
}


void SigMotion::describe(){
    RegBit mask1 ={INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR,INTAdress::mask::BMI160_INT1_NO_MOTION_MASK};
    RegBit mask2 ={INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR,INTAdress::mask::BMI160_INT2_NO_MOTION_MASK};


    _des= new PositionDescriptor(INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR, 
        INTAdress::enable::intEn0::BMI160_SIG_MOTION_INT_EN_MASK,
            mask1,
            mask2,
            INTAdress::pos::noDataEnable,
            {read::ST_SIG_MOT,read::BMI160_INT_STATUS_0},
            INTAdress::intDataReg::BMI160_MOTION_SRC_INT_MASK,
            INTAdress::pos::motionsSource
    );
}

void AnyMotion::describe(){

    RegBit mask1 ={INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR,INTAdress::mask::BMI160_INT1_NO_MOTION_MASK};
    RegBit mask2 ={INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR,INTAdress::mask::BMI160_INT2_NO_MOTION_MASK};

    const uint8_t axes = (currentEvent.x ? INTAdress::enable::dim::BMI160_X_INT_EN_MASK : 0)
            | (currentEvent.y ? INTAdress::enable::dim::BMI160_Y_INT_EN_MASK : 0)
            | (currentEvent.z ? INTAdress::enable::dim::BMI160_Z_INT_EN_MASK : 0);

    _des=new PositionDescriptor( INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR, 
            axes,
            mask1,
            mask2,
            INTAdress::pos::noDataEnable,
            {read::ST_ANY_MOT,read::BMI160_INT_STATUS_2},
            INTAdress::intDataReg::BMI160_MOTION_SRC_INT_MASK,
            INTAdress::pos::motionsSource
    );
}

void StepDetect ::describe(){

    _des= new BaseDescriptor( 
        INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR, INTAdress::enable::intEn2::BMI160_STEP_DETECT_INT_EN_MASK,
        {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_LOW_STEP_DETECT_MASK},
        {INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_LOW_STEP_DETECT_MASK},
        INTAdress::pos::stepDetectEnable,
        {read::ST_STEP,read::BMI160_INT_STATUS_0}

    );

}

void Orient::describe(){
    _des= new BaseDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_0_ADDR,INTAdress::enable::intEn0::BMI160_ORIENT_INT_EN_MASK,
        {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_ORIENT_MASK},
        {INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_ORIENT_MASK},
        // INTAdress::interruptAdress::BMI160_INT_ORIENT_0_ADDR,
        INTAdress::pos::orientEnable,
        {read::ST_ORIENT,read::BMI160_INT_STATUS_3}
    );

}

void Tap::describe(){
    const uint8_t tap = currentEvent.double_tap ? INTAdress::enable::intEn0::BMI160_DOUBLE_TAP_INT_EN_MASK : INTAdress::enable::intEn0::BMI160_SINGLE_TAP_INT_EN_MASK;
    RegBit single1 = {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_DOUBLE_TAP_MASK};
    RegBit double1 ={INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_DOUBLE_TAP_MASK};

    RegBit single2 ={INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_DOUBLE_TAP_MASK};
    RegBit double2 ={ INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_SINGLE_TAP_MASK }; 

    RegBit map1 = (currentEvent.double_tap) ? single1:double1;
    RegBit map2 = currentEvent.double_tap? single2:double2;

    const uint8_t enablePos = currentEvent.double_tap ? INTAdress::pos::doubleTapEnable  :INTAdress::pos::singleTapEnable;
    _des= new PositionDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_0_ADDR,
        tap,
        map1,
        map2,  
        enablePos,
        {read::ST_TAP_SIGN,read::BMI160_INT_STATUS_2},
        INTAdress::intDataReg::BMI160_TAP_SRC_INT_MASK,
        INTAdress::pos::tapSource
        
       
    );
}

void Flat::describe(){
   _des= new BaseDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_0_ADDR,INTAdress::enable::intEn0::BMI160_FLAT_INT_EN_MASK,      
        {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_FLAT_MASK},   
        {INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_FLAT_MASK}, 
        INTAdress::pos::flatEnable,
        {read::ST_FLAT,read::BMI160_INT_STATUS_2}
        
    );
}

void LowG::describe(){
    _des =new PositionDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_1_ADDR, INTAdress::enable::intEn1::BMI160_LOW_G_INT_EN_MASK, 
        {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_LOW_G_MASK},   
        {INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_LOW_G_MASK}, 
        INTAdress::pos::lowGEnable,
        {read::ST_LOW_G,read::BMI160_INT_STATUS_1},
        INTAdress::intDataReg::BMI160_LOW_HIGH_SRC_INT_MASK,
        INTAdress::pos::lowHighSource

    );
}
void HighG::describe(){
    const uint8_t axes = (currentEvent.x ? INTAdress::enable::dim::BMI160_X_INT_EN_MASK : 0)
            | (currentEvent.y ? INTAdress::enable::dim::BMI160_Y_INT_EN_MASK : 0)
            | (currentEvent.z ? INTAdress::enable::dim::BMI160_Z_INT_EN_MASK : 0);
    _des= new PositionDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_1_ADDR,
        axes,
        {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_HIGH_G_MASK},   
        {INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_HIGH_G_MASK},
        INTAdress::pos::lowGEnable,
        {read::ST_HIGH_G,read::BMI160_INT_STATUS_3},
        INTAdress::intDataReg::BMI160_LOW_HIGH_SRC_INT_MASK,
        INTAdress::pos::lowHighSource
    );
}

void FIFOFull::describe(){
    _des= new BaseDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_1_ADDR,
        fifo::BMI160_FIFO_FULL_INT_MASK,
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT1_FIFO_FULL_MASK},   // 0x20
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT2_FIFO_FULL_MASK},   // 0x02
        INTAdress::pos::fifoFullEnable,
        {read::ST_FIFO_FULL,read::BMI160_INT_STATUS_1}
    );
}

void FIFOWatermark::describe(){
    _des=  new BaseDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_1_ADDR,
        fifo::BMI160_FIFO_WTM_INT_MASK  ,
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT1_FIFO_WM_MASK},   // 0x20
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT2_FIFO_WM_MASK},   // 0x02
        INTAdress::pos::fifoWMEnable,
        {read::ST_FIFO_WM,read::BMI160_INT_STATUS_1}
    );

}

void DataReady::describeIntPin(Route route){
    _intPinInfo= {
        route,
        h::Events::DataReady,
        h::Type::standart
    };
}
void NoMotion::describeIntPin(Route route){
    _intPinInfo= {
        route,
        h::Events::NoMotion,
        h::Type::standart
    };
}
void AnyMotion::describeIntPin(Route route){
    _intPinInfo= {
        route,
        h::Events::AnyMotion,
        h::Type::standart
    };
}
void SigMotion::describeIntPin(Route route){
    _intPinInfo= {
        route,
        h::Events::NoMotion,
        h::Type::rare
    };
}
void StepDetect::describeIntPin(Route route){
    _intPinInfo= {
        route,
        h::Events::StepDetect,
        h::Type::standart
    };
}

void Tap::describeIntPin(Route route){
    _intPinInfo= {
        route,
        h::Events::Tap,
        h::Type::rare
    };
}

void Orient::describeIntPin(Route route){
    _intPinInfo= {
        route,
        h::Events::Orientation,
        h::Type::rare
    };
}

void Flat::describeIntPin(Route route){
    _intPinInfo= {
        route,
        h::Events::Flat,
        h::Type::rare
    };
}
void LowG::describeIntPin(Route route){
    _intPinInfo= {
        route,
        h::Events::LowG,
        h::Type::rare
    };
}

void HighG::describeIntPin(Route route){
    _intPinInfo= {
        route,
        h::Events::HighG,
        h::Type::rare
    };
}

void FIFOWatermark::describeIntPin(Route route){
    _intPinInfo= {
        route,
        h::Events::FifoWM,
        h::Type::standart
    };
}

void FIFOFull::describeIntPin(Route route){
    _intPinInfo= {
        route,
        h::Events::FifoFull,
        h::Type::rare
    };
}



void AnyMotion::update(fifoRead out){
    Interrupt::update(out);
    if (!fired ) return;

    x= out.data[static_cast<uint8_t>(_des->read.detailsByte)] & read::ST_ANYM_FIRST_X.mask;
    y = out.data[static_cast<uint8_t>(_des->read.detailsByte)] & read::ST_ANYM_FIRST_Y.mask;
    z = out.data[static_cast<uint8_t>(_des->read.detailsByte)] & read::ST_ANYM_FIRST_Z.mask;
}

void StepDetect::update(fifoRead out){
    Interrupt::update(out);
    if (!fired) return;
    if (_getSteps() !=BMI160_OK);

}

StatusType StepDetect::_getSteps(){
    uint8_t buf[2] = {};
    StatusType rslt = reg->BMIGetRegs(INTAdress::interruptAdress::BMI160_INT_STEP_CNT_0_ADDR , buf, 2);   // one burst for both bytes
    if (rslt != BMI160_OK) return rslt;
    

    steps = static_cast<uint16_t>(buf[1]) << 8 | buf[0];                   // high byte is [1], low byte is [0]
    return rslt;
}

void Orient::update(fifoRead out){
    Interrupt::update(out);
    if (!fired) return;
    facingDown = out.data[static_cast<uint8_t>(_des->read.detailsByte)] & read::ST_ORIENT_Z.mask;
    facing = static_cast<event::OrientationFacing>((out.data[static_cast<uint8_t>(_des->read.detailsByte)] & read::ST_ORIENT_XY.mask) >> 4);

}

void Tap::update(fifoRead out){
    Interrupt::update(out);
    singleTap= out.data[_des->read.main.byte] & read::ST_STAP.mask;
    doubleTap = out.data[_des->read.main.byte]& read::ST_DTAP.mask;

    x= out.data[static_cast<uint8_t>(_des->read.detailsByte)] & read::ST_TAP_FIRST_X.mask;
    y = out.data[static_cast<uint8_t>(_des->read.detailsByte)] & read::ST_TAP_FIRST_Y.mask;
    z = out.data[static_cast<uint8_t>(_des->read.detailsByte)] & read::ST_TAP_FIRST_Z.mask;

}

void Flat::update(fifoRead out){
    Interrupt::update(out);
    currentlyFlat = out.data[static_cast<uint8_t>(_des->read.detailsByte)] & read::ST_FLAT_NOW.mask;
}


void HighG:: update(fifoRead out){
    Interrupt::update(out);
  
    x= out.data[static_cast<uint8_t>(_des->read.detailsByte)] & read::ST_HIGH_FIRST_X.mask;
    y= out.data[static_cast<uint8_t>(_des->read.detailsByte)] & read::ST_ANYM_FIRST_Y.mask;
    z = out.data[static_cast<uint8_t>(_des->read.detailsByte)]& read::ST_HIGH_FIRST_Z.mask;
    bool negative = out.data[static_cast<uint8_t>(_des->read.detailsByte)] & read::ST_HIGH_SIGN.mask;
    direction = negative ? event::Direction::Negative : event::Direction::Positive;

}

//-------Pin Setting for Interrupts --------

StatusType INTPinConfiguration:: _configIntOut(Route route){// set pin behaviour
  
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

uint8_t INTPinConfiguration:: _pinBits(const INTAdress::PinMasks& m, const INTPinConfig& c) { // aply settings to pin 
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

h::BindingStatus IntSettingHandler ::control(h::IntInfo* info){
   
    for (size_t i=0; i<_info.size(); i++){

        if (_info[i].specificEvent == info->specificEvent)  return h::BindingStatus::ALREADY_USED;

        if (_checkRouting(_info[i], info) ) return h::BindingStatus::RARE_STANDART_CONFLICT;

        if (_checkMotions(_info[i],info)) return h::BindingStatus::MOTIONS_CONFLICT;       
    }
    return  h::BindingStatus::OK;


}

bool IntSettingHandler::_checkRouting(h::IntInfo info, h::IntInfo *newInfo){

    if ((info.type == h::Type::standart || newInfo->type == h::Type::standart) &&  
        ((info.route == Route::Both ) || 
        (newInfo->route == Route::Both  ) || 
        (info.route == newInfo->route) )
    ) return false;

    return true;
    
}

bool IntSettingHandler::_checkMotions(h::IntInfo info, h::IntInfo * newInfo){
    if (((info.specificEvent == h::Events::AnyMotion) || (info.specificEvent == h::Events::SigMotion))
            &&
        ((newInfo->specificEvent == h::Events::AnyMotion) || (newInfo->specificEvent == h::Events::SigMotion))
        )return false;

return true;
}

StatusType StatusReader::_readInterruptState(fifoRead &data){
    namespace r= read;

    StatusType rslt;

        if (_statusInt.at(r::status::BMI160_INT_STATUS_0)){
            rslt = reg->BMIGetRegs(BMI160_INT_STATUS_ADDR, &data.data[r::status::BMI160_INT_STATUS_0], 1);
            if (rslt != BMI160_OK) return rslt;
        }
        if (_statusInt.at(r::status::BMI160_INT_STATUS_1)){
            rslt = reg->BMIGetRegs(BMI160_INT_STATUS_ADDR + 1, &data.data[r::status::BMI160_INT_STATUS_1], 1);
            if (rslt != BMI160_OK) return rslt;
        }
        if (_statusInt.at(r::status::BMI160_INT_STATUS_2)){
            rslt = reg->BMIGetRegs(BMI160_INT_STATUS_ADDR + 2, &data.data[r::status::BMI160_INT_STATUS_2], 1);
            if (rslt != BMI160_OK) return rslt;
        }
        if (_statusInt.at(r::status::BMI160_INT_STATUS_3)){
            rslt = reg->BMIGetRegs(BMI160_INT_STATUS_ADDR + 3, &data.data[r::status::BMI160_INT_STATUS_3], 1);
        }
    

    return rslt;

}


StatusType StatusReader::readEvent(){

    fifoRead data = {0};
    StatusType rslt=_readInterruptState(data);
   if ( rslt != BMI160_OK) return rslt;
    
 
    for (observerVariant &event: _events){
            _notify(&event,data);
    } 
    return BMI160_OK; 
}


// ----------FIFO handling --------------
StatusType FIFOHandling ::init(Setting * _settings){
    _info= &_settings->fifo;
    return _setFIFOConfig(&_settings->enable,1);
}
SensorData * FIFOHandling::read(){
    if (_watermark->fired || _cachedData ==NULL) {
        _getFIFOData();
        readHeaderData(_isGyro);
    
    }
    else if(_full->fired){
        _getFIFOData();
        if (!_checkSkippedFrames())_flush();
        readHeaderData(_isGyro);
    }

    return _cachedData;
}

StatusType FIFOHandling::_setFIFOConfig(FIFOEnable *set, uint8_t enable){
    uint8_t config = ((set->accel)? fifo::en::BMI160_FIFO_ACCEL : 0) |
                        ((set->gyro)? fifo::en::BMI160_FIFO_GYRO : 0) |
                        ((set->header)? fifo::en::BMI160_FIFO_HEADER :0)|
                        ((set->tagInt1)? fifo::en::BMI160_FIFO_TAG_INT1 : 0)|
                        ((set->tagInt2)? fifo::en::BMI160_FIFO_TAG_INT2 :0)|
                        ((set->time)? fifo::en::BMI160_FIFO_TIME :0);
  
    uint8_t data = 0;
    uint8_t regAddr = fifo::BMI160_FIFO_CONFIG_1_ADDR;
    uint8_t fifo_config = config & fifo::BMI160_FIFO_CONFIG_1_MASK;

   
    StatusType rslt = reg->BMIGetRegs(regAddr, &data, fifo::BMI160_ONE);
    if (rslt != BMI160_OK) return rslt;
    if (fifo_config > 0){
            if (enable == BMI160_ENABLE) data = data | fifo_config;     
            else data = data & (~fifo_config);     
    }

            /* write fifo frame content configuration*/
    rslt = reg->BMISetRegs(regAddr, &data, fifo::BMI160_ONE);
    if (rslt != BMI160_OK) return rslt;
                
    rslt = reg->BMIGetRegs(regAddr, &data, fifo::BMI160_ONE);
    if (rslt != BMI160_OK) return rslt;
                
    /* extract fifo header enabled status */
    _info->fifoHeaderEnable = data & fifo::BMI160_FIFO_HEAD_ENABLE;

    /* extract accel/gyr/aux. data enabled status */
    _info->fifoDataEnable = data & fifo::BMI160_FIFO_M_G_A_ENABLE;

    /* extract fifo sensor time enabled status */
    _info->fifoTimeEnable = data & fifo::BMI160_FIFO_TIME_ENABLE;
                
        
    return rslt;
}


bool FIFOHandling::_checkSkippedFrames(){
    uint8_t i=_idx;
    while (i< _info->length){
        size_t pal;
        FIFOHandling::FrameStatus rslt= _checkFrameValidity(i,pal);

        switch(rslt){
            case FIFOHandling::FrameStatus::Incomplete:
                return false;
            case FIFOHandling::FrameStatus::Invalid:
                return false;  
            case FIFOHandling::FrameStatus::OverRead:
                return false;  
            case FIFOHandling::FrameStatus::Ok:
                break;     
            default:
                break;
        }
        i +=pal+1;
    }
    return true;

}


StatusType FIFOHandling::_flush(){
    
    uint8_t data = fifo::BMI160_FIFO_FLUSH_VALUE;

    return  reg->BMISetRegs(BMI160_COMMAND_REG_ADDR, &data, fifo::BMI160_ONE);
}

StatusType FIFOHandling::_setDown(uint8_t fifoDown){
   
    uint8_t data = 0;
    uint8_t reg_addr = fifo::BMI160_FIFO_DOWN_ADDR;

    StatusType rslt = reg->BMIGetRegs(reg_addr, &data, fifo::BMI160_ONE);
    if (rslt != BMI160_OK) return rslt;
        
    data = data | fifoDown;
    rslt = reg->BMISetRegs(reg_addr, &data, fifo::BMI160_ONE);
         
    return rslt;
}

StatusType FIFOHandling::_getByteCounter(uint16_t * bytes){
   
    uint8_t data[2];
    uint8_t addr = fifo::BMI160_FIFO_LENGTH_ADDR;

    StatusType rslt = reg->BMIGetRegs(addr, data, 2);
    if (rslt != BMI160_OK) return rslt;
    data[1] = data[1] & fifo::BMI160_FIFO_BYTE_COUNTER_MASK;

    /* Available data in FIFO is stored in bytes_to_read*/
    *bytes = (((uint16_t)data[1] << 8) | ((uint16_t)data[0]));

    return rslt;
}

StatusType FIFOHandling::_getFIFOData(){
   
    uint16_t bytes_to_read = 0;
    uint16_t user_fifo_len = 0;
  
    // reset_fifo_data_structure(dev);

        /* get current FIFO fill-level*/
    StatusType rslt = _getByteCounter(&bytes_to_read);
    if (rslt != BMI160_OK) return rslt;
        
    // user_fifo_len = dev->fifo->length;
    if ((_info->length > bytes_to_read)){
                //  Handling the case where user requests
                //   more data than available in FIFO 
        _info->length = bytes_to_read;
    }

    if ((_info->fifoTimeEnable == fifo::BMI160_FIFO_TIME_ENABLE) &&
        (bytes_to_read + fifo::BMI160_FIFO_BYTES_OVERREAD <= user_fifo_len)){
                /* Handling case of sensor time availability*/
                _info->length = _info->length + fifo::BMI160_FIFO_BYTES_OVERREAD;
    }

            /* read only the filled bytes in the FIFO Buffer */
    rslt = reg->BMIGetRegs(fifo::BMI160_FIFO_DATA_ADDR, _cachedRaw, _info->length);
        
    return rslt;
}

void FIFOHandling::_unpackData(uint16_t  start){
    uint16_t data_lsb;
    uint16_t data_msb;

    /*  raw x data */
    data_lsb = _cachedRaw[start++];
    data_msb = _cachedRaw[start++];
    _cachedData->x = static_cast<int16_t>((data_msb << 8) | data_lsb);

    /*  raw y data */
    data_lsb = _cachedRaw[start++];
    data_msb = _cachedRaw[start++];
    _cachedData->y = static_cast<int16_t>((data_msb << 8) | data_lsb);

    /*  raw z data */
    data_lsb = _cachedRaw[start++];
    data_msb = _cachedRaw[start++];
    _cachedData->z = static_cast<int16_t>((data_msb << 8) | data_lsb);
}
FIFOHandling::FrameStatus FIFOHandling::_checkFrameValidity(uint16_t i, size_t &payload){
    if (_info->length < 1) return FrameStatus::Incomplete;

    const uint8_t h = _cachedRaw[i] & fifo::BMI160_FIFO_TAG_INTR_MASK;  // remove the tag bits

    if (h == 0x80) return FrameStatus::OverRead;  // read past the stored data

    
    if ((h & 0xC0) == 0x80) {   // regular data frame
        if (h & 0x20) return FrameStatus::Invalid; // reserved bit set
        payload = ((h & 0x04) ? 6 : 0) // accel
                + ((h & 0x08) ? 6 : 0) // gyro
                + ((h & 0x10) ? 8 : 0); // magnetometer
    } else if (h == 0x40) payload = 1;  // skip
    else if (h == 0x44) payload = 3;    // sensor time
    else if (h == 0x48) payload = 1;       // input config
    else return FrameStatus::Invalid;

    if (_info->length < 1 + payload) return FrameStatus::Incomplete;

  
    return FrameStatus::Ok;
}

void FIFOHandling::_unpackFrame(uint16_t* index,uint16_t * sensorIndex, uint8_t len, uint8_t unpack){
   if  (_checkFrameIndex(index,len)) return;

    _unpackData(*index + unpack);
    *index=*index+len;
    sensorIndex++;
    
}
void FIFOHandling::_moveNextFrame(uint16_t * index, uint8_t len){
    if  (_checkFrameIndex(index,len)) return;
    *index=*index+len; 
}

void FIFOHandling::_unpackSkippedFrame(uint16_t * index){
    if (_checkFrameIndex(index,0)) return;
    _info->skippedFrameCount =_cachedRaw[*index];
    index++; 
}

void FIFOHandling::_unpackSensorTimeFrame(uint16_t* index){
    uint32_t sensor_time_byte3 = 0;
    uint16_t sensor_time_byte2 = 0;
    uint8_t sensor_time_byte1 = 0;

    /*Partial read, then move the data index to last data*/
    if ((*index + BMI160_SENSOR_TIME_LENGTH) > _info->length) {*index = _info->length; return;}
    
  
    sensor_time_byte3 = _cachedRaw[(*index) + BMI160_SENSOR_TIME_MSB_BYTE] << 16;
    sensor_time_byte2 = _cachedRaw[(*index) + BMI160_SENSOR_TIME_XLSB_BYTE] << 8;
    sensor_time_byte1 = _cachedRaw[(*index)];

        /* Sensor time */
    _info->sensorTime = static_cast<uint32_t>(sensor_time_byte3 | sensor_time_byte2 | sensor_time_byte1);
        *index = (*index) + BMI160_SENSOR_TIME_LENGTH;
    
}

bool FIFOHandling::_checkFrameIndex(uint16_t * index, uint16_t len){
    if ((*index+len) > _info->length){
        *index= _info->length;
        return true;
    }
    return false;
}

StatusType FIFOHandling::readHeaderData( bool isGyro){

    uint16_t sensorIndex =0;

    for (uint16_t i=_idx;i< _info->length;i++){
        frames header = static_cast<frames>(_cachedRaw[i] & fifo::BMI160_FIFO_TAG_INTR_MASK);
        switch (header){
            case frames::BMI160_FIFO_HEAD_A:
                (!isGyro)?
                _unpackFrame(&i,&sensorIndex,fifo::BMI160_FIFO_A_LENGTH,0):
                _moveNextFrame(&i,fifo::BMI160_FIFO_A_LENGTH);
                break;
            case frames::BMI160_FIFO_HEAD_M_A:
                (!isGyro)?
                _unpackFrame(&i,&sensorIndex,fifo::BMI160_FIFO_MA_LENGTH,fifo::BMI160_FIFO_M_LENGTH):
                _moveNextFrame(&i,fifo::BMI160_FIFO_MA_LENGTH);
                break;
            case frames::BMI160_FIFO_HEAD_G_A:
                (!isGyro)?
                _unpackFrame(&i,&sensorIndex,fifo::BMI160_FIFO_GA_LENGTH,fifo::BMI160_FIFO_G_LENGTH):
                _unpackFrame(&i,&sensorIndex,fifo::BMI160_FIFO_GA_LENGTH,0);
                break;
            case frames::BMI160_FIFO_HEAD_M_G_A:
                (!isGyro)?
                _unpackFrame(&i,&sensorIndex,fifo::BMI160_FIFO_MGA_LENGTH,fifo::BMI160_FIFO_MG_LENGTH):
                _unpackFrame(&i,&sensorIndex,fifo::BMI160_FIFO_MGA_LENGTH,fifo::BMI160_FIFO_M_LENGTH);
                break;
            case frames::BMI160_FIFO_HEAD_M:
                _moveNextFrame(&i,fifo::BMI160_FIFO_M_LENGTH);
                break;
            case frames::BMI160_FIFO_HEAD_G:
                (isGyro)?
                _unpackFrame(&i, &sensorIndex, fifo::BMI160_FIFO_G_LENGTH,0):
                _moveNextFrame(&i,fifo::BMI160_FIFO_G_LENGTH);
                break;
            case frames::BMI160_FIFO_HEAD_M_G:
                (isGyro)?
                _unpackFrame(&i,&sensorIndex,fifo::BMI160_FIFO_MG_LENGTH,fifo::BMI160_FIFO_M_LENGTH):
                _moveNextFrame(&i,fifo::BMI160_FIFO_MG_LENGTH);
                break;
            case frames::BMI160_FIFO_HEAD_SENSOR_TIME:
                _unpackSensorTimeFrame(&i);
                break;
            case frames::BMI160_FIFO_HEAD_SKIP_FRAME:
                _unpackSkippedFrame(&i);
                break;
            case frames::BMI160_FIFO_HEAD_INPUT_CONFIG:
                _moveNextFrame(&i,1);
                break;
            case frames::BMI160_FIFO_HEAD_OVER_READ:
                i = _info->length;
                break;
            default:
                break;
        }

    }
}