#include "include/sensorAPI/Core.hpp"
#include "include/sensorAPI/bufferDefinition.h"
#include "include/sensorAPI/SettingDefinition.h"



// #include <unistd.h>
// #include <linux/i2c-dev.h>

Register::Register(Setting* setting):
_setting(setting)
{

};
FIFOHandling::FIFOHandling():
reg(Register::getInstance())
{

};

IntEvent::IntEvent():
_reader()
{

};
StatusReader::StatusReader():
reg(Register::getInstance())
{
    _statusInt[read::BMI160_INT_STATUS_0] = false;
    _statusInt[read::BMI160_INT_STATUS_1] = false;
    _statusInt[read::BMI160_INT_STATUS_2] = false;
    _statusInt[read::BMI160_INT_STATUS_3] = false;

}

Interrupt::Interrupt():
reg(Register::getInstance())
{

};

StatusReader::StatusReader():
reg(Register::getInstance())
{

};

BaseDescriptor::BaseDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1, RegBit map2,uint8_t enablePos):
enableReg(enableReg),
enableMask(enableMask),
map1(map1),
map2(map2),
enablePos(enablePos)
{
    
};

SourceDescriptor::SourceDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1, RegBit map2,uint8_t enablePos, uint8_t source, uint8_t sourcePos):
source(source),
sourcePos(sourcePos),
BaseDescriptor(enableReg,enableMask,map1, map2,enablePos)
{

};

PositionDescriptor::PositionDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1, RegBit map2,uint8_t enablePos, uint8_t source, uint8_t sourcePos, RegBit dur):
SourceDescriptor(enableReg,enableMask,map1, map2,enablePos, source, sourcePos),

dur(dur)

{

};

ModeDescriptor::ModeDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1, RegBit map2, uint8_t enablePos, uint8_t modeAdress):
BaseDescriptor(enableReg,enableMask,map1,map2,enablePos),
modeAdress(modeAdress)
{

};

InterruptOutputDes::InterruptOutputDes(read::StatusBit fired, std::vector<InfoDes> info):
info(info),
fired(fired)
{

};



// ------------REgister buffer operations-----------
void Register::makeInstance(Setting* setting){
    _instance = new Register(setting);

}
Register * Register::getInstance(){
    return _instance;
}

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

    if (len == 0) return BMI160_E_READ_WRITE_LENGTH_INVALID;
    
    
    
        /* Configuring reg_addr for SPI Interface */
    if (this->_setting->interface== BMI160_SPI_INTF) reg_addr = (reg_addr & BMI160_SPI_WR_MASK);
        
    if ((_setting->accelConfig.power == Accel::powerMode::BMI160_ACCEL_NORMAL_MODE) ||(_setting->gyroConfig.power == Gyro::powerMode::BMI160_GYRO_NORMAL_MODE)){
            rslt = write(this->_setting->id, reg_addr, data, len);
            /* Kindly refer bmi160 data sheet section 3.2.4 */
            delay(1);
    }
    else{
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
    usleep(ms*1000);
}

StatusType RegWriter::flush(){
        Register * reg = Register::getInstance();

        std::sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.adress < b.adress; });
        size_t i = 0;
        while (i < items.size()) {

            const uint8_t first = items[i].adress;
            uint8_t last = first;
            size_t j = i;

            while (j < items.size() && items[j].adress <= last + 1) last = items[j++].adress;   // contiguous run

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
        rslt = _processBitSetting(&data[0],Accel::mask::BMI160_ACCEL_ODR_MASK,Accel::dataRate::BMI160_ACCEL_ODR_1600HZ, _config->outputDataRange);
        if (rslt != BMI160_OK)
            return rslt;
       
        rslt = _processBitSetting(&data[0],Accel::mask::BMI160_ACCEL_RANGE_MASK,Accel::range::BMI160_ACCEL_RANGE_16G, _config->rate);
        if (rslt != BMI160_OK)
            return rslt;    
        rslt = _processBitSetting(&data[1],Accel::mask::BMI160_ACCEL_BW_MASK,Accel::bandWidth::BMI160_ACCEL_BW_RES_AVG128, _config->bandwidth);
         
        return rslt;
}

StatusType AccelStrategy::_processUnderSampling(uint8_t * data){
  
    uint8_t temp = 0;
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

StatusType AccelStrategy::init(){
    uint8_t data[2] ={0};
    StatusType rslt=_prepareBuffer(data,Accel::reg::BMI160_ACCEL_CONFIG_ADDR);
    if (rslt != BMI160_OK) return rslt;
    rslt = reg->BMISetRegs(Accel::reg::BMI160_ACCEL_CONFIG_ADDR, data,2);
    return rslt;

}

StatusType AccelStrategy::readData(SensorData* out){
    
  return _readBufferData(out,9,Accel::reg::BMI160_ACCEL_DATA_ADDR);
}


StatusType GyroStrategy::_prepareBuffer(uint8_t * data,uint8_t adress ){
    StatusType rslt = reg->BMIGetRegs(adress, data, 2);
    if (rslt != BMI160_OK)
        return rslt;


    rslt = _processBitSetting(&data[0],Gyro::mask::BMI160_GYRO_ODR_MASK,Gyro::dataRate::BMI160_GYRO_ODR_3200HZ, _config->outputDataRange);
    if (rslt != BMI160_OK)
        return rslt;
       
    rslt = _processBitSetting(&data[0],Gyro::mask::BMI160_GYRO_RANGE_MASK,Gyro::range::BMI160_GYRO_RANGE_125_DPS, _config->rate);
    if (rslt != BMI160_OK)
        return rslt;    
    rslt = _processBitSetting(&data[1],Gyro::mask::BMI160_GYRO_BW_MASK,Gyro::bandWidth::BMI160_GYRO_BW_NORMAL_MODE, _config->bandwidth);
         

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
StatusType GyroStrategy ::init(){
    uint8_t data[2] ={0};
    StatusType rslt=_prepareBuffer(data,Gyro::reg::BMI160_GYRO_CONFIG_ADDR);
    if (rslt != BMI160_OK) return rslt;
    rslt = reg->BMISetRegs(Gyro::reg::BMI160_GYRO_CONFIG_ADDR, data,2);
    return rslt;

}

StatusType GyroStrategy::readData(SensorData * out){
   
    return _readBufferData(out,15,Gyro::reg::BMI160_GYRO_DATA_ADDR);

}



//  ------Shared API for each interrupt--------

StatusType IntEvent::configureInt(Interrupt *event,Route route ){
    _handler.control(event->getPinInfo());
    _reader.updateStatusInt(event->getStatus());
   
    StatusType rslt=event->configureInt(route);

    if (rslt == BMI160_OK) _reader.attach(event);
    return rslt;
    
}


StatusType AbstractInterruptFactory::mapFeatureInterrupt(BaseDescriptor* m, Route route){// map pins to interrupt event
  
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
uint8_t AbstractInterruptFactory::_maskOperator(BaseDescriptor* des){
    return ((1 << des->enablePos) & des->enableMask);
}

StatusType AbstractInterruptFactory::enableEvent(BaseDescriptor* des){

    StatusType rslt;
    uint8_t data = 0;
    
    rslt = reg->BMIGetRegs(des->enableReg, &data, 1);
    if (rslt == BMI160_OK)
    {

        data = helper::setField(data,des->enableMask,0,this->_maskOperator(des));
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


StatusType PositionInterruptFactory::enableEvent(BaseDescriptor* des){
   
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
        // temp = data & ~des->source;
      
        // data = temp | ((0 << des->sourcePos) & des->source);
        data = helper::setField(data,des->source,des->sourcePos,0);
      
        rslt = reg->BMISetRegs(des->enableReg, &data, 1);
    }

    return rslt;

 
}


read::status* Interrupt::getStatus(){
    return &status;
}

h::IntInfo *Interrupt::getPinInfo(){
    return &_intPinInfo;
}



StatusType SystemInterruptFactory ::create(Route route, BaseDescriptor * des){
  
    StatusType rslt = enableEvent(des);

    if (rslt != BMI160_OK) return rslt;
    rslt = pins.setIntSignal(route);
    if (rslt != BMI160_OK) return rslt;
    rslt = mapHardwareInterrupt(des, route);

    return rslt;


}

StatusType PositionInterruptFactory::create(Route route,PositionDescriptor *des){ // default factory method for positional interrupt
 
    StatusType rslt =enableEvent(des);
    if (rslt != BMI160_OK) return rslt;

    rslt = _pins.setIntSignal(route);
    if (rslt != BMI160_OK) return rslt;

    rslt=mapFeatureInterrupt(des,route);
    if (rslt != BMI160_OK) return rslt;
    rslt = setSource(des);
   
    // Register * r = new Register();
    // IntEvent* e = new IntEvent(r);
    // e->configureInt( NoMotion(r),Route::Both);

    return rslt;

}


StatusType ModeInterruptFactory::create(Route route){

    StatusType rslt =enableEvent(des);
    if (rslt != BMI160_OK) return rslt;
    rslt = _pins.setIntSignal(route);
    if (rslt != BMI160_OK) return rslt;
    rslt = mapFeatureInterrupt(des,route);
    if (rslt != BMI160_OK) return rslt;
    rslt = _setMode(_des);

    return rslt;

}
StatusType DataReadyCreator::configureInt(Route route ){
    SystemInterruptFactory * factory = SystemInterruptFactory::getInstance();
    BaseDescriptor * des  = describe();

    factory->create(des);

}

void NoMotionCreator::writeReg(PositionDescriptor * des, event::NoMotion * e){
    _writer->add(INTAdress::intDataPos::BMI160_NO_MOTION_INT_DUR_MASK,INTAdress::interruptAdress::BMI160_INT_MOTION_0_ADDR, e->duration);
    _writer->add(0xFF,INTAdress::interruptAdress::BMI160_INT_MOTION_2_ADDR,e->threshold);
    _writer->add(INTAdress::intDataPos::BMI160_NO_MOTION_SEL_BIT_MASK,INTAdress::interruptAdress::BMI160_INT_MOTION_3_ADDR, e->mode);
 
}

StatusType NoMotionCreator::configureInt(Route route ){
    PositionInterruptFactory * factory = new PositionInterruptFactory();
    PositionDescriptor * des = describe();
    describeOut();
    writeReg(des, &currentEvent);
    
    factory->create(route, des);
    factory->setDuration(_writer);

}
void SigMotionCreator::writeReg(PositionDescriptor * des, event::SigMotion * e){
    using namespace INTAdress;

    _writer->add(0xFF,                           interruptAdress::BMI160_INT_MOTION_1_ADDR, static_cast<uint8_t>(e->thresholdMG));  // raw 0..255, shared with any-motion
    _writer->add(BMI160_SIG_MOTION_SEL_MASK,     interruptAdress::BMI160_INT_MOTION_3_ADDR, 1);             // 0x02, 1 = significant motion
    _writer->add(BMI160_SIG_MOTION_SKIP_MASK,    interruptAdress::BMI160_INT_MOTION_3_ADDR, static_cast<uint8_t>(e->skip));       // 0x0C, 0..3
    _writer->add(BMI160_SIG_MOTION_PROOF_MASK,   interruptAdress::BMI160_INT_MOTION_3_ADDR, static_cast<uint8_t>(e->proof));      // 0x30, 0..3
}

StatusType SigMotionCreator::configureInt(Route route){
   PositionInterruptFactory * factory = PositionInterruptFactory::getInstance();
    SystemInterruptFactory * factorySys = SystemInterruptFactory::getInstance();
    PositionDescriptor * des= describe();
    writeReg(des, &currentEvent);
    factorySys->enableEvent(des);

    // factory->create(route,des);
    _writer->flush();
}

StatusType AnyMotionCreator::configureInt(Route route){
    PositionInterruptFactory * factory = PositionInterruptFactory::getInstance();
    PositionDescriptor * des = describe();
    describeOut();
    writeReg(des, &currentEvent);
    
    factory->create(route, des);
    _writer->flush();

}

void AnyMotionCreator::writeReg(PositionDescriptor * des,event::AnyMotion * e ){
  
    _writer->add(INTAdress::intDataPos::BMI160_SLOPE_INT_DUR_MASK, INTAdress::interruptAdress::BMI160_INT_MOTION_0_ADDR,     currentEvent.duration);    // 0x03 in INT_MOTION_0
    _writer->add(0xFF,  INTAdress::interruptAdress::BMI160_INT_MOTION_0_ADDR + 1, currentEvent.threshold);   // INT_MOTION_1, whole byte

}

StatusType StepDetectCreator::configureInt(Route route){
   ModeInterruptFactory * factory = ModeInterruptFactory::getInstance();
   ModeDescriptor * des = describe();
   writeReg(des,&currentEvent);
   factory->create(route, des);
   _writer->flush();

}

void StepDetectCreator::writeReg(ModeDescriptor * des,event::StepDetect * e){
    using namespace INTAdress;

    struct StepPreset { uint8_t conf0, conf1; };
    inline const StepPreset kStepPresets[] = {
    {0x15, 0x03},   // Normal
    {0x2D, 0x00},   // Sensitive
    {0x1D, 0x07},   // Robust
};
    if (e->mode != StepModes::UserDefine) {
        const StepPreset& p = kStepPresets[static_cast<uint8_t>(e->mode)];
        _writer->add(0xFF,mask::BMI160_INT_STEP_CONFIG_0_ADDR, p.conf0);   // whole byte
        _writer->add(0x07, mask::BMI160_INT_STEP_CONFIG_1_ADDR, p.conf1);   // buffer bits only
    } else {
        _writer->add(BMI160_STEP_DETECT_MIN_THRES_MASK,    mask::BMI160_INT_STEP_CONFIG_0_ADDR, e->minThreshold);
        _writer->add(BMI160_STEP_DETECT_STEPTIME_MIN_MASK, mask::BMI160_INT_STEP_CONFIG_0_ADDR, e->stepTimeMin);
        _writer->add(BMI160_STEP_MIN_BUF_MASK,            mask::BMI160_INT_STEP_CONFIG_1_ADDR, e->stepMinBuf);
    }
}

StatusType OrientCreator::configureInt(Route route){

}

void OrientCreator::writeReg(ModeDescriptor* des, event::Orientation * e){
  // INT_ORIENT_0
    _writer->add(BMI160_ORIENT_MODE_MASK,  BMI160_INT_ORIENT_0_ADDR, e->mode);            // bits 1:0
    _writer->add(BMI160_ORIENT_BLOCK_MASK, BMI160_INT_ORIENT_0_ADDR, e->blocking);        // bits 3:2
    _writer->add(BMI160_ORIENT_HYST_MASK,  BMI160_INT_ORIENT_0_ADDR, e->hysteresisRaw);   // bits 7:4

    // INT_ORIENT_1
    _writer->add(BMI160_ORIENT_THETA_MASK, BMI160_INT_ORIENT_1_ADDR, e->thetaRaw);        // bits 5:0
    _writer->add(BMI160_ORIENT_UD_ENABLE,  BMI160_INT_ORIENT_1_ADDR, e->upDown);          // bit 6
    _writer->add(BMI160_AXES_EN_MASK,      BMI160_INT_ORIENT_1_ADDR, e->axesExchange);    // bit 7


}

StatusType TapCreator::configureInt(Route route){


}

void TapCreator::writeReg(PositionDescriptor * des,event::Tap * e){
    if( e->double_tap)
        _writer->add(BMI160_TAP_DUR_MASK,INTAdress::interruptAdress::BMI160_INT_TAP_0_ADDR, static_cast<uint8_t>(e->window));
    _writer->add(BMI160_TAP_SHOCK_DUR_MASK,INTAdress::interruptAdress::BMI160_INT_TAP_0_ADDR, static_cast<uint8_t>(e->shock));
    _writer->add(BMI160_TAP_THRES_MASK,INTAdress::interruptAdress::BMI160_INT_TAP_1_ADDR,e->thresholdMG);
    _writer->add(BMI160_TAP_QUIET_DUR_MASK,INTAdress::interruptAdress::BMI160_INT_TAP_0_ADDR,static_cast<uint8_t>(e->quiet));
  

}

StatusType FlatCreator::configureInt(Route route){
    
}
void FlatCreator::writeReg(ModeDescriptor * des, event::Flat * e){

    _writer->add(BMI160_FLAT_HOLD_TIME_MASK,des->modeAdress,e->hold);
    _writer->add(BMI160_FLAT_HYST_MASK,des->modeAdress,e->hysteresis_raw);
    _writer->add(BMI160_FLAT_THRES_MASK, INTAdress::interruptAdress::BMI160_INT_FLAT_1_ADDR, e->theta_raw);

}

StatusType LowGCreator ::configureInt(PositionDescriptor * des, event::LowG * e){
   

}

void LowGCreator ::writeReg(PositionDescriptor * des, event::LowG *e){
    _writer->add(BMI160_LOW_G_HYST_MASK,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_2_ADDR,e->hysteresisRaw);
    _writer->add(BMI160_LOW_G_LOW_MODE_MASK,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_2_ADDR, e->allAxes);
    _writer->add(0xFF,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_0_ADDR, e->durationMs);
    _writer->add(0xFF,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_1_ADDR, e->thresholdMg);
}

StatusType HighGCreator::configureInt(Route route){

}

void HighGCreator :: writeReg(PositionDescriptor * des, event::HighG * e){
    _writer->add(BMI160_HIGH_G_HYST_MASK,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_0_ADDR,e->hysteresisRaw );
    _writer->add(0xFF,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_1_ADDR,e->durationMs);
    _writer->add(0xFF,INTAdress::interruptAdress::BMI160_INT_LOWHIGH_2_ADDR,e->thresholdMg);
}


StatusType FIFOFullCreator ::configureInt(Route route){

}

StatusType FIFOWatermarkCreator::configureInt(Route route){

}

StatusType FIFOWatermarkCreator::_setConfigWM(uint8_t data){

    uint8_t regAddr = fifo::BMI160_FIFO_CONFIG_0_ADDR;

    return Register::getInstance()->BMISetRegs(regAddr, &data, fifo::BMI160_ONE);
}


 // ------Descripiting each interrupt ---------

BaseDescriptor* DataReadyCreator ::describe(){

    return new BaseDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_1_ADDR,
        INTAdress::enable::intEn1::BMI160_DATA_RDY_INT_EN_MASK,
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT1_DATA_READY_MASK},
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT2_DATA_READY_MASK},
        INTAdress::pos::dataReadyEnable
    );

}

PositionDescriptor * NoMotionCreator::describe(){
    RegBit mask1 ={INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR,INTAdress::mask::BMI160_INT1_NO_MOTION_MASK};
    RegBit mask2 ={INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR,INTAdress::mask::BMI160_INT2_NO_MOTION_MASK};

    const uint8_t axes = (currentEvent.x ? INTAdress::enable::dim::BMI160_X_INT_EN_MASK : 0)
            | (currentEvent.y ? INTAdress::enable::dim::BMI160_Y_INT_EN_MASK : 0)
            | (currentEvent.z ? INTAdress::enable::dim::BMI160_Z_INT_EN_MASK : 0);

    return new PositionDescriptor(INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR,
            axes,
            mask1,
            mask2,
            INTAdress::intDataReg::BMI160_MOTION_SRC_INT_MASK,
            INTAdress::pos::noDataEnable,
            INTAdress::pos::motionsSource
      

    );
 
}

// InterruptOutputDes NoMotionCreator::describeOut(){
//     h::InfoDes x= {read::ST_ANYM_FIRST_X, h::infoDes::member(NoMotion,&NoMotion::x)};

//     std::vector<h::InfoDes> vec = (x,read::ST_ANYM_FIRST_Y, &NoMotion::y,read::ST_ANYM_FIRST_Z, &NoMotion::z);

//     return  InterruptOutputDes(read::ST_NO_MOTION,vec);

// }


PositionDescriptor * SigMotionCreator::describe(){
    RegBit mask1 ={INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR,INTAdress::mask::BMI160_INT1_NO_MOTION_MASK};
    RegBit mask2 ={INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR,INTAdress::mask::BMI160_INT2_NO_MOTION_MASK};


    return new PositionDescriptor(INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR, 
        INTAdress::enable::intEn0::BMI160_SIG_MOTION_INT_EN_MASK,
            mask1,
            mask2,
            INTAdress::intDataReg::BMI160_MOTION_SRC_INT_MASK,
            INTAdress::pos::noDataEnable,
            INTAdress::pos::motionsSource
    );
}

PositionDescriptor * AnyMotionCreator::describe(){

    RegBit mask1 ={INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR,INTAdress::mask::BMI160_INT1_NO_MOTION_MASK};
    RegBit mask2 ={INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR,INTAdress::mask::BMI160_INT2_NO_MOTION_MASK};

    const uint8_t axes = (currentEvent.x ? INTAdress::enable::dim::BMI160_X_INT_EN_MASK : 0)
            | (currentEvent.y ? INTAdress::enable::dim::BMI160_Y_INT_EN_MASK : 0)
            | (currentEvent.z ? INTAdress::enable::dim::BMI160_Z_INT_EN_MASK : 0);

    return new PositionDescriptor( INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR, 
            axes,
            mask1,
            mask2,
            INTAdress::intDataReg::BMI160_MOTION_SRC_INT_MASK,
            INTAdress::pos::noDataEnable,
            INTAdress::pos::motionsSource
    );
}

ModeDescriptor* StepDetectCreator ::describe(){

    return new ModeDescriptor( 
        INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR, INTAdress::enable::intEn2::BMI160_STEP_DETECT_INT_EN_MASK,
        {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_LOW_STEP_DETECT_MASK},
        {INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_LOW_STEP_DETECT_MASK},
        INTAdress::pos::stepDetectEnable,
        INTAdress::mask::BMI160_INT_STEP_CONFIG_0_ADDR

    );

}

ModeDescriptor* OrientCreator::describe(){
    return new  ModeDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_0_ADDR,INTAdress::enable::intEn0::BMI160_ORIENT_INT_EN_MASK,
        {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_ORIENT_MASK},
        {INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_ORIENT_MASK},
        INTAdress::interruptAdress::BMI160_INT_ORIENT_0_ADDR,
        INTAdress::pos::orientEnable
    );

}

PositionDescriptor * TapCreator::describe(){
    const uint8_t tap = this->currentEvent.double_tap ? INTAdress::enable::intEn0::BMI160_DOUBLE_TAP_INT_EN_MASK : INTAdress::enable::intEn0::BMI160_SINGLE_TAP_INT_EN_MASK;
    RegBit single1 = {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_DOUBLE_TAP_MASK};
    RegBit double1 ={INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_DOUBLE_TAP_MASK};

    RegBit single2 ={INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_DOUBLE_TAP_MASK};
    RegBit double2 ={ INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_SINGLE_TAP_MASK }; 

    RegBit map1 = (this->currentEvent.double_tap) ? single1:double1;
    RegBit map2 = this->currentEvent.double_tap? single2:double2;

    const uint8_t enablePos = this->currentEvent.double_tap ? INTAdress::pos::doubleTapEnable  :INTAdress::pos::singleTapEnable;
    return new  PositionDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_0_ADDR,
        tap,
        map1,
        map2,
        INTAdress::intDataReg::BMI160_TAP_SRC_INT_MASK,
        enablePos,
        INTAdress::pos::tapSource
        
       
    );
}

ModeDescriptor * FlatCreator::describe(){
   return new ModeDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_0_ADDR,INTAdress::enable::intEn0::BMI160_FLAT_INT_EN_MASK,      
        {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_FLAT_MASK},   
        {INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_FLAT_MASK}, 
        INTAdress::pos::flatEnable,
        INTAdress::interruptAdress::BMI160_INT_FLAT_0_ADDR
        
    );
}

PositionDescriptor * LowGCreator::describe(){
    return new PositionDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_1_ADDR, INTAdress::enable::intEn1::BMI160_LOW_G_INT_EN_MASK, 
        {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_LOW_G_MASK},   
        {INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_LOW_G_MASK}, 
        INTAdress::pos::lowGEnable,
        INTAdress::intDataReg::BMI160_LOW_HIGH_SRC_INT_MASK,
        INTAdress::pos::lowHighSource

    );
}
PositionDescriptor* HighGCreator::describe(){
    const uint8_t axes = (this->currentEvent.x ? INTAdress::enable::dim::BMI160_X_INT_EN_MASK : 0)
            | (this->currentEvent.y ? INTAdress::enable::dim::BMI160_Y_INT_EN_MASK : 0)
            | (this->currentEvent.z ? INTAdress::enable::dim::BMI160_Z_INT_EN_MASK : 0);
    return new PositionDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_1_ADDR,
        axes,
        {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_HIGH_G_MASK},   
        {INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_HIGH_G_MASK},
        INTAdress::pos::lowHighSource,
        INTAdress::intDataReg::BMI160_LOW_HIGH_SRC_INT_MASK,
        INTAdress::pos::lowHighSource
    );
}

BaseDescriptor *FIFOFullCreator::describe(){
    return new BaseDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_1_ADDR,
        fifo::BMI160_FIFO_FULL_INT_MASK,
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT1_FIFO_FULL_MASK},   // 0x20
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT2_FIFO_FULL_MASK},   // 0x02
        INTAdress::pos::fifoFullEnable
    );
}

BaseDescriptor* FIFOWatermarkCreator::describe(){
    return new BaseDescriptor(
        INTAdress::interruptAdress::BMI160_INT_ENABLE_1_ADDR,
        fifo::BMI160_FIFO_WTM_INT_MASK  ,
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT1_FIFO_WM_MASK},   // 0x20
        {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT2_FIFO_WM_MASK},   // 0x02
        INTAdress::pos::fifoWMEnable
    );

}


//  ------- Setting functions for specific events ---------

void NoMotion::update(fifoRead out){
    fired =out.data[read::ST_NO_MOTION.byte] & read::ST_NO_MOTION.mask;
  
}

void SigMotion::update(fifoRead out){
    fired = out.data[read::ST_SIG_MOT.byte] & read::ST_SIG_MOT.mask;
 
}

void AnyMotion::update(fifoRead out){
    fired = out.data[read::ST_ANY_MOT.byte] & read::ST_ANY_MOT.mask;
    if (!fired ) return;

    x= out.data[read::ST_ANYM_FIRST_X.byte] & read::ST_ANYM_FIRST_X.mask;
    y = out.data[read::ST_ANYM_FIRST_Y.byte] & read::ST_ANYM_FIRST_Y.mask;
    z = out.data[read::ST_ANYM_FIRST_Z.byte] & read::ST_ANYM_FIRST_Z.mask;
}

void StepDetect::update(fifoRead out){
    fired= out.data[read::ST_STEP.byte] & read::ST_STEP.mask;

    if (_getSteps() !=BMI160_OK);

}

StatusType StepDetect::_getSteps(){
    uint8_t buf[2] = {};
    StatusType rslt = reg->BMIGetRegs(BMI160_STEP_COUNT_0_ADDR, buf, 2);   // one burst for both bytes
    if (rslt != BMI160_OK) return rslt;

    steps = static_cast<uint16_t>(buf[1]) << 8 | buf[0];                   // high byte is [1], low byte is [0]
    return rslt;
}

void Orient::update(fifoRead out){
    fired= out.data[read::ST_ORIENT.byte] & read::ST_ORIENT.mask;
    facingDown = out.data[read::ST_ORIENT_Z.byte] & read::ST_ORIENT_Z.mask;
    facing = static_cast<event::OrientationFacing>((out.data[read::ST_ORIENT_XY.byte] & read::ST_ORIENT_XY.mask) >> 4);

}

void Tap::update(fifoRead out){
    singleTap= out.data[read::ST_STAP.byte] & read::ST_STAP.mask;
    doubleTap = out.data[read::ST_DTAP.byte]& read::ST_DTAP.mask;
    fired= singleTap | doubleTap;

    x= out.data[read::ST_TAP_FIRST_X.byte] & read::ST_TAP_FIRST_X.mask;
    y = out.data[read::ST_TAP_FIRST_Y.byte] & read::ST_TAP_FIRST_Y.mask;
    z = out.data[read::ST_TAP_FIRST_Z.byte] & read::ST_TAP_FIRST_Z.mask;

}

void Flat::update(fifoRead out){
    fired = out.data[read::ST_FLAT.byte]& read::ST_FLAT.mask;
    currentlyFlat = out.data[read::ST_FLAT_NOW.byte] & read::ST_FLAT_NOW.mask;
}

void LowG ::update(fifoRead out){
    fired = out.data[read::ST_LOW_G.byte]& read::ST_LOW_G.mask;

}

void HighG:: update(fifoRead out){
    fired = out.data[read::ST_HIGH_G.byte]& read::ST_HIGH_G.mask;
    x= out.data[read::ST_HIGH_FIRST_X.byte] & read::ST_HIGH_FIRST_X.mask;
    y= out.data[read::ST_HIGH_FIRST_Y.byte] & read::ST_ANYM_FIRST_Y.mask;
    z = out.data[read::ST_HIGH_FIRST_Z.byte]& read::ST_HIGH_FIRST_Z.mask;
    bool negative = out.data[read::ST_HIGH_SIGN.byte] & read::ST_HIGH_SIGN.mask;
    direction = negative ? event::Direction::Negative : event::Direction::Positive;

}
void DataReady::update(fifoRead out){
    fired = out.data[read::ST_DRDY.byte] & read::ST_DRDY.mask;
}

StatusType NoMotion::_setDuration(PositionDescriptor * des){
   
    uint8_t data = 0;
    uint8_t temp = 0;
    uint8_t temp_1 = 0;
    uint8_t data_array[2] = { 0 };

    // testing int 0 motion adress
    StatusType rslt = reg->BMIGetRegs(des->dur.reg, &data, 1);
    if (rslt != BMI160_OK) return rslt;
    
  
    data = helper::setField(data,des->dur.mask,2,currentEvent.duration);
  
    rslt = reg->BMISetRegs(des->dur.reg, &data, 1); // NO MOTION 0 adress
    if (rslt != BMI160_OK) return rslt;
        
    uint8_t reg_addr = INTAdress::interruptAdress::BMI160_INT_MOTION_3_ADDR;
    rslt = reg->BMIGetRegs(reg_addr, &data, 1);
    if (rslt == BMI160_OK) return rslt;
            
    temp = data & ~INTAdress::intDataPos::BMI160_NO_MOTION_SEL_BIT_MASK;
           
    temp_1 = (currentEvent.mode & INTAdress::intDataPos::BMI160_NO_MOTION_SEL_BIT_MASK); // no motion selection bits
    data = (temp | temp_1);
    data_array[1] = data;

               
    data_array[0] = helper::setField(data, 0xFC, 2, des->dur.mask);
    reg_addr = INTAdress::interruptAdress::BMI160_INT_MOTION_2_ADDR;  // no motion threshold 

    //  writing data to INT_MOTION 2 and INT_MOTION 3
    //   address simultaneously
    rslt = reg->BMISetRegs(reg_addr, data_array, 2);
                 
    return rslt;

}

uint8_t SigMotion::_maskOperator(BaseDescriptor *des ){
    return (7 & des->enableMask);
}

StatusType SigMotion::_setDuration(PositionDescriptor * des){
    
    // threshold is same field as for any motion
    uint8_t data =helper::setField(data, 0xFC, 2, des->dur.mask);

   // write data to int 1 motion adress
    StatusType rslt = reg->BMISetRegs(des->dur.reg, &data, 1);
    if (rslt != BMI160_OK)return rslt;
    
    // test int motion 3 register 
    rslt = reg->BMIGetRegs(INTAdress::interruptAdress::BMI160_INT_MOTION_3_ADDR, &data, 1);
    if (rslt != BMI160_OK) return rslt;
 

    data = helper::setField(data,  BMI160_SIG_MOTION_SEL_MASK, 1, 1); // select significant motion (BMI160_SIG_MOTION_SEL_MASK)
    data = helper::setField(data, BMI160_SIG_MOTION_SKIP_MASK, 2, static_cast<uint8_t>(this->currentEvent.skip));  // BMI160_SIG_MOTION_SKIP_MASK, 2 bits
    data = helper::setField(data, BMI160_SIG_MOTION_PROOF_MASK , 4, static_cast<uint8_t>(this->currentEvent.proof));   

    rslt = reg->BMISetRegs(INTAdress::interruptAdress::BMI160_INT_MOTION_3_ADDR, &data, 1);
        
    return rslt;
}

StatusType AnyMotion::_setDuration(PositionDescriptor* des){
   
    uint8_t data = 0;
    uint8_t temp = 0;
    uint8_t data_array[2] = { 0 };
    uint8_t dur;

    /* Configure Int Motion 0 register */
    StatusType rslt = reg->BMIGetRegs(des->dur.reg, &data, 1);
    if (rslt == BMI160_OK)
    {
        /* slope duration */
        dur = this->currentEvent.duration;

        temp = data & ~des->dur.mask;
        data = temp | (dur & des->source);

        data_array[0] = data;

        /* add slope threshold */
        data_array[1] = helper::setField(data, 0x03, 0, des->dur.mask);

        /* INT MOTION 0 and INT MOTION 1 address lie consecutively,
         * hence writing data to respective registers at one go */

        rslt = reg->BMISetRegs(des->dur.reg, data_array, 2);
    }

    return rslt;

}



StatusType StepDetect::_setMode(ModeDescriptor * des){
    StatusType rslt;
    uint8_t data[2] = { 0 };

    switch (this->currentEvent.mode){
        case StepModes::Normal:
            data[0] = 0x15;
            data[1] = 0x03;
            break;
        case StepModes::Sensitive:
            data[0] = 0x2D;
            data[1] = 0x00;
            break;
        case StepModes::Robust:
            data[0] = 0x1D;
            data[1] = 0x07;
            break;
        case StepModes::UserDefine:
            rslt = reg->BMIGetRegs(des->modeAdress, &data[0], 2);
            if (rslt == BMI160_OK)
            {
               
                data[0] = helper::setField(data[0], BMI160_STEP_DETECT_MIN_THRES_MASK, 3, BMI160_INT_STEP_CONFIG_0_ADDR);
                data[0] = helper::setField(data[0], BMI160_STEP_DETECT_STEPTIME_MIN_MASK,  0,  BMI160_INT_STEP_CONFIG_0_ADDR);
                data[1] = helper::setField(data[1], BMI160_STEP_MIN_BUF_MASK,   0,  BMI160_INT_STEP_CONFIG_1_ADDR);

         }

    }

    rslt = reg->BMISetRegs(des->modeAdress, data, 2);

    return rslt;

}



StatusType Tap::_setDuration(PositionDescriptor* des){
  
    
    uint8_t data = 0;
    uint8_t dataArray[2] = { 0 };
    uint8_t dur, shock, quiet, thres;

    /* Configure tap 0 register for tap shock,tap quiet duration
     * in case of single tap interrupt */
    StatusType  rslt = reg->BMIGetRegs(des->dur.reg, dataArray, 2);
    if (rslt == BMI160_OK)
    {
        
        if (this->currentEvent.double_tap)
        {
            dur = static_cast<uint8_t>(this->currentEvent.window);
            data= helper::setField(data,des->dur.mask,0,dur);
        }

        shock = static_cast<uint8_t>(this->currentEvent.shock);  
        data = helper::setField(data,BMI160_TAP_SHOCK_DUR_MASK,6,shock); // setting shock

        quiet = static_cast<uint8_t>(this->currentEvent.quiet);
        data = helper::setField(data,BMI160_TAP_QUIET_DUR_MASK,7,quiet);

        dataArray[0] = data;
        data = dataArray[1];

        thres = static_cast<uint8_t>(this->currentEvent.thresholdMG);
        data = helper::setField(data,BMI160_TAP_THRES_MASK ,0, thres);

        dataArray[1] = data;

        /* TAP 0 and TAP 1 address lie consecutively,
         * hence writing data to respective registers at one go */

        /* Writing to Tap 0 and Tap 1 Address simultaneously */
        rslt = reg->BMISetRegs(des->dur.reg, dataArray, 2);
    }

    return rslt;

}

StatusType Orient::_setMode(ModeDescriptor* des){
 
    uint8_t data = 0;
    uint8_t dataArray[2] = { 0, 0 };

    /* Configuring INT_ORIENT registers */
    StatusType rslt = reg->BMIGetRegs(des->modeAdress, dataArray, 2);
    if (rslt == BMI160_OK)
    {

        // orientation mode
        data = helper::setField(data,BMI160_ORIENT_MODE_MASK,0,this->currentEvent.mode);
     
        // orientation blocking
        data = helper::setField(data,BMI160_ORIENT_HYST_MASK,2,this->currentEvent.blocking);

        // orientation hysterisis
        data = helper::setField(data,BMI160_ORIENT_HYST_MASK,4,this->currentEvent.hysteresisRaw);
            
        dataArray[0] = data;
        data = dataArray[1];

        // orientation theta
        data = helper::setField(data,BMI160_ORIENT_THETA_MASK,0,this->currentEvent.thetaRaw);

        // orientation up down
        data = helper::setField(data,BMI160_ORIENT_UD_ENABLE,6,this->currentEvent.upDown);
       
        // orientation axes
        data= helper::setField(data,BMI160_AXES_EN_MASK,7,this->currentEvent.axesExchange);

        dataArray[1] = data;

        /* Writing data to INT_ORIENT 0 and INT_ORIENT 1
         * registers simultaneously */
        rslt = reg->BMISetRegs(des->modeAdress, dataArray, 2);
    }

    return rslt;

}

StatusType Flat::_setMode(ModeDescriptor* des){
  
    uint8_t data = 0;
    uint8_t dataArray[2] = { 0, 0 };

    /* Configuring INT_FLAT register */
    StatusType rslt = reg->BMIGetRegs(des->modeAdress, dataArray, 2);
    if (rslt == BMI160_OK)
    {
        // flat theta
        data = helper::setField(data,BMI160_FLAT_THRES_MASK,0,this->currentEvent.theta_raw);
        dataArray[0] = data;
       
        data = dataArray[1];
          // flat hysterysys
        data = helper::setField(data,BMI160_FLAT_HYST_MASK, 0, this->currentEvent.hysteresis_raw);

        // hold time
        data= helper::setField(data,BMI160_FLAT_HOLD_TIME_MASK,4, this->currentEvent.hold);
      
        dataArray[1] = data;

        // Writing data to INT_FLAT 0 and INT_FLAT 1
         // registers simultaneously 
        rslt = reg->BMISetRegs(des->modeAdress, dataArray, 2);
    }

    return rslt;

}

StatusType LowG::_setParam(SourceDescriptor *des){
        
   
    uint8_t dataArray[3] = { 0, 0, 0 };
    uint8_t data=0;

    /* Configuring INT_LOWHIGH register for low-g interrupt */
    StatusType rslt = reg->BMIGetRegs(INTAdress::interruptAdress::BMI160_INT_LOWHIGH_2_ADDR, &dataArray[2], 1);
    if (rslt == BMI160_OK)
    {
        // low g hysterysys
        data = helper::setField(data,BMI160_LOW_G_HYST_MASK,0,this->currentEvent.hysteresisRaw);
  
        data= helper::setField(data,BMI160_LOW_G_LOW_MODE_MASK,2,this->currentEvent.allAxes);
        dataArray[2] =data;
       
        // low g threshold
        dataArray[1] = this->currentEvent.thresholdMg;

        // low g delay
        dataArray[0] = this->currentEvent.durationMs;

        /* Writing data to INT_LOWHIGH 0,1,2 registers simultaneously*/
        rslt = reg->BMISetRegs(INTAdress::interruptAdress::BMI160_INT_LOWHIGH_0_ADDR, dataArray, 3);
    }

    return rslt;
}

StatusType HighG::_setParam(SourceDescriptor * des){

    uint8_t dataArray[3] = { 0, 0, 0 };

    StatusType rslt = reg->BMIGetRegs(INTAdress::interruptAdress::BMI160_INT_LOWHIGH_2_ADDR, &dataArray[0], 1);
    if (rslt == BMI160_OK)
    {
        // raw hysterysys
        dataArray[0] = helper::setField(dataArray[0],BMI160_HIGH_G_HYST_MASK,6,this->currentEvent.hysteresisRaw);
        // high g duration
        dataArray[1] = this->currentEvent.durationMs;

        // high g duration threshold
        dataArray[2] = this->currentEvent.thresholdMg;
        rslt = reg->BMISetRegs(INTAdress::interruptAdress::BMI160_INT_LOWHIGH_2_ADDR, dataArray, 3);
    }

    return rslt;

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

        if (_statusInt[r::BMI160_INT_STATUS_0]){
            rslt = reg->BMIGetRegs(BMI160_INT_STATUS_ADDR, &data.data[r::BMI160_INT_STATUS_0], 1);
            if (rslt != BMI160_OK) return;
        }
        if (_statusInt[r::BMI160_INT_STATUS_1]){
            rslt = reg->BMIGetRegs(BMI160_INT_STATUS_ADDR + 1, &data.data[r::BMI160_INT_STATUS_1], 1);
            if (rslt != BMI160_OK) return;
        }
        if (_statusInt[r::BMI160_INT_STATUS_2]){
            rslt = reg->BMIGetRegs(BMI160_INT_STATUS_ADDR + 2, &data.data[r::BMI160_INT_STATUS_2], 1);
            if (rslt != BMI160_OK) return;
        }
        if (_statusInt[r::BMI160_INT_STATUS_3]){
            rslt = reg->BMIGetRegs(BMI160_INT_STATUS_ADDR + 3, &data.data[r::BMI160_INT_STATUS_3], 1);
        }
    

    return rslt;

}

void StatusReader::updateStatusInt(read::status* status){
    _statusInt[*status] =true;
    
}

StatusType StatusReader::readSensorData(SensorStrategy* strategy){
    SensorData out;
    strategy->readData(&out);

}
void StatusReader::attach(Interrupt * interrupt){

    _events.push_back(interrupt);
}
StatusType StatusReader::readEvent(){

    fifoRead data = {0};
    StatusType rslt=_readInterruptState(data);
   if ( rslt != BMI160_OK) return rslt;
    
 
    for (Interrupt* event : _events){
        // uint8_t fired=data[event->getOutputDes()->fired.byte] & event->getOutputDes()->fired.mask;
        // if ( fired!=0){
        //     if (event->getOutputDes()->hasInfo){
        //         const uint8_t size=event->getOutputDes()->info.size();
        //         std::vector<uint8_t> arr(size);
        //         for (uint8_t  i : event->getOutputDes()->info){
                    
        //             arr.push_back((data.status3 & i));
                    
        //         }

        //     }
            _notify(event,data);
    }  
}

void StatusReader::_notify(Interrupt * event, fifoRead data){
    event->update(data);

}

// ----------FIFO handling --------------

StatusType FIFOHandling::setFIFOConfig(uint8_t config, uint8_t enable){
  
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

StatusType FIFOHandling::getFIFOData(uint8_t * data){
   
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
    rslt = reg->BMIGetRegs(fifo::BMI160_FIFO_DATA_ADDR, data, _info->length);
        
    return rslt;
}