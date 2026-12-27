#include <stdint.h>
#include <stddef.h>
#include "include/sensorAPI/SettingDefinition.h"
#include "include/sensorAPI/bufferDefinition.h"
#include <functional>
#include <algorithm> 

#include <map>


class Register{// singleton global helper for reading a writing
    public:
        static void makeInstance(Setting* setting);
        static Register* getInstance();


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
    protected:
        Register(Setting* setting);
   
    private:
        static Register* _instance;
        Setting * _setting;


};
 template<class T,class S>
class StatusReader{ // reading register centralized system 
    public:
        StatusReader(){
            reg(Register::getInstance())
        };
        void attach(Interrupt<T,S>* interrupt) {  _events.push_back(interrupt); updateStatusInt(interrupt);} // attaching observers
    
        StatusType readEvent();
    
    private:
        void updateStatusInt(Interrupt<T,S>* interrupt) {
            read::info s = e->getDes().read;
           
            _statusInt[s.main.byte] =true;
            _statusInt[s.byteDetails] = true;
            
        };
        void _notify(Interrupt<T,S> * event, fifoRead data) {event->update(data);}; // subject related notify from concrete observer
        StatusType _readInterruptState(fifoRead &data);
        Register* reg;
        std::vector<Interrupt<T,S>*> _events; // cached  observers 
        std::map<read::status, bool> _statusInt = {
            read::BMI160_INT_STATUS_0 = false;
            read::BMI160_INT_STATUS_1 = false;
            read::BMI160_INT_STATUS_2 = false;
            read::BMI160_INT_STATUS_3 = false;
        };


};


class RegWriter { // helper for writing series 
    public:
        ~RegWriter() = default;
        void add( uint8_t mask,uint8_t adress, uint8_t value) { items.push_back({adress, mask, value}); }

        StatusType flush();
    private:
        struct Item {uint8_t mask;uint8_t adress; uint8_t value;};
        std::vector<Item> items;


};

class Bus{ // virtual interface for communication
    public:
        virtual StatusType linuxRead(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len)=0;
       virtual StatusType linuxWrite(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len)=0;

};


class I2CBus final: public Bus{

    public:
        StatusType linuxRead(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len) override;
        StatusType linuxWrite(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len)override;


};

class SPIBus final: public Bus{
    public:
        StatusType linuxRead(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len) override;
        StatusType linuxWrite(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len) override;

};


// ----------- Classes orientented about behaviour for interrupts--------


class IntSettingHandler{ // class for checking availabity binding between interrupts
    public:
        h::BindingStatus control(h::IntInfo*info);
    private:
       
        bool _checkRouting(h::IntInfo info, h::IntInfo *newInfo);
        bool _checkMotions(h::IntInfo info, h::IntInfo *newInfo);
        

        std::vector<h::IntInfo> _info; // pin info from selected interrupts

};



class INTPinConfiguration{ // class for configuring pins

    public:
        StatusType setIntSignal(Route route);
    private:
          
        uint8_t _allBits(const INTAdress::PinMasks& m);
        uint8_t _pinBits(const INTAdress::PinMasks& m, const INTPinConfig& c);

        StatusType _configIntOut(Route route);
        StatusType _configLatch();
       

        INTPinConfig* _intConfig;
        Register* reg;


};

// --------Classes for creating structure of interrupts ---------
class BaseDescriptor;

template <class instance>
class AbstractInterruptFactory{ // abstract factory 

    public:
       
        virtual StatusType enableEvent(BaseDescriptor * des);
        virtual uint8_t _maskOperator(BaseDescriptor* des){return ((1 << des->enablePos) & des->enableMask);}
       

        static instance * getInstance() { static instance inst; return inst; };
        

        StatusType mapFeatureInterrupt(BaseDescriptor* m, Route route);
        
    protected:
        Register * reg;
    
        AbstractInterruptFactory() = default;
        AbstractInterruptFactory(const AbstractInterruptFactory&) = delete;
        AbstractInterruptFactory& operator=(const AbstractInterruptFactory&) = delete;


};

// ------ concrete factories-----

class SystemInterruptFactory : public AbstractInterruptFactory<SystemInterruptFactory>{
    public:
       
        StatusType mapHardwareInterrupt(BaseDescriptor * des, Route route);

};

class PositionInterruptFactory : public AbstractInterruptFactory<PositionInterruptFactory>{

    public:
       
        StatusType enableEvent(BaseDescriptor * des) override;
        StatusType setSource( PositionDescriptor * des);
      
       

};

template<class Event>
class InterruptCreator{ // factory method creator
    public:
        
        Event* make(Route route);
       
       
    protected:
        virtual StatusType configureInt(Route route) =0;
       
        virtual void  writeReg() {}; // optional template method

        template<class Factory>
        StatusType _standartConfig(BaseDescriptor * des, Route route, Factory* factory ){
            StatusType rslt =factory->enableEvent(des);
            if (rslt != BMI160_OK) return rslt;
                rslt = _pins.setIntSignal(route);
            if (rslt != BMI160_OK) return rslt;
            rslt = factory->mapFeatureInterrupt(des,route);
        }


        INTPinConfiguration  _pins;
        RegWriter * _writer;
        StatusReader _reader;
        IntSettingHandler _handler;

        Event * _prototype;

     
};

class DataReadyCreator: public InterruptCreator<DataReady>{
    public:
        StatusType configureInt(Route route) override;

        DataReady *_prototype;
     

};

class NoMotionCreator: public InterruptCreator<NoMotion>{
    public:
        StatusType configureInt(Route route) override;
       
        void  writeReg() override;

};

class SigMotionCreator : public InterruptCreator<SigMotion>{
    public:
        StatusType configureInt(Route route) override;
   
        void writeReg() override;

};

class AnyMotionCreator : public InterruptCreator<AnyMotion>{
    public:
        StatusType configureInt(Route route) override;
  
        void writeReg() override;

};

class StepDetectCreator: public InterruptCreator<StepDetect>{
    public:
       StatusType configureInt(Route route) override;
        void writeReg() override;
        
};

class TapCreator : public InterruptCreator<Tap>{
    public:
       StatusType configureInt(Route route) override;
        void writeReg() override;
    
};

class OrientCreator : public InterruptCreator<Orient>{
    public:
        StatusType configureInt(Route route) override; 
        void writeReg() override;
        
};

class FlatCreator : public InterruptCreator<Flat>{
    public:
        StatusType configureInt(Route route) override;

        void writeReg() override;
 
};

class LowGCreator: public InterruptCreator<LowG>{
    public:
        StatusType configureInt(Route route) override;
     
        void writeReg() override;

};

class HighGCreator : public InterruptCreator<HighG>{
   public:
        StatusType configureInt(Route route) override;
    
        void writeReg() override;

};

class FIFOFullCreator : public InterruptCreator<FIFOFull>{
    public:
        StatusType configureInt(Route route) override;
   

};

class FIFOWatermarkCreator : public InterruptCreator<FIFOWatermark>{
    public:
        StatusType configureInt(Route route) override;
    
    private:
        StatusType _setConfigWM(uint8_t data);

};
// ------Structure of interrupts-------

// **** common descriptors****
class BaseDescriptor{ // Product returned by system interrupt and abstract factory
    public:
        BaseDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1, RegBit map2,uint8_t enablePos, read::info read);
        uint8_t enableReg;
        uint8_t enableMask;
        RegBit map1;
        RegBit map2;
        read::info read;

        uint8_t enablePos;

};
class PositionDescriptor : public BaseDescriptor{
    public:
        PositionDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1, RegBit map2,uint8_t enablePos,read::info read, uint8_t source, uint8_t sourcePos);
        uint8_t source;
        uint8_t sourcePos;
        
};


//**** Output adress information  ****

class InterruptOutputDes {
    public:
        InterruptOutputDes(read::StatusBit fired, std::vector<uint8_t> info);
        read::StatusBit fired;
   
        std::vector<uint8_t> info;
        bool hasInfo;
};


// *** Interrupt products ***
template < typename des, typename setting>
class Interrupt{ // abstract class for all interrputs returned by abstract factory
    public:
        Interrupt(){
            reg(Register::getInstance())
        };
     
        read::status * getStatus();
        h::IntInfo * getPinInfo() { return &_intPinInfo;};
        setting * getSetting(){ return &currentEvent;};

        des * getDes(){ if (_des == nullptr) describe(); return _des};
    
        virtual void update(fifoRead data) {
            fired= data.data[_des->read.main.byte] & _des->read.main.mask;
        };
        
        virtual void describeIntPin(Route route) =0;


        bool fired;
       
    protected:

        virtual void describe() =0;

        des* _des;
        setting currentEvent;
        h::IntInfo _intPinInfo;
  
        Register * reg;
        
};



//  ------Contrete interrupts-----
class DataReady:public Interrupt< BaseDescriptor,event::None>{
    public:
        void describeIntPin(Route route) override;
        void describe() override;
        
};

class NoMotion: public Interrupt<PositionDescriptor, event::NoMotion>{
    public:     

        void describeIntPin(Route route) override;
        void describe() override;
     

};


class SigMotion:public Interrupt <PositionDescriptor, event::SigMotion>{

    public:
        void describe() override;
        void describeIntPin(Route route) override;
        void update(fifoRead data) override;
        uint8_t x,y,z;

};

class AnyMotion :public Interrupt<PositionDescriptor, event::AnyMotion>{
    public:
        void describeIntPin(Route route) override;
        void describe() override;    
        void update(fifoRead data);
        uint8_t x,y,z;
        


};

class StepDetect: public Interrupt<BaseDescriptor, event::StepDetect>{
    public:
        void describeIntPin(Route route) override;
        void describe() override;    
        void update(fifoRead out) override;
        
        uint16_t steps;
    private:
        StatusType _getSteps();

};

class Tap: public Interrupt<PositionDescriptor, event::Tap>{
    public:
       bool doubleTap;
       bool singleTap;
       uint8_t x,y,z;

        void describeIntPin(Route route) override;
        void describe() override;
       void update(fifoRead out) override;

};
class Orient: public Interrupt<BaseDescriptor, event::Orientation>{
    public:
        bool facingDown;
        event::OrientationFacing facing;
        void describeIntPin(Route route) override;
        void describe() override;
        void update(fifoRead out) override;
};

class Flat: public Interrupt<BaseDescriptor, event::Flat>{
    public:
        void describeIntPin(Route route) override;
        void describe() override;   
        void update(fifoRead out) override; 
        bool currentlyFlat;
  

};

class LowG: public Interrupt<PositionDescriptor, event::LowG>{
    public:
        void describeIntPin(Route route) override;
        void describe() override;    
        void update(fifoRead out) override;


};

class HighG : public Interrupt<PositionDescriptor,event::HighG>{
    public:
        void describeIntPin(Route route) override;
        void describe() override;
        void update(fifoRead out) override;
        uint8_t x,y,z;
        event::Direction direction;


};

class FIFOFull : public Interrupt<BaseDescriptor, event::None>{
    public:
        void describeIntPin(Route route) override;
        void describe() override;
        void update(fifoRead out) override;

};

class FIFOWatermark: public Interrupt<BaseDescriptor, event::None>{
    public:
        void describeIntPin(Route route) override;
        void describe() override;
        void update(fifoRead out) override;

};


class GetDataAbstraction{ 
    public:
        virtual StatusType init(Setting *_setting) =0; 
        virtual SensorData *read() =0;
 
    protected:
        SensorData *_cachedData;
};



class FIFOHandling : public GetDataAbstraction{ // first in first data out responsibilities

    public:
        FIFOHandling(FIFOWatermark * wm,FIFOFull * fl, bool isGyro);
        StatusType init(Setting * seting) override;
        SensorData * read() override;
       

        StatusType readHeaderData( bool isGyro);

    private:
       enum class FrameStatus {Ok, Incomplete, OverRead, Invalid };
        StatusType _setFIFOConfig(FIFOEnable* config, uint8_t enable);

        // **** setting FIFO config functions****
        StatusType _setDown(uint8_t fifoDown);
        StatusType _getByteCounter(uint16_t  * bytes);
        StatusType _flush();

        // **** getting data ****
        StatusType _getFIFOData();
        FrameStatus _checkFrameValidity(uint16_t i, size_t &payload);

        bool _checkSkippedFrames();

        bool _checkFrameIndex(uint16_t * i, uint16_t len);
        void _unpackSkippedFrame(uint16_t * index);
        void _unpackSensorTimeFrame(uint16_t * index);
        void _unpackFrame(uint16_t* index,uint16_t * sensorIndex, uint8_t len, uint8_t unpack);
        void _unpackData(uint16_t  startIndex );
        void _moveNextFrame(uint16_t * index, uint8_t len);

        FIFOInfo * _info;
        Register* reg;

        FIFOFull *_full;
        FIFOWatermark *_watermark;

        bool _isGyro;

        uint8_t *_cachedRaw;
        uint16_t _idx;

     
        
};

class SensorStrategy : public GetDataAbstraction{ // strategy for providing standart interface for sensors
    public:
        SensorStrategy(DataReady* r);
        SensorData *  read() override;
       
    protected:

     
        virtual StatusType _readData(SensorData* out) =0;
        StatusType _readBufferData(SensorData* out, const int16_t size, uint8_t adress);
        StatusType _setConfig(uint8_t configAdress,  uint8_t rangeAdress);
        virtual StatusType _prepareBuffer(uint8_t *data,  uint8_t adress)= 0;
        StatusType _processBitSetting(uint8_t *data, uint8_t mask,  uint8_t threshold, uint8_t settingValue);

        virtual StatusType _setPower() =0;

        Register * reg;
        SensorConfig * _config;
        uint8_t  _cachedPower ;
        DataReady* _reader;
};

class AccelStrategy final : public SensorStrategy{
    public:
       using SensorStrategy::SensorStrategy;
        StatusType init(Setting * setting) override;

    private:
        StatusType _readData(SensorData* out) override;
        StatusType _processUnderSampling(uint8_t * data);
        StatusType _setPower() override;
        StatusType _prepareBuffer(uint8_t * data, uint8_t adress) override;
};
class GyroStrategy final : public SensorStrategy{
    public:
        using SensorStrategy::SensorStrategy;
        StatusType init(Setting * setting) override;
    private:
         StatusType _readData(SensorData* out) override;
        StatusType _setPower() override;
        StatusType _prepareBuffer(uint8_t * data, uint8_t adress) override;

};


