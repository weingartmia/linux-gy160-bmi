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

class StatusReader{ // reading register centralized system 
    public:
        void updateStatusInt(read::status *status);
        StatusType readEvent();
        StatusType readSensorData(SensorStrategy *strategy);

    private:
        void _notify(Interrupt * event); // subject related notify from concrete observer
        StatusType _readInterruptState(fifoRead &data);
        Register* reg;

        std::map<read::status, bool> _statusInt;


};


class RegWriter {
public:
    void add(const RegField& f, uint8_t value) { items.push_back({f.reg, f.mask, value}); }

    StatusType flush(RegisterBus& bus) {
        std::sort(items.begin(), items.end(),
                  [](const Item& a, const Item& b) { return a.reg < b.reg; });
        size_t i = 0;
        while (i < items.size()) {
            const uint8_t first = items[i].reg;
            uint8_t last = first;
            size_t j = i;
            while (j < items.size() && items[j].reg <= last + 1) last = items[j++].reg;   // contiguous run

            const uint8_t n = last - first + 1;
            if (n > 4) return BMI160_E_OUT_OF_RANGE;
            uint8_t buf[4] = {};

            StatusType r = bus.BMIGetRegs(first, buf, n);          // one read for the run
            if (r != BMI160_OK) return r;

            for (; i < j; ++i)
                buf[items[i].reg - first] = helper::setField(buf[items[i].reg - first],
                                                items[i].mask, __builtin_ctz(items[i].mask), items[i].value);

            r = bus.BMISetRegs(first, buf, n);                     // one write for the run
            if (r != BMI160_OK) return r;
        }
        return BMI160_OK;
    }
private:
    struct Item { uint8_t reg, mask, value; };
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

class FIFOHandling{ // fifo responsibilities

    public:
        FIFOHandling();
        StatusType getFIFOData(uint8_t * data);
        StatusType setFIFOConfig(uint8_t config, uint8_t enable);
        

    private:
        StatusType _setDown(uint8_t fifoDown);
        StatusType _getByteCounter(uint16_t  * bytes);
        StatusType _flush();
        FIFOInfo * _info;
        Register* reg;
        
};

class SensorStrategy{ // strategy for providing standart interface for sensors
    public:
        virtual StatusType readData(SensorData* out);
        virtual StatusType init();
    protected:
        StatusType _readBufferData(SensorData* out, const int16_t size, uint8_t adress);
        StatusType _setConfig(uint8_t configAdress,  uint8_t rangeAdress);
        virtual StatusType _prepareBuffer(uint8_t *data,  uint8_t adress)= 0;
        StatusType _processBitSetting(uint8_t *data, uint8_t mask,  uint8_t threshold, uint8_t settingValue);

        virtual StatusType _setPower();
        Register * reg;
        SensorConfig * _config;
        uint8_t  _cachedPower ;
};

class AccelStrategy final : SensorStrategy{
    public:
        StatusType readData(SensorData* out) override;
        StatusType init() override;

    private:
        StatusType _processUnderSampling(uint8_t * data);
        StatusType _setPower() override;
        StatusType _prepareBuffer(uint8_t * data, uint8_t adress) override;
};
class GyroStrategy final :SensorStrategy{
    public:
        StatusType readData(SensorData* out) override;
        StatusType init() override;
    private:
        StatusType _setPower() override;
        StatusType _prepareBuffer(uint8_t * data, uint8_t adress) override;

};


// ----------- Classes orientented about behaviour for interrupts--------

class IntEvent{  //  facade pattern providing public interface for assembling and reading interrupts

    public:
        IntEvent();

        static std::vector<Interrupt*> getEvents();
        StatusType configureInt(Interrupt *event,Route route);
      
    private:
       StatusReader _reader;
       IntSettingHandler _handler;

       std::vector<Interrupt*> _interrupts; // cached  observers 
    
};

class IntSettingHandler{ // class for checking availibity binding between interrupts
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

class AbstractInterruptFactory{ // abstract factory 

    public:
        
        virtual InterruptOutputDes * makeOutputDescriptor() =0;
        virtual StatusType enableEvent(BaseDescriptor * des);
        virtual uint8_t _maskOperator(BaseDescriptor* des);

    
        StatusType mapFeatureInterrupt(BaseDescriptor* m, Route route);
        INTPinConfiguration  pins;
    protected:
        Register * reg;

};

// ------ concrete factories-----

class SystemInterruptFactory : public AbstractInterruptFactory{
    public:
  
        InterruptOutputDes * makeOutputDescriptor() override;
        StatusType mapHardwareInterrupt(BaseDescriptor * des, Route route);

};

class ModeInterruptFactory: public AbstractInterruptFactory{
    public:
    
        InterruptOutputDes * makeOutputDescriptor() override;
        StatusType _setMode( ModeDescriptor * des );
    
};

class PositionInterruptFactory : public AbstractInterruptFactory{

    public:
        StatusType create();
        StatusType enableEvent(BaseDescriptor * des) override;
        StatusType setSource( SourceDescriptor * des);
        StatusType setParam(SourceDescriptor * des) {};
        StatusType setDuration(PositionDescriptor * des) {};

};

class InterruptCreator{ // factory method creator
    public:
        virtual StatusType configureInt(Route route) =0;
        virtual void describe(Interrupt * e) =0;
        
};

class NoMotionCreator: public InterruptCreator{
    public:
        StatusType configureInt(Route route) override;
        void describe() override;
};

// ------Structure of interrupts-------

// **** common descriptors****
class BaseDescriptor{ // Product returned by system interrupt and abstract factory
    public:
        BaseDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1, RegBit map2,uint8_t enablePos);
        uint8_t enableReg;
        uint8_t enableMask;
        RegBit map1;
        RegBit map2;

        uint8_t enablePos;

};
class SourceDescriptor : public BaseDescriptor{
    public:
        SourceDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1, RegBit map2,uint8_t enablePos, uint8_t source, uint8_t sourcePos);
        uint8_t source;
        uint8_t sourcePos;
        
};

class PositionDescriptor : public SourceDescriptor{
    public:
        PositionDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1, RegBit map2,uint8_t enablePos, uint8_t source, uint8_t sourcePos, RegBit dur );
        RegBit dur;

};

class ModeDescriptor: public BaseDescriptor{
    public:
        ModeDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1,RegBit map2, uint8_t enablePos, uint8_t modeAdress);
        uint8_t modeAdress;

};

//****Output adress information  */

class InfoDes{
    public:
        read::StatusBit data;
        read::specialFlag flag;

};


class InterruptOutputDes {
    public:
        InterruptOutputDes(read::StatusBit fired, std::vector<InfoDes> info);
        read::StatusBit fired;
   
        std::vector<InfoDes> info;
        bool hasInfo;
};

// ----Output data----

class OutputData{
    public:
        bool fired;

};

class NoMotionOutput: OutputData{
    public:
        uint16_t x;
        uint16_t y;
        uint16_t z;
};




// *** Interrupt products ***
class Interrupt{ // abstract class for all interrputs returned by abstract factory
    public:
        Interrupt();

        
       
        read::status * getStatus();
        h::IntInfo * getPinInfo();
        InterruptOutputDes * getOutputDes();
        virtual void update();

        bool fired;
       
    protected:
    
        // virtual StatusType _enableEvent(BaseDescriptor * des) ;
       
        // virtual uint8_t _maskOperator(BaseDescriptor * des);

   

        // StatusType _mapFeatureInterrupt( BaseDescriptor * m, Route route); 

       
        event::InterruptEvent currentEvent;
        h::IntInfo _intPinInfo;
        read::status  status;
        InterruptOutputDes * _outDes;


        Register * reg;
       
        
};


// -----Specific types of interrupts-------

class SystemInterrupt:public Interrupt{ // product of system factory
    public:
        StatusType configureInt(Route route) override;

    protected:
        StatusType _mapHardwareInterrupt(BaseDescriptor * des, Route route);
        BaseDescriptor *_des;

};

class SourceInterrupt: public Interrupt{
    public:
        StatusType configureInt(Route route) override;
    protected:
       
        SourceDescriptor* _des;

};

class PosInterrupt:public SourceInterrupt{
    public:
        StatusType configureInt(Route route) override;
        StatusType enableEvent(BaseDescriptor * des) override;
    protected:
        PositionDescriptor* _des;
        virtual StatusType _setDuration(PositionDescriptor * des);
        
};

class ModeInterrupt:public Interrupt{
    public:
        StatusType configureInt(Route route) override;
    protected:
        virtual StatusType _setMode( ModeDescriptor * des );
        ModeDescriptor* _des;


};
//  ------Contrete interrupts-----
class DataReady:public SystemInterrupt{
    public:
    
        void _describe() override;
 
};

class NoMotion: public PosInterrupt{
    public:     
        
        StatusType _setDuration(PositionDescriptor * des) override;
        

        void _describe() override;
     
        event::NoMotion currentEvent;

};


class SigMotion:public PosInterrupt{

    public:
        StatusType _enableEvent(BaseDescriptor * des) override {Interrupt::_enableEvent(des);};
       
        StatusType _setDuration(PositionDescriptor * des) override;

        uint8_t _maskOperator(BaseDescriptor * des ) override;
       

        void _describe() override;

        event::SigMotion currentEvent;

};

class AnyMotion :public PosInterrupt{
    public:
       
        StatusType _setDuration(PositionDescriptor * des) override;
     
       void _describe() override;

        event::AnyMotion currentEvent;


};

class StepDetect: public ModeInterrupt{
    public:

        StatusType _setMode(ModeDescriptor * des) override;

        void _describe() override;

        event::StepDetect currentEvent;
};

class Tap: public PosInterrupt{
    public:

        StatusType _enableEvent(BaseDescriptor * des) override {Interrupt::_enableEvent(des);}; // skipping parents class default implemenation
        StatusType _setDuration(PositionDescriptor *) override;
    
 
        void _describe() override;

        event::Tap currentEvent;

};
class Orient: public ModeInterrupt{
    public:
     
        StatusType _setMode(ModeDescriptor * des) override;
        void _describe() override;

        event::Orientation currentEvent;

};

class Flat: public ModeInterrupt{
    public:
      
        StatusType _setMode(ModeDescriptor* des) override;

        void _describe() override;

        event::Flat currentEvent;

};

class LowG: public SourceInterrupt{
    public:

        void _describe() override;

        StatusType _setParam(SourceDescriptor* des) override;

        event::LowG currentEvent;

};

class HighG : public SourceInterrupt{
    public:

        void _describe() override;

        StatusType _setParam(SourceDescriptor* des)override;
        StatusType _enableEvent(BaseDescriptor *des) override {PosInterrupt::_enableEvent(des);}; 

        event::HighG currentEvent;

};

class FIFOFull : public SystemInterrupt{

    public:
        void _describe() override;
    

};

class FIFOWatermark: public SystemInterrupt{
    public:
        void _describe() override;
    private:

        StatusType _setConfigWM(uint8_t data);
};


class CalibrationFOC{

};
