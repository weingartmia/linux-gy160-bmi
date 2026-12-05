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
        StatusType readInterruptState(fifoRead &data);
        StatusType readSensorData(SensorStrategy *factory);

    private:
        Register* reg;
        std::map<read::status, bool> _statusInt;
  

};


class I2CBus{

    public:
        StatusType linuxI2CRead(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);
        StatusType linuxI2CWrite(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len);


};

class SPIBus{
    public:
        StatusType linuxSPIRead(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);
        StatusType linuxSPIWrite(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len);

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
         _cachedPower ;
};

class AccelStrategy: SensorStrategy{
    public:
        StatusType readData(SensorData* out) override;
        StatusType init() override;

    private:
        StatusType _processUnderSampling();
        StatusType _setPower() override;
        StatusType _prepareBuffer(uint8_t * data, uint8_t adress) override;
};
class GyroStrategy:SensorStrategy{
    public:
        StatusType readData(SensorData* out) override;
        StatusType init() override;
    private:
        StatusType _setPower() override;
        StatusType _prepareBuffer(uint8_t * data, uint8_t adress) override;

};




class IntEvent{  // public abstract interface for assembling and reading interrupts

    public:
        IntEvent();

        
        StatusType configureInt(Interrupt *event,Route route);
      
    private:
       StatusReader _reader;
       IntSettingHandler _handler;
    
};

class IntSettingHandler{ // class for checking availibity binding between interrupts
    public:
        h::BindingStatus control(h::IntInfo*info);
    private:
       
        bool _checkRouting(h::IntInfo info, h::IntInfo *newInfo);
        bool _checkMotions(h::IntInfo info, h::IntInfo *newInfo);
        

        std::vector<h::IntInfo> _info;

};



class INTPinConfiguration{ // class for configuring pins

    public:
        StatusType setIntSignal(Route route);
    private :
          
        uint8_t _allBits(const INTAdress::PinMasks& m);
        uint8_t _pinBits(const INTAdress::PinMasks& m, const INTPinConfig& c);

        StatusType _configIntOut(Route route);
        StatusType _configLatch();
       

        INTPinConfig* _intConfig;
        Register* reg;


};


class BaseDescriptor{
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


class InterruptOutput {
    protected:
        bool _fired;
};

class NoMotionOutput {
    public:

};



class Interrupt{ // abstract class for all interrputs
    public:
        Interrupt();

        
        virtual StatusType configureInt(Route route) =0;
        read::status * getStatus();
        h::IntInfo * getPinInfo();
       
    protected:
    
        virtual StatusType _enableEvent(BaseDescriptor * des) ;
       
        virtual uint8_t _maskOperator(BaseDescriptor * des);

        virtual void _describe() =0;

        StatusType _mapFeatureInterrupt( BaseDescriptor * m, Route route); 

       
        event::InterruptEvent currentEvent;
        h::IntInfo _intPinInfo;
        read::status  status;


        Register * reg;
        INTPinConfiguration _pins;
        
};


// -----Specific types of interrupts-------

class SystemInterrupt:public Interrupt{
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
        virtual StatusType _setSource( SourceDescriptor * des);
        virtual StatusType _setParam(SourceDescriptor * des);
        SourceDescriptor* _des

};

class PosInterrupt:public SourceInterrupt{
    public:
        StatusType configureInt(Route route) override;
        StatusType _enableEvent(BaseDescriptor * des) override;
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
        StatusType _enableEvent(BaseDescriptor *des) override {PosInterrupt::_enableEvent(des)}; 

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
