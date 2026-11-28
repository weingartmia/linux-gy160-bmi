#include <stdint.h>
#include <stddef.h>
#include "include/sensorAPI/SettingDefinition.h"
#include "include/sensorAPI/bufferDefinition.h"
#include <functional>
#include <algorithm> 
#include <algorithm>

class Register{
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

class FIFOHandling{

    public:
        FIFOHandling();
        int8_t getFIFOData();
    private:
        Register* reg;
        

};


class IntEvent{  // interface for assembling interrupts

    public:
        IntEvent();

        
        StatusType configureInt(Interrupt event,Route route);
        StatusType configureDataReady(INTPin pin );
    private:
        Register * reg;
    
};

class IntMediator{ // common class for providing helpers
    public:
        void setContext();
        ~IntMediator();
        IntSettingHandler* getHandler();
        INTPinConfiguration * getPins();

    private:
       IntSettingHandler* _handler = nullptr;
       INTPinConfiguration * _pins = nullptr;

};

class IntSettingHandler{ // class for checking availibity binding between interrupts
    public:
        h::BindingStatus control(h::IntInfo*info);
    private:
       
        bool _checkRouting(h::IntInfo info, h::IntInfo *newInfo);
        bool _checkMotions(h::IntInfo info, h::IntInfo *newInfo);
        

        std::vector<h::IntInfo> _info;

};

class StatusReader{

};

class INTPinConfiguration{ // class for configuring pins

    public:
        StatusType setIntSignal(Route route);
    private :
          
        uint8_t _allBits(const INTAdress::PinMasks& m);
        uint8_t _pinBits(const INTAdress::PinMasks& m, const event::INTPinConfig& c);

        StatusType _configIntOut(Route route);
        StatusType _configLatch();
       

        event::INTPinConfig* _intConfig;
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


class PositionDescriptor : public BaseDescriptor{
    public:
        PositionDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1, RegBit map2,uint8_t enablePos, uint8_t source, uint8_t sourcePos);
        uint8_t source;
        uint8_t sourcePos;



};

class Interrupt{ // abstract class for all interrputs
    public:
        Interrupt();

        
        virtual StatusType configureInt(Route route);
       
    protected:
    
        virtual StatusType _enableEvent(BaseDescriptor * des) ;
        virtual StatusType _disableEvent();
        virtual uint8_t _maskOperator(BaseDescriptor * des);

        virtual BaseDescriptor * _describe();

        StatusType _mapFeatureInterrupt( BaseDescriptor * m, Route route); 
        


        Register * reg;
        event::InterruptEvent currentEvent;
        IntMediator mediator;

     

};


class SystemInterrupt:public Interrupt{

    protected:
        StatusType _mapHardwareInterrupt(BaseDescriptor * des, Route route);

};

class PosInterrupt:public Interrupt{
    public:
        StatusType configureInt(Route route) override;
        StatusType _enableEvent(BaseDescriptor * des) override;
    protected:
       
        virtual StatusType _setDuration( PositionDescriptor * des);
        virtual StatusType _setSource( PositionDescriptor * des);
};

class ModeInterrupt:public Interrupt{
    protected:
        virtual StatusType _setMode( BaseDescriptor * des );


};

class DataReady:public SystemInterrupt{
    public:
        DataReady();
        StatusType configureInt(Route route);
       
        StatusType _disableEvent() override;
        BaseDescriptor* _describe() override;
   
    
};

class NoMotion: public PosInterrupt{
    public:
        NoMotion();
       
        StatusType _disableEvent() override;
        StatusType _setDuration(PositionDescriptor * des) override;
        

        BaseDescriptor * _describe() override;

        event::NoMotion currentEvent;

};


class SigMotion:public PosInterrupt{

    public:
        StatusType _enableEvent(BaseDescriptor * des) override;
        StatusType _disableEvent() override;
        StatusType _setDuration(PositionDescriptor * des) override;

        uint8_t _maskOperator(BaseDescriptor * des ) override;
       

        BaseDescriptor * _describe() override;

        event::SigMotion currentEvent;

};

class AnyMotion :public PosInterrupt{
    public:
        StatusType _disableEvent() override;
        StatusType _setDuration(PositionDescriptor * des) override;
     
        BaseDescriptor * _describe() override;

        event::AnyMotion currentEvent;


};

class StepDetect: public ModeInterrupt{
    public:
        StatusType configureInt(Route route) override;
        StatusType _disableEvent() override;

        StatusType _setMode(BaseDescriptor * des) override;

        BaseDescriptor * _describe() override;

        event::StepDetect currentEvent;
};

class Tap: public ModeInterrupt{
    public:
        StatusType _enableEvent(BaseDescriptor *) override;
        StatusType _disableEvent() override;
 
        BaseDescriptor * _describe() override;

        event::Tap currentEvent;

};
class Orient: public ModeInterrupt{
    public:
        StatusType _disableEvent() override;

        BaseDescriptor * _describe() override;

};

class Flat: public ModeInterrupt{
    public:
        StatusType _disableEvent() override;

        BaseDescriptor * _describe() override;

};

class LowG: public ModeInterrupt{
    public:
        StatusType _disableEvent() override;

        BaseDescriptor * _describe() override;

};

class HighG : public ModeInterrupt{
 public:
        StatusType _disableEvent() override;

        BaseDescriptor * _describe() override;

};

class FIFOFull : public SystemInterrupt{
    

};

class FIFOWatermark: public SystemInterrupt{

};


class CalibrationFOC{

};
