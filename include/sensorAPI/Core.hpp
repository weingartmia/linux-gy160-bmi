#include <stdint.h>
#include <stddef.h>
#include "include/sensorAPI/SettingDefinition.h"
#include "include/sensorAPI/bufferDefinition.h"
#include <functional>

class Register{
    public:
        Register(Setting* setting);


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

   
    private:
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
        FIFOHandling(Register* reg);
        int8_t getFIFOData();
    private:
        Register* reg;
        

};


class IntEvent{  // interface for assembling interrupts

    public:
        IntEvent(Register* reg);

        
        StatusType configureInt(Interrupt event,Route route);
        StatusType configureDataReady(INTPin pin );
    private:
    Register * reg;
    
};

class IntMediator{
    public:
        void setContext();
        IntSettingHandler* getHandler();
        INTPinConfiguration * getPins();

    private:
       IntSettingHandler* _handler = nullptr;
       INTPinConfiguration * _pins = nullptr;

};

class IntSettingHandler{ // class for checking availibity binding between interrupts
    public:
        bool control();
    private:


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
        BaseDescriptor(uint8_t enableReg, uint8_t enableMask, event::des::RegBit map1, event::des::RegBit map2,uint8_t enablePos);
        uint8_t enableReg;
        uint8_t enableMask;
        event::des::RegBit map1;
        event::des::RegBit map2;

        uint8_t enablePos;

};


class PositionDescriptor : public BaseDescriptor{
    public:
        PositionDescriptor(uint8_t enableReg, uint8_t enableMask, event::des::RegBit map1, event::des::RegBit map2,uint8_t enablePos, uint8_t source, uint8_t sourcePos);
        uint8_t source;
        uint8_t sourcePos;



};

class Interrupt{ // abstract class for all interrputs
    public:
        Interrupt(Register* reg);

        
        virtual StatusType configureInt(Route route);
       
    protected:
    
        virtual StatusType _enableEvent(BaseDescriptor * des) ;
        virtual StatusType _disableEvent();
        virtual uint8_t _maskOperator(BaseDescriptor * des);

        virtual StatusType _setDuration( PositionDescriptor * des);
        virtual StatusType _setSource( PositionDescriptor * des);

        virtual StatusType _setMode( BaseDescriptor * des );

        virtual BaseDescriptor * _describe();

        StatusType _mapFeatureInterrupt( BaseDescriptor * m, Route route); 


        Register * reg;
        event::InterruptEvent currentEvent;
        IntMediator mediator;

     

};

class DataReady:public Interrupt{
    public:
        DataReady(Register* reg);
        StatusType configureInt(Route route);
       
        StatusType _disableEvent() override;
        StatusType _setDuration(PositionDescriptor * des) override =0;
        StatusType _setSource(PositionDescriptor * des) override =0;

        BaseDescriptor* _describe() override;
    private:
        StatusType _mapHardwareInterrupt(BaseDescriptor * des, Route route);


};



class NoMotion: public Interrupt{
    public:
        NoMotion(Register* reg);
        StatusType _enableEvent(BaseDescriptor * des) override;
        StatusType _disableEvent() override;
        StatusType _setDuration(PositionDescriptor * des) override;
        

        BaseDescriptor * _describe() override;

        Register * reg;

        event::NoMotion currentEvent;

};


class SigMotion:public Interrupt{

    public:
        StatusType _enableEvent(BaseDescriptor * des) override;
        StatusType _disableEvent() override;
        StatusType _setDuration(PositionDescriptor * des) override;

        uint8_t _maskOperator(BaseDescriptor * des ) override;
       

        BaseDescriptor * _describe() override;

        event::SigMotion currentEvent;

};

class AnyMotion :public Interrupt{
    public:
        StatusType _disableEvent() override;
        StatusType _setDuration(PositionDescriptor * des) override;
     
        BaseDescriptor * _describe() override;

        event::AnyMotion currentEvent;


};

class StepDetect: public Interrupt{
    public:
        StatusType configureInt(Route route) override;
        StatusType _disableEvent() override;
        StatusType _setDuration(PositionDescriptor * des) override =0;
        StatusType _setSource(PositionDescriptor * des) override=0;

        StatusType _setMode(BaseDescriptor * des) override;

        BaseDescriptor * _describe() override;

        event::StepDetect currentEvent;
};

class Tap: public Interrupt{
    public:
        StatusType _enableEvent(BaseDescriptor *) override;
        StatusType _disableEvent() override;
        StatusType _setDuration(PositionDescriptor * des) override =0;
    

        BaseDescriptor * _describe() override;

};
class Orient: public Interrupt{
    public:
        StatusType _disableEvent() override;
        StatusType _setDuration(PositionDescriptor *) override =0;
        StatusType _setSource(PositionDescriptor *) override =0;

        BaseDescriptor * _describe() override;

};

class Flat: public Interrupt{
    public:
        StatusType _disableEvent() override;
        StatusType _setDuration(PositionDescriptor *) override =0;
        StatusType _setSource(PositionDescriptor *) override =0;
       

        BaseDescriptor * _describe() override;

};

class LowG: public Interrupt{
    public:
        StatusType _disableEvent() override;
        StatusType _setDuration(PositionDescriptor * des) override= 0;
       

        BaseDescriptor * _describe() override;

};

class HighG : public Interrupt{
 public:
        StatusType _disableEvent() override;
        StatusType _setDuration(PositionDescriptor * des) override= 0;
       

        BaseDescriptor * _describe() override;

};

class FIFOFull : public Interrupt{
    

};

class FIFOWatermark: public Interrupt{

};


class CalibrationFOC{

};
