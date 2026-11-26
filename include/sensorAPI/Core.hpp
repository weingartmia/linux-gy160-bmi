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
        IntEvent(Register* reg, Route* route, event::INTPinConfig* intPinConfig);

        
        StatusType configureInt(Interrupt event,Route route);
        StatusType configureDataReady(INTPin pin );
 
    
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
        StatusType setIntSignal();
    private :
          
        uint8_t _allBits(const INTAdress::PinMasks& m);
        uint8_t _pinBits(const INTAdress::PinMasks& m, const event::INTPinConfig& c);

        StatusType _configIntOut(Route route);
        StatusType _configLatch();
       

        event::INTPinConfig* _intConfig;
        Register* reg;


};

class Interrupt{ // abstract class for all interrputs
    public:
        Interrupt(Register* reg);

        
        virtual StatusType configureInt(Route route);
       
    protected:
    
        virtual StatusType _enableEvent(event::des::Descriptor des) ;
        virtual StatusType _disableEvent();

        virtual StatusType _setDuration(event::des::Descriptor des);
        virtual StatusType _setSource(event::des::Descriptor des);

        virtual event::des::Descriptor _describe(Route route );

        StatusType _mapFeatureInterrupt(const event::des::Descriptor m, Route route); 


        Register * reg;
        event::InterruptEvent currentEvent;
        IntMediator mediator;
     

};

class DataReady:public Interrupt{
    public:
        StatusType configureInt(Route route);
       
        StatusType _disableEvent() override;
        StatusType _setDuration(event::des::Descriptor des) override =0;
        StatusType _setSource(event::des::Descriptor des) override =0;

        event::des::Descriptor _describe(Route route) override;
    private:
        StatusType _mapHardwareInterrupt(event::des::Descriptor des, Route route);


};



class NoMotion: public Interrupt{
    public:

        StatusType _enableEvent(event::des::Descriptor des) override;
        StatusType _disableEvent() override;
        StatusType _setDuration(event::des::Descriptor des) override;
        

        event::des::Descriptor _describe(Route route) override;

        event::NoMotion currentEvent;

};


class SigMotion:public Interrupt{

    public:
        StatusType _enableEvent(event::des::Descriptor des) override;
        StatusType _disableEvent() override;
        StatusType _setDuration(event::des::Descriptor des) override;
       

        event::des::Descriptor _describe(Route route) override;

        event::SigMotion currentEvent;

};

class AnyMotion :public Interrupt{
    public:
        StatusType _disableEvent() override;
        StatusType _setDuration(event::des::Descriptor des) override;
     
        event::des::Descriptor _describe(Route route) override;

        event::AnyMotion currentEvent;


};

class StepDetect: public Interrupt{
    public:
        StatusType configureInt(Route route) override;
        StatusType _disableEvent() override;
        StatusType _setDuration(event::des::Descriptor des) override =0;
        StatusType _setSource(event::des::Descriptor des) override=0;

        event::des::Descriptor _describe(Route route) override;
};

class Tap: public Interrupt{
    public:
        StatusType _enableEvent(event::des::Descriptor) override;
        StatusType _disableEvent() override;
        StatusType _setDuration(event::des::Descriptor des) override =0;
    

        event::des::Descriptor _describe(Route route) override;

};
class Orient: public Interrupt{
    public:
        StatusType _disableEvent() override;
        StatusType _setDuration(event::des::Descriptor) override =0;
        StatusType _setSource(event::des::Descriptor) override =0;

        event::des::Descriptor _describe(Route route) override;

};

class Flat: public Interrupt{
    public:
        StatusType _disableEvent() override;
        StatusType _setDuration(event::des::Descriptor) override =0;
        StatusType _setSource(event::des::Descriptor) override =0;
       

        event::des::Descriptor _describe(Route route) override;

};

class LowG: public Interrupt{
    public:
        StatusType _disableEvent() override;
        StatusType _setDuration(event::des::Descriptor des) override= 0;
       

        event::des::Descriptor _describe(Route route) override;

};

class HighG : public Interrupt{
 public:
        StatusType _disableEvent() override;
        StatusType _setDuration(event::des::Descriptor des) override= 0;
       

        event::des::Descriptor _describe(Route route) override;

};

class FIFOFull : public Interrupt{
    

};

class FIFOWatermark: public Interrupt{

};


class CalibrationFOC{

};
