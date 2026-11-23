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


class IntEvent{ 

    public:
        IntEvent(Register* reg, Route* route, event::INTPinConfig* intPinConfig);
        
    private:
        Register* reg;
        Route* _route;
        event::INTPinConfig* _intConfig;

        //  ---Configuting pins--

        // helpers for bit manipulation
        uint8_t allBits(const INTAdress::PinMasks& m);
        uint8_t pinBits(const INTAdress::PinMasks& m, const event::INTPinConfig& c);

        StatusType _configIntOut();
        StatusType _configLatch();
        StatusType _setIntSignal();

        // ---Configuring interrputs for pins ---
        // preparing
       
        StatusType _enableInt(uint8_t mask, event::des::RegBit enable);
        StatusType _disablePin();
        // setting
        StatusType _setDuration();
        StatusType _setSource();
        StatusType _MapFeatureInterrupt(const event::EventMap& m, Route route);
        // assembling
        StatusType _configureInt(Interrupt event,INTPin pin);

  
};

class Interrupt{ // abstract class for all interrputs
    public:
        Interrupt(Register* reg);
       
       

        virtual StatusType enableEvent(event::des::Descriptor des) ;
        virtual StatusType disableEvent();

        virtual StatusType setDuration(event::des::Descriptor des);
        virtual StatusType setSource(event::des::Descriptor des);

         virtual event::des::Descriptor describe(INTPin pin ) =0;

       
    protected:

       
       
        Register * reg;
        event::InterruptEvent currentEvent;

      

};

class NoMotion: public Interrupt{
    public:

        // uint8_t mask;
        // uint8_t adress;
        StatusType enableEvent(event::des::Descriptor des) override;
        StatusType disableEvent() override;
        StatusType setDuration() override;
        StatusType setSource() override;

        event::des::Descriptor describe(INTPin pin) override;

        event::NoMotion currentEvent;

    

};
class DataReady:public Interrupt{
    public:
        // uint8_t mask;
        // uint8_t adress;
       
        StatusType disableEvent() override;
        StatusType setDuration() override;
        StatusType setSource() override;

        event::des::Descriptor describe(INTPin pin) override;


};

class SigMotion:public Interrupt{

    public:
        StatusType disableEvent() override;
        StatusType setDuration() override;
        StatusType setSource() override;

        event::des::Descriptor describe(INTPin pin) override;

};

class AnyMotion :public Interrupt{
    public:
        StatusType disableEvent() override;
        StatusType setDuration() override;
        StatusType setSource() override;

        event::des::Descriptor describe(INTPin pin) override;


};
class CalibrationFOC{

};
