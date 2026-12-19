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
        void attach(Interrupt* interrupt); // attching observers
        void updateStatusInt(read::status *status);
        StatusType readEvent();
        StatusType readSensorData(SensorStrategy *strategy);

    private:
        void _notify(Interrupt * event, fifoRead data); // subject related notify from concrete observer
        StatusType _readInterruptState(fifoRead &data);
        Register* reg;
        std::vector<Interrupt*> _events; // cached  observers 
        std::map<read::status, bool> _statusInt;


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

class FIFOHandling{ // first in first out responsibilities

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
template <class instance>
class AbstractInterruptFactory{ // abstract factory 

    public:
       
        virtual StatusType enableEvent(BaseDescriptor * des);
        virtual uint8_t _maskOperator(BaseDescriptor* des);
        virtual StatusType create(Route route,PositionDescriptor *des);

        static instance * getInstance() { static instance inst; return inst; };
        

        StatusType mapFeatureInterrupt(BaseDescriptor* m, Route route);
        INTPinConfiguration  pins;
    protected:
        Register * reg;
    
        AbstractInterruptFactory() = default;
        AbstractInterruptFactory(const AbstractInterruptFactory&) = delete;
        AbstractInterruptFactory& operator=(const AbstractInterruptFactory&) = delete;


};

// ------ concrete factories-----

class SystemInterruptFactory : public AbstractInterruptFactory<SystemInterruptFactory>{
    public:
        StatusType create(Route route,PositionDescriptor *des) override;
        StatusType mapHardwareInterrupt(BaseDescriptor * des, Route route);

};

class ModeInterruptFactory: public AbstractInterruptFactory<ModeInterruptFactory>{
    public:
        StatusType create(Route route, )
};

class PositionInterruptFactory : public AbstractInterruptFactory<PositionInterruptFactory>{

    public:
        StatusType create(Route route,PositionDescriptor *des) override;
        StatusType enableEvent(BaseDescriptor * des) override;
        StatusType setSource( PositionDescriptor * des);
        StatusType setParam(PositionDescriptor * des) {};
       

};

template < typename des, typename setting>
class InterruptCreator{ // factory method creator
    public:
        virtual StatusType configureInt(Route route) =0;
        virtual des * describe() =0;
        virtual InterruptOutputDes describeOut()=0;
        virtual void  writeReg(des * d, setting * set) {}; // optional template method
    protected:
        RegWriter * _writer;
        setting currentEvent;
        
        
};

class DataReadyCreator: public InterruptCreator< BaseDescriptor,event::None>{
    public:
        StatusType configureInt(Route route) override;
        BaseDescriptor * describe() override;
        InterruptOutputDes describeOut() override;

};

class NoMotionCreator: public InterruptCreator< PositionDescriptor, event::NoMotion>{
    public:
        StatusType configureInt(Route route) override;
        PositionDescriptor * describe() override;
        InterruptOutputDes describeOut() override;
        void  writeReg(PositionDescriptor * d,event::NoMotion * set) override;

};

class SigMotionCreator : public InterruptCreator<PositionDescriptor, event::SigMotion>{
    public:
        StatusType configureInt(Route route) override;
        PositionDescriptor * describe() override;
        InterruptOutputDes describeOut() override;
        void writeReg(PositionDescriptor* d, event::SigMotion * set) override;

};

class AnyMotionCreator : public InterruptCreator<PositionDescriptor, event::AnyMotion>{
    public:
        StatusType configureInt(Route route) override;
        PositionDescriptor * describe() override;
        InterruptOutputDes describeOut() override;
        void writeReg(PositionDescriptor* d, event::AnyMotion * set) override;

};

class StepDetectCreator: public InterruptCreator<ModeDescriptor,event::StepDetect>{
    public:
       StatusType configureInt(Route route) override;
        ModeDescriptor * describe() override;
        InterruptOutputDes describeOut() override;
        void writeReg(ModeDescriptor * des, event::StepDetect * set) override;
        
};

class TapCreator : public InterruptCreator<PositionDescriptor, event::Tap>{
    public:
       StatusType configureInt(Route route) override;
        PositionDescriptor * describe() override;
        InterruptOutputDes describeOut() override;
        void writeReg(PositionDescriptor * des, event::Tap * set) override;
    
};

class OrientCreator : public InterruptCreator<ModeDescriptor, event::Orientation>{
    public:
        StatusType configureInt(Route route) override;
        ModeDescriptor * describe() override;
        InterruptOutputDes describeOut() override;
        void writeReg(ModeDescriptor * des, event::Orientation * set) override;
        
};

class FlatCreator : public InterruptCreator<ModeDescriptor, event::Flat>{
    public:
        StatusType configureInt(Route route) override;
        ModeDescriptor * describe() override;
        InterruptOutputDes describeOut() override;
        void writeReg(ModeDescriptor * des, event::Flat * set) override;
 
};

class LowGCreator: public InterruptCreator<PositionDescriptor, event::LowG>{
    public:
        StatusType configureInt(Route route) override;
        PositionDescriptor * describe() override;
        InterruptOutputDes describeOut() override;
        void writeReg(PositionDescriptor * des, event::LowG * set) override;

};

class HighGCreator : public InterruptCreator<PositionDescriptor, event::HighG>{
   public:
        StatusType configureInt(Route route) override;
        PositionDescriptor * describe() override;
        InterruptOutputDes describeOut() override;
        void writeReg(PositionDescriptor * des, event::HighG * set) override;

};

class FIFOFullCreator : public InterruptCreator<BaseDescriptor,  event::None>{
    public:
        StatusType configureInt(Route route) override;
        BaseDescriptor * describe() override;
        InterruptOutputDes describeOut() override;

};

class FIFOWatermarkCreator : public InterruptCreator<BaseDescriptor, event::None>{
    public:
        StatusType configureInt(Route route) override;
        BaseDescriptor * describe() override;
        InterruptOutputDes describeOut() override;
    private:
        StatusType _setConfigWM(uint8_t data);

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
class PositionDescriptor : public BaseDescriptor{
    public:
        PositionDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1, RegBit map2,uint8_t enablePos, uint8_t source, uint8_t sourcePos);
        uint8_t source;
        uint8_t sourcePos;
        
};

class ModeDescriptor: public BaseDescriptor{
    public:
        ModeDescriptor(uint8_t enableReg, uint8_t enableMask, RegBit map1,RegBit map2, uint8_t enablePos, uint8_t modeAdress);
        uint8_t modeAdress;

};

//**** Output adress information  ****

class InterruptOutputDes {
    public:
        InterruptOutputDes(read::StatusBit fired, std::vector<uint8_t> info);
        read::StatusBit fired;
   
        std::vector<uint8_t> info;
        bool hasInfo;
};

// // ----Output data----

// class OutputData{
//     public:
//         bool fired;

// };

// class NoMotionOutput: OutputData{
//     public:
//         uint16_t x;
//         uint16_t y;
//         uint16_t z;
// };




// *** Interrupt products ***
class Interrupt{ // abstract class for all interrputs returned by abstract factory
    public:
        Interrupt();

        
       
        read::status * getStatus();
        h::IntInfo * getPinInfo();
        InterruptOutputDes * getOutputDes();
        void setOutputDes(InterruptOutputDes * des);
        virtual void update(fifoRead data);

        bool fired;
       
    protected:
    
        // virtual StatusType _enableEvent(BaseDescriptor * des) ;
       
        // virtual uint8_t _maskOperator(BaseDescriptor * des);

   

        // StatusType _mapFeatureInterrupt( BaseDescriptor * m, Route route); 

       
        // event::InterruptEvent currentEvent;
        h::IntInfo _intPinInfo;
        read::status  status;
        InterruptOutputDes * _outDes;


        Register * reg;
       
        
};



//  ------Contrete interrupts-----
class DataReady:public Interrupt{
    public:
        void update(fifoRead override);
};

class NoMotion: public Interrupt{
    public:     
        
        // StatusType _setDuration(PositionDescriptor * des) override;
        

        // void _describe() override;
        void update(fifoRead data) override;

   
     
        // event::NoMotion currentEvent;

};


class SigMotion:public Interrupt{

    public:
        void update(fifoRead data) override;
        uint8_t x,y,z;
        // StatusType _enableEvent(BaseDescriptor * des) override {Interrupt::_enableEvent(des);};
       
        // StatusType _setDuration(PositionDescriptor * des) override;

        // uint8_t _maskOperator(BaseDescriptor * des ) override;
       

        // void _describe() override;

        

};

class AnyMotion :public Interrupt{
    public:
        void update(fifoRead data);
        uint8_t x,y,z;
        
       
    //     StatusType _setDuration(PositionDescriptor * des) override;
     
    //    void _describe() override;

    //     event::AnyMotion currentEvent;


};

class StepDetect: public Interrupt{
    public:
        void update(fifoRead out) override;
        
        uint16_t steps;
    private:
        StatusType _getSteps();

    //     StatusType _setMode(ModeDescriptor * des) override;

    //     void _describe() override;

    //     event::StepDetect currentEvent;
};

class Tap: public Interrupt{
    public:
       bool doubleTap;
       bool singleTap;
       uint8_t x,y,z;

       void update(fifoRead out) override;
        // StatusType _enableEvent(BaseDescriptor * des) override {Interrupt::_enableEvent(des);}; // skipping parents class default implemenation
        // StatusType _setDuration(PositionDescriptor *) override;
    
 
        // void _describe() override;

        // event::Tap currentEvent;

};
class Orient: public Interrupt{
    public:
        bool facingDown;
        event::OrientationFacing facing;
        void update(fifoRead out) override;
};

class Flat: public Interrupt{
    public:
        void update(fifoRead out) override; 
        bool currentlyFlat;
        // StatusType _setMode(ModeDescriptor* des) override;

        // void _describe() override;

        // event::Flat currentEvent;

};

class LowG: public Interrupt{
    public:
        void update(fifoRead out) override;


    //     void _describe() override;

    //     StatusType _setParam(SourceDescriptor* des) override;

    //     event::LowG currentEvent;

};

class HighG : public Interrupt{
    public:
        void update(fifoRead out) override;
        uint8_t x,y,z;
        event::Direction direction;
        // void _describe() override;

        // StatusType _setParam(SourceDescriptor* des)override;
        // StatusType _enableEvent(BaseDescriptor *des) override {PosInterrupt::_enableEvent(des);}; 

        // event::HighG currentEvent;

};

class FIFOFull : public Interrupt{
    public:
        void update(fifoRead out) override;

};

class FIFOWatermark: public Interrupt{
    public:
        void update(fifoRead out) override;

};


class CalibrationFOC{

};
