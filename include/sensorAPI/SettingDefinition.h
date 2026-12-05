#ifndef BMI160_DEFS_H_
#define BMI160_DEFS_H_
#include "bufferDefinition.h"

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/kernel.h>

#else
#include <stdint.h>
#include <stddef.h>
#include <array>
#include <variant>
#endif



namespace sensor{
    enum class  powerModAccel : uint8_t{
        normal = Accel::powerMode::BMI160_ACCEL_NORMAL_MODE,
        lowPower =Accel::powerMode::BMI160_ACCEL_LOWPOWER_MODE,
        suspend =Accel::powerMode::BMI160_ACCEL_SUSPEND_MODE


    };

    enum class powerModeGyro : uint8_t{
        normal = Gyro::powerMode::BMI160_GYRO_NORMAL_MODE,
        fastStartUp =Gyro::powerMode::BMI160_GYRO_FASTSTARTUP_MODE,
        suspend =Gyro::powerMode::BMI160_GYRO_SUSPEND_MODE

    };
}


struct SensorConfig{
    uint8_t power;
    uint8_t outputDataRange;
    uint8_t rate;
    uint8_t bandwidth;
    bool readTime = true;

};

struct SensorData{
    // std::array<int16_t,3> gyro;
    // std::array<int16_t,3> accel;
    uint32_t sensorTime;
    int16_t x;
    int16_t y;
    int16_t z;


};

// -------- INT pin interrupt state settings -----------



namespace event {
    struct DataReady {};

    enum class  SigSkip  : uint8_t { S1_5 =0, S3=1, S6=2, S12=3 };
    enum class SigProof : uint8_t { S0_25 =0, S0_5 =1, S1 =2, S2 =3};
    enum class TapShock  : uint8_t { Ms50 =0, Ms75=1 }; // milis
    enum class TapQuiet  : uint8_t { Ms30 =0, Ms20=1 };
    enum class  TapWindow : uint8_t { Ms50 =0, Ms100 =1, Ms150=2, Ms200=3, Ms250=4, Ms375=5, Ms500=6, Ms700=7 };
  

    struct SigMotion { // shares the any-motion output
        uint8_t   thresholdMG = 20;// same as no motion threshold values 
        
        SigSkip  skip  = SigSkip::S3;
        SigProof proof = SigProof::S0_25;
    };
    struct AnyMotion  { 
        uint8_t duration = 2;
        uint8_t threshold =20; // same as no motion threshold values 

        uint8_t samples= 2; 
        bool x= true, y= true, z= true;
    };
    struct NoMotion   { 
        uint8_t threshold =20; // 0..40
        // Sensitive = 10,   about 39 mg at ±2 g (3.91 mg per step)
        // Normal    = 20,   about 78 mg at ±2 g
        // Relaxed   = 40,    about 156 mg at ±2 g

        uint8_t duration = 6;
        uint8_t mode = 0; // 0 is slow motion, 1 is no motion
        bool x= true, y= true, z= true;
    };

   

    struct Tap {
        bool      double_tap   = false;
        uint8_t    thresholdMG = 5; // 0..31 
            // Sensitive = 0-6   about 375 mg at ±2 g (62.5 mg per step)
            // Normal    = 7-10  about 625 mg at ±2 g
            // Firm      = 16-31  about 1 g at ±2 g
      
        TapShock  shock  = TapShock::Ms50;
        TapQuiet  quiet  = TapQuiet::Ms30;
        TapWindow window = TapWindow::Ms250;   // maximum gap before the second tap
    };

    struct Orientation {
        uint8_t mode = 0;             // 0 symmetrical, 1 high asymmetrical, 2 low asymmetrical
        uint8_t blocking = 2;          // 0..3
        uint8_t hysteresisRaw = 4;           // 0..15
        uint8_t thetaRaw = 6;                // 0..63, blocking angle
        bool upDown = true;
        bool axesExchange = false;
    };

    struct Flat {
        uint8_t theta_raw = 8;                // 0..63
        uint8_t hold = 1;                     // 0..3 -> 0, 640, 1280, 2560 ms
        uint8_t hysteresis_raw = 0;           // 0..7
    };

    struct LowG {                             // free fall
        double  thresholdMg = 375;
        double  durationMs  = 20;
        uint8_t hysteresisRaw = 1;           // 0..3
        bool    allAxes = 0;             
        // 0 single-axes mode = one of the axes is below threshold
        // 1 all  axes = require all three axes below the threshold
    };

    struct HighG {                            // shock
        double  thresholdMg = 2000;
        double  durationMs  = 20;
        uint8_t hysteresisRaw = 2;           // 0..3
        bool x = true, y = true, z = true;
    };

    struct StepDetect{
        uint16_t stepDetectorEn = 1;
        uint16_t minThreshold = 2;
        uint16_t steptime_min = 3;
        StepModes mode = StepModes::Normal;
        uint16_t step_min_buf = 3;
    };



    // only one valid interrupt at a time
    using InterruptEvent = std::variant<DataReady, AnyMotion, SigMotion, NoMotion, Tap, Orientation, Flat, LowG, HighG, StepDetect>;

    // struct EventMap {
    //     uint8_t reg1, mask1;        // register and bit for INT1
    //     uint8_t reg2, mask2;        // register and bit for INT2
    // };

    // // one overload per event; the compiler picks it
    // constexpr EventMap eventMap(const DataReady&) {
    //     return {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT1_DATA_READY_MASK, INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT2_DATA_READY_MASK};
    // }
    // constexpr EventMap eventMap(const AnyMotion&) {
    //     return {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_SLOPE_MASK, INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_SLOPE_MASK};
    // }
    // constexpr EventMap eventMap(const SigMotion&) {              //  shares the any-motion output with any no and significal
    //     return {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_SLOPE_MASK, INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_SLOPE_MASK};
    // }
    // constexpr EventMap eventMap(const NoMotion&) {
    //     return {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_NO_MOTION_MASK, INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_NO_MOTION_MASK};
    // }
    // constexpr EventMap eventMap(const Tap& t) {                  // depends on a runtime setting, so a function is the right shape
    //     return t.double_tap
    //         ? EventMap{INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_DOUBLE_TAP_MASK,INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_DOUBLE_TAP_MASK}
    //         : EventMap{INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_SINGLE_TAP_MASK, INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_SINGLE_TAP_MASK};
    // }
    

  
        // description for dataready interrupt event
        // Descriptor describe(const DataReady&) {
        //     return {{INTAdress::interruptAdress::BMI160_INT_ENABLE_1_ADDR, INTAdress::enable::intEn1::BMI160_DATA_RDY_INT_EN_MASK},
        //     {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT1_DATA_READY_MASK},
        //     {INTAdress::interruptAdress::BMI160_INT_MAP_1_ADDR, INTAdress::mask::BMI160_INT2_DATA_READY_MASK}};
        // }

        // // description for no motion, any motion, sig motion since they are sharing same configuration
        // Descriptor describe(const NoMotion& e) {
        //     const uint8_t axes = (e.x ? INTAdress::enable::intEn2::BMI160_NO_MOTION_X_INT_EN_MASK : 0)
        //                | (e.y ? INTAdress::enable::intEn2::BMI160_NO_MOTION_Y_INT_EN_MASK : 0)
        //                | (e.z ? INTAdress::enable::intEn2::BMI160_NO_MOTION_Z_INT_EN_MASK : 0);
        //      return {{INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR, axes},
        //         {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR,INTAdress::mask::BMI160_INT1_NO_MOTION_MASK},
        //         {INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR,INTAdress::mask::BMI160_INT2_NO_MOTION_MASK}};
        // }
        // // description for step detect
        // Descriptor describe(const StepDetect&) {
        //     return {{INTAdress::interruptAdress::BMI160_INT_ENABLE_2_ADDR, INTAdress::enable::intEn2::BMI160_STEP_DETECT_INT_EN_MASK},
        //     {INTAdress::interruptAdress::BMI160_INT_MAP_0_ADDR, INTAdress::mask::BMI160_INT1_LOW_STEP_DETECT_MASK},
        //     {INTAdress::interruptAdress::BMI160_INT_MAP_2_ADDR, INTAdress::mask::BMI160_INT2_LOW_STEP_DETECT_MASK}};
        // }



    
}

namespace read{
    enum status : uint8_t{
        BMI160_INT_STATUS_0 = 1, // step detector,sig motion,any motion, pmu trigger, double tap,single tap, oriantation flat
        BMI160_INT_STATUS_1 = 2,// no motion, fifo watermark,fifo full, data ready, low g, high g
        BMI160_INT_STATUS_2 = 4,// details of the event
        BMI160_INT_STATUS_3 = 8
    };

    struct infoStatus{
        status intStatus;
        bool enabled;
    };

    struct readingStatus{
        infoStatus intStatus0 = { BMI160_INT_STATUS_0, false};
        infoStatus intStatus1 = { BMI160_INT_STATUS_1, false};
        infoStatus intStatus2 = { BMI160_INT_STATUS_2, false};
        infoStatus intStatus3 = { BMI160_INT_STATUS_3, false};

    };

    struct StatusBit { uint8_t byte; uint8_t mask; };

// INT_STATUS_0 (data[0])
    constexpr StatusBit ST_STEP      {0, 0x01};
    constexpr StatusBit ST_SIG_MOT   {0, 0x02};
    constexpr StatusBit ST_ANY_MOT   {0, 0x04};
    constexpr StatusBit ST_DTAP      {0, 0x10};
    constexpr StatusBit ST_STAP      {0, 0x20};
    constexpr StatusBit ST_ORIENT    {0, 0x40};
    constexpr StatusBit ST_FLAT      {0, 0x80};

// INT_STATUS_1 (data[1])
    constexpr StatusBit ST_HIGH_G    {1, 0x04};
    constexpr StatusBit ST_LOW_G     {1, 0x08};
    constexpr StatusBit ST_DRDY      {1, 0x10};
    constexpr StatusBit ST_FIFO_FULL {1, 0x20};
    constexpr StatusBit ST_FIFO_WM   {1, 0x40};
    constexpr StatusBit ST_NO_MOTION {1, 0x80};

// INT_STATUS_2 (data[2])
    constexpr StatusBit ST_ANYM_FIRST_X {2, 0x01};
    constexpr StatusBit ST_ANYM_FIRST_Y {2, 0x02};
    constexpr StatusBit ST_ANYM_FIRST_Z {2, 0x04};
    constexpr StatusBit ST_ANYM_SIGN    {2, 0x08};   // 1 = negative
    constexpr StatusBit ST_TAP_FIRST_X  {2, 0x10};
    constexpr StatusBit ST_TAP_FIRST_Y  {2, 0x20};
    constexpr StatusBit ST_TAP_FIRST_Z  {2, 0x40};
    constexpr StatusBit ST_TAP_SIGN     {2, 0x80};   // 1 = negative

    // INT_STATUS_3 (data[3])
    constexpr StatusBit ST_HIGH_FIRST_X {3, 0x01};
    constexpr StatusBit ST_HIGH_FIRST_Y {3, 0x02};
    constexpr StatusBit ST_HIGH_FIRST_Z {3, 0x04};
    constexpr StatusBit ST_HIGH_SIGN    {3, 0x08};   // 1 = negative
    constexpr StatusBit ST_ORIENT_XY    {3, 0x30};   // 2 bits
    constexpr StatusBit ST_ORIENT_Z     {3, 0x40};   // 1 = facing down
    constexpr StatusBit ST_FLAT_NOW     {3, 0x80};   // 1 = currently flat



    // struct NoMotion{
    //     bool fired;

    // }
}

namespace h{

    enum BindingStatus{
        OK,
        RARE_STANDART_CONFLICT,
        ALREADY_USED,
        MOTIONS_CONFLICT

    };

    enum class Type {
        rare,
        standart
    };

    struct IntInfo{
        Route route;
        Events specificEvent;
        Type type;


    };

    enum class Events{
        DataReady,
        NoMotion,
        SigMotion,
        AnyMotion,
        Tap,
        Orientation,
        Flat,
        HighG,
        LowG,
        StepDetect
    };
}


enum class Route { None, Int1, Int2, Both };

struct INTPinConfig{

    Polarity polarity = Polarity::ActiveHigh;
    Drive drive =  Drive::PushPull;
    Trigger trigger = Trigger::Edge;
    Latch latch = Latch::None;


};

struct RegBit{
    uint8_t reg;
    uint8_t mask;
};

struct fifoRead{
    uint8_t status0;
    uint8_t status1;
    uint8_t status2;
    uint8_t status3;

};

struct FIFOInfo{
 
    /*! While calling the API  "bmi160_get_fifo_data" , length stores
     *  number of bytes in FIFO to be read (specified by user as input)
     *  and after execution of the API ,number of FIFO data bytes
     *  available is provided as an output to user
     */
    uint16_t length;
    /*! FIFO time enable */
    uint8_t fifoTimeEnable;
    /*! Enabling of the FIFO header to stream in header mode */
    uint8_t fifoHeaderEnable;
    /*! Streaming of the Accelerometer, Gyroscope
     * sensor data or both in FIFO */
    uint8_t fifoDataEnable;
    /*! Will be equal to length when no more frames are there to parse */
    uint16_t acceByteStartIdx;
    /*! Will be equal to length when no more frames are there to parse */
    uint16_t gyroByteStartIdx;
    /*! Will be equal to length when no more frames are there to parse */
    // uint16_t aux_byte_start_idx;
    /*! Value of FIFO sensor time time */
    uint32_t sensorTime;
    /*! Value of Skipped frame counts */
    uint8_t skippedFrameCount;
    
};
// struct bmi160INTSetting
// {
//     /*! Interrupt channel */
//     enum BMI160Channel channelINT = BMI160_INT_CHANNEL_1;

//     /*! Select Interrupt */
//     enum BMI160IntTypes  intType = BMI160_ACC_GYRO_DATA_RDY_INT;

//     /*! Structure configuring Interrupt pins */
//     struct  bmi160INTPinSetting INTpinSetting;

//     /*! Union configures required interrupt */
//     union BMI160IntTypeConfig IntTypeConfig;

//     /*! FIFO FULL INT 1-enable, 0-disable */
//     uint8_t fifo_full_int_en : 1;

//     /*! FIFO WTM INT 1-enable, 0-disable */
//     uint8_t fifo_wtm_int_en : 1;
// };






// struct bmi160INTPinSetting
// {
// #ifdef LITTLE_ENDIAN

//     /*! To enable either INT1 or INT2 pin as output.
//      * 0- output disabled ,1- output enabled */
//     uint16_t output_en : 1;

//     /*! 0 - push-pull 1- open drain,only valid if output_en is set 1 */
//     uint16_t output_mode : 1;

//     /*! 0 - active low , 1 - active high level.
//      * if output_en is 1,this applies to interrupts,else PMU_trigger */
//     uint16_t output_type : 1;

//     /*! 0 - level trigger , 1 - edge trigger  */
//     uint16_t edge_ctrl : 1;

//     /*! To enable either INT1 or INT2 pin as input.
//      * 0 - input disabled ,1 - input enabled */
//     uint16_t input_en : 1;

//     /*! latch duration*/
//     uint16_t latch_dur : 4;
// #else

//     /*! latch duration*/
//     uint16_t latch_dur : 4;

//     /*! Latched,non-latched or temporary interrupt modes */
//     uint16_t input_en : 1;

//     /*! 1 - edge trigger, 0 - level trigger */
//     uint16_t edge_ctrl : 1;

//     /*! 0 - active low , 1 - active high level.
//      * if output_en is 1,this applies to interrupts,else PMU_trigger */
//     uint16_t output_type : 1;

//     /*! 0 - push-pull , 1 - open drain,only valid if output_en is set 1 */
//     uint16_t output_mode : 1;

//     /*! To enable either INT1 or INT2 pin as output.
//      * 0 - output disabled , 1 - output enabled */
//     uint16_t output_en : 1;
// #endif
// };



// #define BMI160_OK                                 INT8_C(0)
// #define BMI160_E_NULL_PTR                         INT8_C(-1)
// #define BMI160_E_COM_FAIL                         INT8_C(-2)
// #define BMI160_E_DEV_NOT_FOUND                    INT8_C(-3)
// #define BMI160_E_OUT_OF_RANGE                     INT8_C(-4)
// #define BMI160_E_INVALID_INPUT                    INT8_C(-5)
// #define BMI160_E_ACCEL_ODR_BW_INVALID             INT8_C(-6)
// #define BMI160_E_GYRO_ODR_BW_INVALID              INT8_C(-7)
// #define BMI160_E_LWP_PRE_FLTR_INT_INVALID         INT8_C(-8)
// #define BMI160_E_LWP_PRE_FLTR_INVALID             INT8_C(-9)
// #define BMI160_E_AUX_NOT_FOUND                    INT8_C(-10)
// #define BMI160_E_FOC_FAILURE                      INT8_C(-11)
// #define BMI160_E_READ_WRITE_LENGTH_INVALID        INT8_C(-12)
// #define BMI160_E_INVALID_CONFIG                   INT8_C(-13)

struct Setting
{
    /*! Chip Id */
    uint8_t chipId; 

    /*! Device Id */
    uint8_t id;// for i2c or spi

    /*! 0 - I2C , 1 - SPI Interface */
    Interface interface = I2C; // DEFAULT IS I2C

    // Run FOC calibration at start
    bool runFOC = false; 

    /*! Hold active interrupts status for any and sig motion
     *  0 - Any-motion enable, 1 - Sig-motion enable,
     *  -1 neither any-motion nor sig-motion selected */
    enum bmi160_any_sig_motion_active_interrupt_state any_sig_sel;

    /*! Structure to configure Accel sensor */
    struct SensorConfig accelConfig;

    /*! Structure to hold previous/old accel config parameters.
     * This is used at driver level to prevent overwriting of same
     * data, hence user does not change it in the code */
    // struct bmi160_cfg prev_accel_cfg;

    /*! Structure to configure Gyro sensor */
    struct SensorConfig gyroConfig;

    /*! Structure to hold previous/old gyro config parameters.
     * This is used at driver level to prevent overwriting of same
     * data, hence user does not change it in the code */
    // struct bmi160_cfg prev_gyro_cfg;

    /*! Structure to configure the auxiliary sensor */
    // struct bmi160_aux_cfg aux_cfg;

    /*! Structure to hold previous/old aux config parameters.
     * This is used at driver level to prevent overwriting of same
     * data, hence user does not change it in the code */
    // struct bmi160_aux_cfg prev_aux_cfg;

    /*! FIFO related configurations */
    struct bmi160_fifo_frame *fifo;

    INTPinConfig IntConfig;

  

    /*! User set read/write length */
    uint16_t read_write_len;
};


#endif