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


struct Setting
{
    /*! Chip Id */
    uint8_t chipId;

    /*! Device Id */
    uint8_t id;

    /*! 0 - I2C , 1 - SPI Interface */
    Interface interface = I2C;

    // Run FOC calibration at start
    bool runFOC = false; 

    /*! Hold active interrupts status for any and sig motion
     *  0 - Any-motion enable, 1 - Sig-motion enable,
     *  -1 neither any-motion nor sig-motion selected */
    enum bmi160_any_sig_motion_active_interrupt_state any_sig_sel;

    /*! Structure to configure Accel sensor */
    struct bmi160_cfg accel_cfg;

    /*! Structure to hold previous/old accel config parameters.
     * This is used at driver level to prevent overwriting of same
     * data, hence user does not change it in the code */
    // struct bmi160_cfg prev_accel_cfg;

    /*! Structure to configure Gyro sensor */
    struct bmi160_cfg gyro_cfg;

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

  

    /*! User set read/write length */
    uint16_t read_write_len;
};


struct SensorData{
    std::array<int16_t,3> gyro;
    std::array<int16_t,3> accel;
    uint32_t sensorTime;


};
struct DataReady {};                                         // nothing to configure
struct AnyMotion  { uint8_t threshold; uint8_t duration; };
struct NoMotion   { uint8_t threshold; uint8_t duration; };

using Interrupt = std::variant<DataReady, AnyMotion, NoMotion>;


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


struct INTPinConfig{

    Polarity polarity = Polarity::ActiveHigh;
    Drive drive =  Drive::PushPull;
    Trigger trigger = Trigger::Edge;
    Latch latch = Latch::None;


};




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



#endif