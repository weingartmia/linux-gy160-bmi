


#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <linux/i2c-dev.h>

#include "bmi160.h"

#define BMI160_INTERFACE_I2C  1

/*! SPI interface communication, 1 - Enable; 0- Disable */
#define BMI160_INTERFACE_SPI  0

#if (!((BMI160_INTERFACE_I2C == 1) && (BMI160_INTERFACE_SPI == 0)) && \
    (!((BMI160_INTERFACE_I2C == 0) && (BMI160_INTERFACE_SPI == 1))))
#error "Invalid value given for the macros BMI160_INTERFACE_I2C / BMI160_INTERFACE_SPI"
#endif

/*! bmi160 shuttle id */
#define BMI160_SHUTTLE_ID     0x38

/*! bmi160 Device address */
#define BMI160_DEV_ADDR       BMI160_I2C_ADDR


/*! @brief This structure containing relevant bmi160 info */
struct bmi160_dev bmi160dev;

/*! @brief variable to hold the bmi160 accel data */
struct bmi160_sensor_data bmi160_accel;

/*! @brief variable to hold the bmi160 gyro data */
struct bmi160_sensor_data bmi160_gyro;


static int8_t linux_i2c_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){
    (void)dev_addr;
    uint8_t buf[64];
    if (len + 1 > sizeof buf) return -1;
    buf[0] = reg_addr;
    memcpy(buf + 1, data, len);
    
    return write(i2c_fd, buf, len + 1) == (ssize_t)(len + 1) ? 0 : -1;


}


static int8_t linux_i2c_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len){
    (void)dev_addr;
    if (write(i2c_fd, &reg_addr, 1) != 1) return -1;
    return read(i2c_fd, data, len) == (ssize_t)len ? 0 : -1;

}

static int8_t linux_delay_ms(uin32_t ms){
    usleep(mx*1000);
}

 void init_i2c_commication(){

    bmi160dev.read     = linux_i2c_read;
    bmi160dev.write    = linux_i2c_write;
    bmi160dev.delay_ms = linux_delay_ms;
    bmi160dev.id       = BMI160_I2C_ADDR;      /* 0x68; use 0x69 if SDO is tied to 3V3 */
    bmi160dev.intf     = BMI160_I2C_INTF;

}


 void bmi_init(){
    int8_t rslt;

    rslt = bmi160_init(&bmi160dev);

    if (rslt == BMI160_OK)
    {
        printf("BMI160 initialization success !\n");
        printf("Chip ID 0x%X\n", bmi160dev.chip_id);
    }
    else
    {
        printf("BMI160 initialization failure !\n");
        exit(COINES_E_FAILURE);
    }

    /* Select the Output data rate, range of accelerometer sensor */
    bmi160dev.accel_cfg.odr = BMI160_ACCEL_ODR_200HZ;
    bmi160dev.accel_cfg.range = BMI160_ACCEL_RANGE_4G;
    bmi160dev.accel_cfg.bw = BMI160_ACCEL_BW_NORMAL_AVG4;

    /* Select the power mode of accelerometer sensor */
    bmi160dev.accel_cfg.power = BMI160_ACCEL_NORMAL_MODE;

    /* Select the Output data rate, range of Gyroscope sensor */
    bmi160dev.gyro_cfg.odr = BMI160_GYRO_ODR_200HZ;
    bmi160dev.gyro_cfg.range = BMI160_GYRO_RANGE_500_DPS;
    bmi160dev.gyro_cfg.bw = BMI160_GYRO_BW_NORMAL_MODE;

    /* Select the power mode of Gyroscope sensor */
    bmi160dev.gyro_cfg.power = BMI160_GYRO_NORMAL_MODE;

    /* Set the sensor configuration */
    rslt = bmi160_set_sens_conf(&bmi160dev);
}
void main(){
    init_i2c_commication();
    bmi_init();

    for(;;){
        bmi160_get_sensor_data((BMI160_ACCEL_SEL | BMI160_GYRO_SEL), &bmi160_accel, &bmi160_gyro, &bmi160dev);

        printf("ax:%d\tay:%d\taz:%d\n", bmi160_accel.x, bmi160_accel.y, bmi160_accel.z);
        printf("gx:%d\tgy:%d\tgz:%d\n", bmi160_gyro.x, bmi160_gyro.y, bmi160_gyro.z);
        fflush(stdout);

    }

}
