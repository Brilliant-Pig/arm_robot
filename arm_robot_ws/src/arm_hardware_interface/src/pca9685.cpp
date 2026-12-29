#include "arm_hardware_interface/pca9685.hpp"


#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>

#include <linux/i2c-dev.h>


#include <cmath>
#include <iostream>



#define I2C_BUS "/dev/i2c-2"

#define PCA9685_ADDR 0x40


#define MODE1 0x00
#define PRESCALE 0xFE
#define LED0_ON_L 0x06



PCA9685::PCA9685()
{
    fd_ = -1;
}



PCA9685::~PCA9685()
{
    if(fd_ >=0)
    {
        close(fd_);
    }
}



bool PCA9685::init()
{

    fd_=open(
        I2C_BUS,
        O_RDWR
    );


    if(fd_<0)
    {
        perror("open i2c");
        return false;
    }


    if(
        ioctl(
            fd_,
            I2C_SLAVE,
            PCA9685_ADDR
        )<0
    )
    {
        perror("ioctl");
        return false;
    }


    // reset mode

    write_reg(
        MODE1,
        0x00
    );


    usleep(10000);



    int prescale =
        (int)(25000000.0 /
        (4096*50)-1);



    // sleep before prescale

    write_reg(
        MODE1,
        0x10
    );


    write_reg(
        PRESCALE,
        prescale
    );


    // wake

    write_reg(
        MODE1,
        0x00
    );


    usleep(5000);


    // auto increment + restart

    write_reg(
        MODE1,
        0xA1
    );


    return true;

}




void PCA9685::write_reg(
    int reg,
    int value
)
{

    uint8_t data[2];

    data[0]=reg;
    data[1]=value;


    write(
        fd_,
        data,
        2
    );

}




void PCA9685::set_pwm(
    int channel,
    int pwm
)
{

    int reg =
        LED0_ON_L
        +4*channel;


    uint8_t data[5];


    data[0]=reg;

    data[1]=0;
    data[2]=0;

    data[3]=pwm&0xff;
    data[4]=(pwm>>8)&0xff;


    write(
        fd_,
        data,
        5
    );

}




int PCA9685::angle_to_pwm(
    double angle
)
{

    if(angle<0)
        angle=0;


    if(angle>180)
        angle=180;



    double us =
        820+
        angle/180.0*
        1400;



    return (int)(
        us*4096/20000
    );

}


void PCA9685::set_angle(
    int channel,
    double logical_angle
)
{

    double physical_angle;


    switch(channel)
    {
        //The bigger digital, the more front of machine
        case 0:
            physical_angle = 100 + logical_angle;
            break;


        case 1:
            physical_angle = 100 + logical_angle;
            break;


        case 2:
            physical_angle = 96 + logical_angle;
            break;


        case 3:
            physical_angle = 100 + logical_angle;
            break;


        case 4:
            physical_angle = 95 + logical_angle;
            break;


        case 5:
            physical_angle = logical_angle;
            break;


        default:
            physical_angle = 90;
            break;

    }



    if(physical_angle < 0)
        physical_angle=0;


    if(physical_angle>180)
        physical_angle=180;



    std::cout
    <<"CH"
    <<channel
    <<" logical="
    <<logical_angle
    <<" physical="
    <<physical_angle
    <<std::endl;



    set_pwm(
        channel,
        angle_to_pwm(physical_angle)
    );

}

