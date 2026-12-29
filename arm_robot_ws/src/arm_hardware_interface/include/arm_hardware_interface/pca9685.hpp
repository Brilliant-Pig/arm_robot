#ifndef PCA9685_HPP
#define PCA9685_HPP


#include <string>


class PCA9685
{

public:

    PCA9685();

    ~PCA9685();


    bool init();


    void set_pwm(
        int channel,
        int pwm
    );


    void set_angle(
        int channel,
        double angle
    );


private:

    int fd_;

    int angle_to_pwm(
        double angle
    );


    void write_reg(
        int reg,
        int value
    );


};


#endif
