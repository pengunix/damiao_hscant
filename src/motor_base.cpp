#include "motor_base.hpp"

namespace motor {

Limit_param limit_param[Num_Of_Motor] = {
    {12.5, 30, 10, 500, 5},                                       // DM4310
    {12.5, 50, 10, 500, 5},                                       // DM4310_48V
    {12.5, 10, 28, 500, 5},                                       // DM4340
    {12.5, 10, 28, 500, 5},                                       // DM4340_48V
    {12.5, 45, 12, 500, 5},                                       // DM6006
    {12.5, 45, 20, 500, 5},                                       // DM8006
    {12.5, 45, 54, 500, 5},                                       // DM8009
    {12.5, 25, 200, 500, 5},                                      // DM10010L
    {12.5, 20, 200, 500, 5},                                      // DM10010
    {12.5, 280, 1, 500, 5},                                       // DMH3510
    {12.5, 45, 10, 500, 5},                                       // DMH6215
    {12.5, 45, 10, 500, 5},                                       // DMG6220
    {4 * M_PI, 33, 14, 500, 5},                                   // RS00
    {4 * M_PI, 44, 17, 500, 5},                                   // RS01
    {4 * M_PI, 44, 17, 500, 5},                                   // RS02
    {4 * M_PI, 20, 60, 5000, 100},                                // RS03
    {4 * M_PI, 15, 120, 5000, 100},                               // RS04
    {4 * M_PI, 50, 5.5, 500, 5},                                  // RS05
    {4 * M_PI, 50, 36, 5000, 100},                                // RS06
    {32508.539391f, 253.965213f, 162.128385f, 410.725243f, 102.681311f},  // IM6014 (Unitree RS485)
};

Motor::Motor(MotorType motor_type, Motor_id Slave_id, Motor_id Master_id)
    : Master_id(Master_id), Slave_id(Slave_id), motor_type_(motor_type) {
  this->limit_param_ = motor::limit_param[motor_type];

  LOGI("Motor created: Slave ID %u, Master ID %u, Type %d", Slave_id, Master_id,
       motor_type);
  LOGI("limit_param: Q_MAX %.2f, TAU_MAX %.2f, KP_MAX %.2f, KD_MAX %.2f",
       this->limit_param_.Q_MAX, this->limit_param_.TAU_MAX,
       this->limit_param_.KP_MAX, this->limit_param_.KD_MAX);
}

}  // namespace motor
