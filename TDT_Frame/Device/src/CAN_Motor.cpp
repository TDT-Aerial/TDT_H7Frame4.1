#include "CAN_Motor.h"
#include "PID_Controller.h"
#include "frame_can.h"
CAN_Motor **CAN_Motor::motorList = NULL;
uint8_t CAN_Motor::CANMotorNum = 0;

/// @brief constructor function of a motor
/// @param port_ can port used
/// @param can_id_ can id of the motor
CAN_Motor::CAN_Motor(CAN_Port port_, uint32_t can_id_)
{

    port = port_;
    can_id = can_id_;
    if (CANMotorNum == 0)
    {
        motorList = (CAN_Motor **)malloc(sizeof(CAN_Motor *));
    }
    else
    {
        motorList = (CAN_Motor **)realloc(motorList, sizeof(CAN_Motor *) * (CANMotorNum + 1));
    }
    motorList[CANMotorNum] = this;
    CANMotorNum++;
}

/// @brief handle the can message recieved
/// @param data the buffer of the message
void Motor_CanMsg::calc(uint8_t *data)
{
    canInfo.raw_encoder = (int16_t)((data[0] << 8) | (data[1]));
    canInfo.raw_speed = (int16_t)((data[2] << 8) | data[3]);
    canInfo.trueCurrent = (int16_t)((data[4] << 8) | (data[5]));
    canInfo.temperature = (int16_t)(data[6]);
}

/// @brief set target angle for the motor
/// @param ang target angle
void CAN_Motor::setPosition(float ang)
{
    this->angleController->Calc(ang);
    this->setSpeed(this->angleController->result);
}

/// @brief set target speed for the motor
/// @param speed target speed
void CAN_Motor::setSpeed(float speed)
{
    this->speedController->Calc(speed);
    this->setCurrent(this->speedController->result);
}


/// @brief update all the motors due to the list
void CAN_Motor::motorUpdate()
{
    for (uint8_t i = 0; i < CANMotorNum; i++)
    {
        // online check
        if (sysTimer_getTimeUs() - motorList[i]->motorCanRx->recvTime < MOTOR_OFFLINE_THRESHOLD)
        {
            motorList[i]->onlineFlag = 1;
        }
        else
        {
            motorList[i]->onlineFlag = 0;
        }
        if (H7_ctrBoard.deforceFlag)
        {
            motorList[i]->deforceExcute();
        }
        motorList[i]->update(); // excute the cmd
    }
}



/// @brief information for the DJI motors
const uint16_t DJI_Motor::DJI_MotorCurrentLimit[3] = {10000, 16384, 30000};
const uint16_t DJI_Motor::DJI_MotorSpeedLimit[3] = {9500, 9158, 320};
const uint16_t DJI_Motor::DJI_MotorTempLimit[3] = {0, 125, 125};
const uint32_t DJI_Motor::DJI_CtrlMsgID[3] = {0x200, 0x1ff, 0x2ff};

uint8_t DJI_Motor::DJI_Motor_Count = 0;
uint8_t DJI_Motor::currentData[2][3][8];



/// @brief handle can messages for DJI motors
/// @param data the buffer
void DJI_MotorCanMsg::calc(uint8_t *data)
{
    canInfo.raw_encoder = (int16_t)((data[0] << 8) | (data[1]));
    canInfo.raw_speed = (int16_t)((data[2] << 8) | data[3]);
    canInfo.trueCurrent = (int16_t)((data[4] << 8) | (data[5]));
    canInfo.temperature = (int16_t)(data[6]);
    canInfo.angle_f = (float)canInfo.raw_encoder * 360 / 8191;

    // over round check
    if (this->canInfo.raw_encoder - this->canInfo.last_encoder > 4000)
    {
        this->canInfo.motor_round--;
    }
    if (this->canInfo.raw_encoder - this->canInfo.last_encoder < -4000)
    {
        this->canInfo.motor_round++;
    }
    this->canInfo.total_encoder = this->canInfo.motor_round * 8191 + this->canInfo.raw_encoder;
    this->canInfo.total_angle_f = (float)this->canInfo.total_encoder * 360 / 8191;
    this->canInfo.last_encoder = this->canInfo.raw_encoder;
}

/// @brief update for DJI motors
void DJI_Motor::update()
{
    //insert the current into the buffer
    int16_t tmp_current = (int16_t)this->current;
    if (this->can_id < 0x205)
    {
        DJI_Motor::currentData[port][0][(can_id - 0x201)*2] = (uint8_t)(tmp_current >> 8);
        DJI_Motor::currentData[port][0][(can_id - 0x201)*2+1] = (uint8_t)(tmp_current & 0xFF);
    }
    else if (this->can_id < 0x209)
    {
        DJI_Motor::currentData[port][1][(can_id - 0x205)*2] = (uint8_t)(tmp_current >> 8);
        DJI_Motor::currentData[port][1][(can_id - 0x205)*2+1] = (uint8_t)(tmp_current & 0xFF);
    }
    else if (this->can_id < 0x20C)
    {
        DJI_Motor::currentData[port][2][(can_id - 0x209)*2] = (uint8_t)(tmp_current >> 8);
        DJI_Motor::currentData[port][2][(can_id - 0x201)*2+1] = (uint8_t)(tmp_current & 0xFF);
    }
    if (this->DJI_Motor_ID == DJI_Motor::DJI_Motor_Count)   //if this is the last motor, then send all of the messages
    {
        for (uint8_t can_index = 0; can_index < 2; can_index++)
        {
            for (uint8_t id_index = 0; id_index < 3; id_index++)
            {
                canTx(DJI_Motor::currentData[can_index][id_index],
                      can_index == 0 ? &hfdcan1 : &hfdcan2,
                      DJI_Motor::DJI_CtrlMsgID[id_index]);
            }
        }
    }
}