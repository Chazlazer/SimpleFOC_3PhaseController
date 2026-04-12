#ifndef CANBUS_H
#define CANBUS_H

#include "Arduino.h"
#include "stm32g4xx_hal.h"
#include "user_configs.h"
#include "math_ops.h"

typedef struct {
    uint8_t id;
    uint8_t data[8];
    FDCAN_RxHeaderTypeDef rx_header;
    FDCAN_FilterTypeDef filter;
} CANRxMessage;

typedef struct {
    uint8_t id;
    uint8_t data[8];
    FDCAN_TxHeaderTypeDef tx_header;
} CANTxMessage;

struct MotorCommands
{
    float position;
    float velocity;
    float Kp;
    float Kd;
    float tff;
};

class CANBus
{
public:
    CANBus(int _shutdown_pin, int _terminate_transceiver_pin);
    FDCAN_HandleTypeDef hfdcan1;
    CANTxMessage can_tx;
    CANRxMessage can_rx;
    MotorCommands commands;
    float timeout = 0;
    void init(MotorConfig* cfg);
    HAL_StatusTypeDef start();
    HAL_StatusTypeDef stop();
    void can_rx_init();
    void can_tx_init();
    void pack_reply(CANTxMessage *msg, uint8_t id, float p, float v, float t);
    void unpack_cmd(CANRxMessage msg);
    void enable_termination();
    void disable_termination();
    void wake_up();
    
private:
    MotorConfig motor_cfg;
    int shutdown_pin;
    int terminate_transceiver_pin;
};

#endif // CANBUS_H