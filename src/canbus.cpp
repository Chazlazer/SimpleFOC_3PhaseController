#include "canbus.h"
#include "StateMachine.h"

extern "C" void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *hfdcan);
extern "C" void HAL_FDCAN_MspDeInit(FDCAN_HandleTypeDef *hfdcan);
extern "C" void FDCAN1_IT0_IRQHandler();
// extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);

void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef* fdcanHandle)
{

	RCC_PeriphCLKInitTypeDef periphClkInit = { };
	
	HAL_RCCEx_GetPeriphCLKConfig(&periphClkInit);
	
	// Initializes the peripherals clocks
	periphClkInit.PeriphClockSelection |= RCC_PERIPHCLK_FDCAN;
	periphClkInit.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
	if (HAL_RCCEx_PeriphCLKConfig(&periphClkInit) != HAL_OK)
	{
		Error_Handler();
	}

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(fdcanHandle->Instance==FDCAN1)
  {
    /* FDCAN1 clock enable */
    __HAL_RCC_FDCAN_CLK_ENABLE();

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**FDCAN1 GPIO Configuration
    PB8    ------> FDCAN1_RX
    PB9     ------> FDCAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF9_FDCAN1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  }
}

void HAL_FDCAN_MspDeInit(FDCAN_HandleTypeDef* fdcanHandle)
{

  if(fdcanHandle->Instance==FDCAN1)
  {
    /* Peripheral clock disable */
    __HAL_RCC_FDCAN_CLK_DISABLE();

    /**FDCAN1 GPIO Configuration
    PB8     ------> FDCAN1_RX
    PB9     ------> FDCAN1_TX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_8);

    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_9);
  }
}

CANBus::CANBus(int shutdown_pin, int terminate_transceiver_pin){
    if (shutdown_pin > 0) {
      pinMode(shutdown_pin, OUTPUT);
      digitalWrite(shutdown_pin, HIGH);
    }
    if (terminate_transceiver_pin > 0) {
      pinMode(terminate_transceiver_pin, OUTPUT);
      digitalWrite(terminate_transceiver_pin, LOW);
    }
}

HAL_StatusTypeDef CANBus::start(){
  return HAL_FDCAN_Start(&hfdcan1);
}
  
HAL_StatusTypeDef CANBus::stop(){
    return HAL_FDCAN_Stop(&hfdcan1);
}

void CANBus::init(MotorConfig* cfg)
{
    // Set motor config for CANBus
    motor_cfg = *cfg;

    // Setup FDCAN peripheral
    hfdcan1.Instance = FDCAN1;
    hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
    hfdcan1.Init.AutoRetransmission = ENABLE;
    hfdcan1.Init.TransmitPause = ENABLE;
    hfdcan1.Init.ProtocolException = DISABLE;
    hfdcan1.Init.NominalPrescaler = 10;
    hfdcan1.Init.NominalSyncJumpWidth = 1;
    hfdcan1.Init.NominalTimeSeg1 = 14;
    hfdcan1.Init.NominalTimeSeg2 = 2;
    hfdcan1.Init.DataPrescaler = 1;
    hfdcan1.Init.DataSyncJumpWidth = 4;
    hfdcan1.Init.DataTimeSeg1 = 5;
    hfdcan1.Init.DataTimeSeg2 = 4;
    hfdcan1.Init.StdFiltersNbr = 1;
    hfdcan1.Init.ExtFiltersNbr = 0;
    hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;

    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
    {
      Error_Handler();
    }
    // wake_up();
}

void CANBus::can_rx_init(){
    can_rx.filter.IdType = FDCAN_STANDARD_ID;
    can_rx.filter.FilterIndex = 0;
    can_rx.filter.FilterType = FDCAN_FILTER_RANGE;
    can_rx.filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    can_rx.filter.FilterID1 = motor_cfg.CAN_ID;
    can_rx.filter.FilterID2 = motor_cfg.CAN_ID;
    HAL_FDCAN_ConfigFilter(&hfdcan1, &can_rx.filter);
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,3,3,0,1);
}

void CANBus::can_tx_init(){
    can_tx.tx_header.Identifier = motor_cfg.CAN_MASTER;
    can_tx.tx_header.DataLength = FDCAN_DLC_BYTES_6;
    can_tx.tx_header.IdType = FDCAN_STANDARD_ID;
    can_tx.tx_header.TxFrameType = FDCAN_DATA_FRAME;
    can_tx.tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    can_tx.tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    can_tx.tx_header.FDFormat = FDCAN_CLASSIC_CAN;
    can_tx.tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    can_tx.tx_header.MessageMarker = 0;
}

/// CAN Reply Packet Structure ///
/// 16 bit position, between -4*pi and 4*pi
/// 12 bit velocity, between -30 and + 30 rad/s
/// 12 bit current, between -40 and 40;
/// CAN Packet is 5 8-bit words
/// Formatted as follows.  For each quantity, bit 0 is LSB
/// 0: [position[15-8]]
/// 1: [position[7-0]]
/// 2: [velocity[11-4]]
/// 3: [velocity[3-0], current[11-8]]
/// 4: [current[7-0]]
void CANBus::pack_reply(CANTxMessage *msg, uint8_t id, float p, float v, float t){
    float T_MAX = motor_cfg.I_MAX*motor_cfg.KT*motor_cfg.GR;
    int p_int = float_to_uint(p, motor_cfg.P_MIN, motor_cfg.P_MAX, 16);
    int v_int = float_to_uint(v, motor_cfg.V_MIN, motor_cfg.V_MAX, 12);
    int t_int = float_to_uint(t, -T_MAX, T_MAX, 12);
    msg->data[0] = id;
    msg->data[1] = p_int>>8;
    msg->data[2] = p_int&0xFF;
    msg->data[3] = v_int>>4;
    msg->data[4] = ((v_int&0xF)<<4) + (t_int>>8);
    msg->data[5] = t_int&0xFF;
    }

/// CAN Command Packet Structure ///
/// 16 bit position command, between -4*pi and 4*pi
/// 12 bit velocity command, between -30 and + 30 rad/s
/// 12 bit kp, between 0 and 500 N-m/rad
/// 12 bit kd, between 0 and 100 N-m*s/rad
/// 12 bit feed forward torque, between -18 and 18 N-m
/// CAN Packet is 8 8-bit words
/// Formatted as follows.  For each quantity, bit 0 is LSB
/// 0: [position[15-8]]
/// 1: [position[7-0]]
/// 2: [velocity[11-4]]
/// 3: [velocity[3-0], kp[11-8]]
/// 4: [kp[7-0]]
/// 5: [kd[11-4]]
/// 6: [kd[3-0], torque[11-8]]
/// 7: [torque[7-0]]
void CANBus::unpack_cmd(CANRxMessage msg){// ControllerStruct * controller){
        int p_int = (msg.data[0]<<8)|msg.data[1];
        int v_int = (msg.data[2]<<4)|(msg.data[3]>>4);
        int kp_int = ((msg.data[3]&0xF)<<8)|msg.data[4];
        int kd_int = (msg.data[5]<<4)|(msg.data[6]>>4);
        int t_int = ((msg.data[6]&0xF)<<8)|msg.data[7];

        float T_MAX = motor_cfg.I_MAX*motor_cfg.KT*motor_cfg.GR;
        commands.position = uint_to_float(p_int, motor_cfg.P_MIN, motor_cfg.P_MAX, 16);
        commands.velocity = uint_to_float(v_int, motor_cfg.V_MIN, motor_cfg.V_MAX, 12);
        commands.Kp = uint_to_float(kp_int, motor_cfg.KP_MIN, motor_cfg.KP_MAX, 12);
        commands.Kd = uint_to_float(kd_int, motor_cfg.KD_MIN, motor_cfg.KD_MAX, 12);
        commands.tff = uint_to_float(t_int, -T_MAX, T_MAX, 12);

  //  Serial.print("\rReceived   ");
  //  Serial.print(commands.position);
  //  Serial.print("  ");
  //  Serial.print(commands.velocity);
  //  Serial.print("  ");
  //  Serial.print(commands.Kp);
  //  Serial.print("  ");
  //  Serial.print(commands.Kd);
  //  Serial.print("  ");
  //  Serial.print(commands.tff);
}

void CANBus::enable_termination() {
    // Set the termination pin LOW to enable termination
    digitalWrite(terminate_transceiver_pin, HIGH);
}

void CANBus::disable_termination() {
    // Set the termination pin HIGH to disable termination
    digitalWrite(terminate_transceiver_pin, LOW);
}

void CANBus::wake_up() {
  enable_termination();
  delay(10); // Short delay to ensure the transceiver wakes up
  disable_termination();
  delay(10); // Short delay to allow the transceiver to stabilize
}