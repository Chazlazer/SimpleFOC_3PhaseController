#include <Arduino.h>

#include "clocks.h"

#include "hw_config.h"
#include "EEPROM.h"
#include "StateMachine.h"
#include "user_configs.h"

#include "SimpleFOC.h"
#include "SimpleFOCDrivers.h"
#include "drivers/stspin32g4/STSPIN32G4.h"
#include "utilities/stm32math/STM32G4CORDICTrigFunctions.h"
#include "SimpleCAN.h"

#define VERSION_NUM 1.0f

// Motor Instance
BLDCMotor motor = BLDCMotor(14,1.4);
// BLDCMotor motor = BLDCMotor(11, 0.4, 380);

// // // Driver
STSPIN32G4 driver = STSPIN32G4();
#define DC_POWER_SUPPLY_VOLTAGE 12.0

// // Current Sensor
LowsideCurrentSense currentSense = LowsideCurrentSense(0.003f, -64.0f/7.0f, OP1_OUT, _NC, OP2_OUT);

// // Encoder
SPIClass spi3 = SPIClass(SPI_MOSI, SPI_MISO,SPI_SCK);
MagneticSensorSPI sensor = MagneticSensorSPI(MA730_SPI,SPI_CS);

float target_voltage = 2;
// instantiate the commander
Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&target_voltage, cmd); }

// // TwoWire i2c2 = TwoWire(I2C_SDA, I2C_SCL);
// // MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);

// // User Interface State Machine
StateMachine state_machine(SystemState::MENU_MODE);
MotorConfig cfg;

// CANBUS
// pass in optional shutdown and terminator pins that disable transceiver and add 120ohm resistor respectively
SimpleCan can1(CAN_VIO,CAN_TERM);
static void init_CAN();
static void handleCanMessage(FDCAN_RxHeaderTypeDef rxHeader, uint8_t *rxData);
void pack_and_send_reply(uint8_t id, float p, float v, float t, float vb);
float uint_to_float(int x_int, float x_min, float x_max, int bits);
int float_to_uint(float x, float x_min, float x_max, int bits);
SimpleCan::RxHandler can1RxHandler(8, handleCanMessage);
float commands[5];
FDCAN_TxHeaderTypeDef TxHeader;
uint8_t TxData[8];
volatile bool can_special_msg1 = false;
volatile bool can_special_msg2 = false;
volatile bool can_new_msg = false;
uint8_t last_can_data[8];
unsigned int p_int = 0.0l;

bool align_motor_flag = false;

bool store_inital_value = true;
bool led_state = false;
unsigned long lastPrintTime = 0;
unsigned long lastPrintTime2 = 0;

LowPassFilter lpf_vel = LowPassFilter(0.01);

// Commands
float target_position = 0;
float target_velocity = 0;
float Kp = 5.0f;
float Kd = 0.001f;
float tff = 0.0f;

float VREF = 3.3;
float scale = 11.0;

void setup_simplefoc();
void encoder_mode();
void calibration_mode();
void setup_mode();
void motor_mode();
void read_serial();
bool isConfigEmpty(const MotorConfig &c);
void setDefaultMotorConfig(MotorConfig &c);
float read_vbus();
void set_dead_time_minimum(bool value);

void setup() {
    delay(7000);
    pinMode(LED_BUILTIN, OUTPUT);
    pinMode(CAN_VIO,OUTPUT);
    pinMode(CAN_TERM,OUTPUT);
    // pinMode(M_SEL,OUTPUT);
    // pinMode(CAN_STBY,OUTPUT);
    pinMode(V_SENSE, INPUT_ANALOG);
    // digitalWrite(M_SEL,LOW);
    // digitalWrite(CAN_STBY,LOW);
    digitalWrite(CAN_VIO,HIGH);
    digitalWrite(CAN_TERM,LOW);
    
    // Initalize CORDIC
    SimpleFOC_CORDIC_Config();
    
    // Init Serial USB
    Serial.begin(115200);
    SimpleFOCDebug::enable(&Serial);

    // Read Config Data from Flash
    cfg = EEPROM.get(EEPROM_ADDR_DIRECTION, cfg);  // Reads entire struct

    // Check validity and apply defaults if necessary
    if(isConfigEmpty(cfg)) {
      Serial.println("Flash empty or invalid, loading defaults...");
      setDefaultMotorConfig(cfg);
      EEPROM.put(EEPROM_ADDR_DIRECTION, cfg);
    } else {
      Serial.println();
      Serial.println("Loaded motor config from flash");
    }

    // Initalize State Machine Config with Flash Config
    state_machine.setMotorConfig(&cfg);

    // Setup SimpleFOC
    setup_simplefoc();

    // Load in motor Direction to Skip Calibration
    if(cfg.sensor_direction != 4){
      motor.sensor_direction = cfg.sensor_direction;
      Serial.print("Loaded motor direction: ");

      if (motor.sensor_direction == Direction::CW) {
        // motor.init();
        motor.initFOC();
        Serial.println("CW");
      }
      else if (motor.sensor_direction ==Direction::CCW){
        // motor.init();
        motor.initFOC();
        Serial.println("CCW");
      }
      else if (motor.sensor_direction == Direction::UNKNOWN){
        Serial.println("UNKNOWN");
        Serial.println("Motor Not Calibrated");
        Serial.println("Run Calibration Before Use");
      }
      else{
        Serial.println(motor.sensor_direction);
      }
      store_inital_value = false;
    }
    
    init_CAN();
    Serial.print("Version: ");
    Serial.println(VERSION_NUM);
    state_machine.print_menu();
    motor.disable();
}

void loop() {
    if (Serial.available()) {
        read_serial();
    }

    if (can_special_msg1 && (state_machine.getState() != SystemState::MOTOR_MODE)) {
        can_special_msg1 = false;
        state_machine.setState(SystemState::MOTOR_MODE);  
        // Serial.println("Special message 1 received!");
        // e.g. stop motor
    }

    if (can_special_msg2 && (state_machine.getState() != SystemState::MENU_MODE)) {
        can_special_msg2 = false;
        state_machine.setState(SystemState::MENU_MODE);  
        // Serial.println("Special message 2 received!");
        // e.g. recalibrate or change mode
    }
    if (can_new_msg) {
        noInterrupts();
        uint8_t data_copy[8];
        memcpy(data_copy, last_can_data, 8);
        can_new_msg = false;
        interrupts();

        // Now unpack safely outside ISR
        int p_int  = (data_copy[0] << 8) | data_copy[1];
        int v_int  = (data_copy[2] << 4) | (data_copy[3] >> 4);
        int kp_int = ((data_copy[3] & 0xF) << 8) | data_copy[4];
        int kd_int = (data_copy[5] << 4) | (data_copy[6] >> 4);
        int t_int  = ((data_copy[6] & 0xF) << 8) | data_copy[7];

        target_position = uint_to_float(p_int,  -cfg.P_MAX,  cfg.P_MAX, 16);
        target_velocity = uint_to_float(v_int,  -cfg.V_MAX,  cfg.V_MAX, 12);
        // Kp = uint_to_float(kp_int, -cfg.KP_MAX, cfg.KP_MAX, 12);
        // Kd = uint_to_float(kd_int, -cfg.KD_MAX, cfg.KD_MAX, 12);
        // tff = uint_to_float(t_int,  -cfg.I_MAX*cfg.KT*cfg.GR, cfg.I_MAX*cfg.KT*cfg.GR, 12);

        float current_position = max(min(motor.shaftAngle()/cfg.GR,cfg.P_MAX),-cfg.P_MAX);
        float current_velocity = max(min(motor.shaftVelocity()/cfg.GR, cfg.V_MAX), -cfg.V_MAX);
        pack_and_send_reply(cfg.CAN_ID, current_position, current_velocity,
                            motor.current.q*cfg.KT, read_vbus());
    }

    if(state_machine.currentState != SystemState::MOTOR_MODE){
      sensor.update();
    }

    // --- State-specific behavior ---
    switch (state_machine.currentState) {
      case SystemState::MENU_MODE:
        if (led_state) {
          digitalWrite(LED_BUILTIN,LOW);
          motor.disable();
          led_state = false;
        }
        break;

      case SystemState::MOTOR_MODE:
        if(motor.sensor_direction == Direction::UNKNOWN){
          Serial.println();
          Serial.println("Motor Not Calibrated");
          Serial.println("Run Calibration First");
          Serial.println();
          break;
        }
        if (!led_state) {
          digitalWrite(LED_BUILTIN,HIGH);
          motor.enable();
          led_state = true;
        }

        motor_mode();
        break;
      
      case SystemState::SETUP_MODE: {
        setup_mode();
        state_machine.setState(SystemState::MENU_MODE);
        break;
      }
      case SystemState::CALIBRATION_MODE:
        driver.clearFaults();
        calibration_mode();
        state_machine.setState(SystemState::MENU_MODE);
        state_machine.print_menu();
        break;
      case SystemState::ENCODER_MODE:
        encoder_mode();
        break;
      default:
        led_state = false;
        break;
    }
    
}

void set_dead_time_minimum(bool value){
  STSPIN32G4Logic logic = driver.getLogicRegister();
  Serial.print("Current DTMIN: ");
  Serial.println((int)logic.dtmin, HEX);  
  logic.dtmin = value;
  Serial.print("Setting DTMIN: ");
  Serial.println((int)logic.dtmin, HEX);
  driver.unlock();
  driver.setLogicRegister(logic);
  driver.lock();
  logic = driver.getLogicRegister();
  Serial.print("Current DTMIN: ");
  Serial.println((int)logic.dtmin, HEX);
}

void set_deglitch_time_vds(int value){
  STSPIN32G4Logic logic = driver.getLogicRegister();
  Serial.print("Current deglitch: ");
  Serial.println((int)logic.vds_p_deg, HEX);  
  logic.vds_p_deg = value;
  Serial.print("Setting deglitch: ");
  Serial.println((int)logic.vds_p_deg, HEX);
  driver.unlock();
  driver.setLogicRegister(logic);
  driver.lock();
  logic = driver.getLogicRegister();
  Serial.print("Current deglitch: ");
  Serial.println((int)logic.vds_p_deg, HEX);
}

void setup_simplefoc(){

    // motor.phase_inductance = 0.41*1e-3;
    // Init Sensor    
    sensor.init(&spi3);
    
    // i2c2.setClock(400000);
    // sensor.init(&i2c2);

    motor.linkSensor(&sensor);

    // driver config
    // power supply voltage [V]
    driver.voltage_power_supply = DC_POWER_SUPPLY_VOLTAGE;
    driver.pwm_frequency = 20000;
    driver.dead_zone = 0.005f;
    if(!driver.init()){
      Serial.println("Driver init failed!");
      return;
    }

    // link the motor and the driver
    motor.linkDriver(&driver);

    // // link current sense and the driver
    // currentSense.linkDriver(&driver);
    
    // // aligning voltage [V]
    // motor.voltage_sensor_align = cfg.I_CAL*motor.phase_resistance;
    // currentSense.skip_align = true;
    
    
    // // init current sense
    // if (currentSense.init())  Serial.println("Current sense init success!");
    // else{
    //   Serial.println("Current sense init failed!");
    //   return;
    // }    
    
    // // currentSense.skip_align = true;
    // motor.linkCurrentSense(&currentSense);

    Serial.print(" VBus: ");
    Serial.println(read_vbus());
    
    // set motion control loop to be used
    // motor.torque_controller = TorqueControlType::foc_current;
    motor.torque_controller = TorqueControlType::voltage;
    motor.controller = MotionControlType::torque;

    // motor.PID_velocity.P = 0.12;
    // motor.PID_velocity.I = 13;
    // motor.P_angle.P = 20;

    // motor.PID_current_q.P = cfg.I_BW*motor.phase_inductance;
    // motor.PID_current_q.I = cfg.I_BW*motor.phase_resistance;

    // motor.PID_current_d.P = cfg.I_BW*motor.phase_inductance;
    // motor.PID_current_d.I = cfg.I_BW*motor.phase_resistance;
    
    motor.current_limit = cfg.I_MAX;
    motor.voltage_limit = motor.current_limit*motor.phase_resistance;
    
    // index search velocity [rad/s]
    motor.velocity_index_search = 3.0f;

    // velocity low pass filtering time constant
    motor.LPF_velocity.Tf = 0.01;

    // comment out if not needed
    motor.useMonitoring(Serial);

    // init motor hardware
    if(!motor.init()){
      Serial.println("Motor init failed!");
      return;
    }

}

void read_serial(){
    char key = Serial.read();
    switch (key) {
      case MENU_CMD:
          state_machine.setState(SystemState::MENU_MODE);    
          state_machine.print_menu();
          break;
      case MOTOR_CMD:
          state_machine.setState(SystemState::MOTOR_MODE);
          break;
      case SETUP_CMD:
          state_machine.setState(SystemState::SETUP_MODE);
          state_machine.print_setup();
          break;
      case CAL_CMD:
          state_machine.setState(SystemState::CALIBRATION_MODE);
          break;
      case ENCODER_CMD:
          state_machine.setState(SystemState::ENCODER_MODE);
          break;
      case ZERO_CMD:
          motor.sensor_offset = sensor.getMechanicalAngle();
          Serial.print("\n\r  Saved new Mechanical Angle zero position:");
          Serial.print(motor.sensor_offset);
          Serial.println();
          cfg.MZERO = motor.sensor_offset;
          state_machine.print_menu();
          break;
      default: 
          break;
    }
}

void encoder_mode(){
    unsigned long now = millis();
    if (now - lastPrintTime >= 20) {
        lastPrintTime += 20;
        Serial.print("Output Angle: ");
        Serial.print(motor.shaftAngle()/cfg.GR);
        Serial.print(" Mechanical Angle: ");
        Serial.print(motor.sensor_direction*sensor.getMechanicalAngle());
        Serial.print(" Electrical Angle: ");
        Serial.print(motor.electricalAngle());
        Serial.print(" Sensor Angle: ");
        Serial.print(sensor.getAngle());
        Serial.print(" Velocity: ");
        Serial.print(motor.shaftVelocity());
        Serial.print(" VBus: ");
        Serial.println(read_vbus());
    }
}

void calibration_mode()
{
  // Indicate Motor Is On
  digitalWrite(LED_BUILTIN, HIGH);

  motor.current_limit = cfg.I_MAX;
  motor.voltage_limit = motor.current_limit*motor.phase_resistance;

  // aligning voltage [V]
  motor.voltage_sensor_align = cfg.I_CAL*motor.phase_resistance;
  // currentSense.driverAlign(motor.voltage_sensor_align);
  // currentSense.skip_align = false;

  // Reset Values Before Init
  motor.sensor_direction = Direction::UNKNOWN;
  motor.zero_electric_angle = NOT_SET;
  motor.motor_status = FOCMotorStatus::motor_uncalibrated;
  motor.init();
  motor.initFOC();

  // Save new direction to EEPROM
  Serial.print("Motor Direction is: ");
  Serial.println(motor.sensor_direction);
  cfg.sensor_direction = motor.sensor_direction;
  EEPROM.put(EEPROM_ADDR_DIRECTION, cfg);
  Serial.print("Motor direction determined — saved ");
  Serial.print(cfg.sensor_direction);
  Serial.println(" to EEPROM");
  Serial.println();

  motor.disable();

  // Indicate Motor Is Off
  digitalWrite(LED_BUILTIN, LOW);
}

void setup_mode(){
    MotorConfig inital_motor_cfg = cfg;
    state_machine.m_in_setup = true;
    String input = "";
    Serial.println("Entering SETUP MODE. Type something and press Enter:");
    Serial.println("(Press ESC to exit)");

    while (state_machine.m_in_setup) {
      if (Serial.available()) {
        if(Serial.peek() == MENU_CMD){
          state_machine.m_in_setup = false;
        }
        else{
        char c = Serial.read();

        // Handle newline (Enter key)
        if (c == '\n' || c == '\r') {
          if (input.length() > 0) {
            state_machine.processCommand(input);                
            input = "";  // reset for next line
            EEPROM.put(EEPROM_ADDR_DIRECTION, cfg);
            state_machine.print_setup();
          }
        } else {
          input += c; // append character
        }
      }
    }
  }
}

void motor_mode(){
  unsigned long now = millis();
  if(cfg.MOTOR_MODE == MotionControlType::velocity){
  }
  else if(cfg.MOTOR_MODE == MotionControlType::angle){

  float target = max(min( Kp * (target_position - sensor.getAngle()) + Kd *(motor.velocity_limit - sensor.getVelocity()),motor.voltage_limit),-motor.voltage_limit);
  motor.target = target*motor.sensor_direction;
  // motor.target = target_position;
  motor.loopFOC();
  motor.move();
  if (now - lastPrintTime2 >= 100) {
      lastPrintTime2 += 20;
      Serial.print("Pos ");
      Serial.print(target_position);
      Serial.print(" Vel: ");
      Serial.print(target_velocity);
      Serial.print(" Kp: ");
      Serial.print(Kp);
      Serial.print(" Kd: ");
      Serial.println(Kd);
      // Serial.print(" PosErr: ");
      // Serial.print(pos_error);
      // Serial.print(" VelErr: ");
      // Serial.println(vel_error);
  }
  }
}

void setDefaultMotorConfig(MotorConfig &c) {
  c.GR = 1.0f;
  c.KT = 0.08f;
  c.I_BW = 1000.0f;
  c.I_MAX = 2.0f;
  c.P_MAX = 12.5f;
  c.V_MAX = 30.0f;
  c.KP_MAX = 30.0f;
  c.KD_MAX = 0.5f;
  c.I_FW_MAX = 5.0f;
  c.I_MAX_CONT = 5.0f;
  c.I_CAL = 1.0f;
  c.R_PHASE = 0.5f;
  c.TEMP_MAX = 80.0f;
  c.PPAIRS = 7;
  c.THETA_MIN = -12.5;
  c.THETA_MAX = 12.5;
  c.CAN_ID = 0;
  c.CAN_MASTER = 0;
  c.CAN_TIMEOUT = 100;
  c.MZERO = 0;
  c.CAN_RES = false;
  c.MOTOR_MODE = MotionControlType::angle;
  c.sensor_direction = Direction::UNKNOWN;
}

bool isConfigEmpty(const MotorConfig &c) {
  // Check for invalid or erased flash (all 0xFF or all 0.0)
  return (
    isnan(c.GR) || c.GR == 0.0f ||
    c.KT == 0.0f ||
    c.PPAIRS <= 0 ||
    c.sensor_direction > 4
  );
}

float read_vbus(){
    float measuredVoltage = _readADCVoltageLowSide(V_SENSE,currentSense.params);
    // Scale the voltage to get the original source voltage
    float sourceVoltage = measuredVoltage * scale;
    return sourceVoltage;
}

// void zero_commands(){
  // target_position = 0.0;
  // target_velocity = 0.0;
  // Kp = 0.0;
  // Kd = 0.0;
// }

static void init_CAN()
{
	Serial.println(can1.init(CanSpeed::Mbit1) == HAL_OK
					   ? "CAN: initialized."
					   : "CAN: error when initializing.");

	FDCAN_FilterTypeDef sFilterConfig;

	// Configure Rx filter
	sFilterConfig.IdType = FDCAN_STANDARD_ID;
	sFilterConfig.FilterIndex = 0;
	sFilterConfig.FilterType = FDCAN_FILTER_MASK;
	sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	sFilterConfig.FilterID1 = cfg.CAN_ID;
	sFilterConfig.FilterID2 = 0x7FF;

	can1.configFilter(&sFilterConfig);
	can1.configGlobalFilter(FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
	can1.activateNotification(&can1RxHandler);

	Serial.println(can1.start() == HAL_OK
					   ? "CAN: started."
					   : "CAN: error when starting.");
}

static void handleCanMessage(FDCAN_RxHeaderTypeDef rxHeader, uint8_t *rxData)
{
    // Copy message quickly
    for (int i = 0; i < 8; i++) {
        last_can_data[i] = rxData[i];
    }
    can_new_msg = true;

    // // Convert to 64-bit word for fast compare
    // uint64_t msg64;
    // memcpy(&msg64, rxData, 8);

    // // Compare both patterns
    // if (msg64 == 0xFCFFFFFFFFFFFFFFULL) {
    //     can_special_msg1 = true;
    // }
    // else if (msg64 == 0xFDFFFFFFFFFFFFFFULL) {
    //     can_special_msg2 = true;
    // }
    // else {
    //     can_new_msg = true;
    // }
}

float uint_to_float(int x_int, float x_min, float x_max, int bits){
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

int float_to_uint(float x, float x_min, float x_max, int bits){
   // Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}

void pack_and_send_reply(uint8_t id, float p, float v, float t, float vb){
  TxHeader.Identifier = cfg.CAN_MASTER;
  TxHeader.IdType = FDCAN_STANDARD_ID;
  TxHeader.TxFrameType = FDCAN_DATA_FRAME;
  TxHeader.DataLength = FDCAN_DLC_BYTES_7;
  TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
  TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
  TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  TxHeader.MessageMarker = 0;

  unsigned int p_int = float_to_uint(p, -cfg.P_MAX, cfg.P_MAX, 16);
  unsigned int v_int = float_to_uint(v, -cfg.V_MAX, cfg.V_MAX, 12);
  unsigned int t_int = float_to_uint(t, -cfg.I_MAX*cfg.KT*cfg.GR,
                                         cfg.I_MAX*cfg.KT*cfg.GR, 12);
  unsigned int vb_int = float_to_uint(vb, 0.0, driver.voltage_limit,8);

  TxData[0] = id;
  TxData[1] = p_int>>8;
  TxData[2] = p_int&0xFF;
  TxData[3] = v_int>>4;
  TxData[4] = ((v_int&0xF)<<4) + (t_int>>8);
  TxData[5] = t_int&0xFF;
  TxData[6] = vb_int;
  can1.addMessageToTxFifoQ(&TxHeader,TxData);
}