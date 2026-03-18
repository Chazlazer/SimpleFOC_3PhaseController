// Arduino Includes
#include <Arduino.h>
#include "EEPROM.h"

// User Includes
#include "canbus.h"
#include "clocks.h"
#include "hw_config.h"
#include "StateMachine.h"
#include "user_configs.h"

// FOC Includes
#include "SimpleFOC.h"
#include "SimpleFOCDrivers.h"
#include "drivers/stspin32g4/STSPIN32G4.h"
#include "utilities/stm32math/STM32G4CORDICTrigFunctions.h"

#define VERSION_NUM 1.0f
#define DC_POWER_SUPPLY_VOLTAGE 12.0

// Motor Instance
BLDCMotor motor = BLDCMotor(14,1.4);
// BLDCMotor motor = BLDCMotor(11, 0.4, 380);

// Driver
STSPIN32G4 driver = STSPIN32G4();

// Current Sensor
LowsideCurrentSense currentSense = LowsideCurrentSense(0.003f, -64.0f/7.0f, OP1_OUT, _NC, OP2_OUT);

// Encoder
SPIClass spi3 = SPIClass(SPI_MOSI, SPI_MISO,SPI_SCK);
MagneticSensorSPI sensor = MagneticSensorSPI(MA730_SPI,SPI_CS);

// // TwoWire i2c2 = TwoWire(I2C_SDA, I2C_SCL);
// // MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);

// SimpleFOC Commander
Commander command = Commander(Serial);
float target_voltage = 0.0;
void doTarget(char* cmd) { command.scalar(&target_voltage, cmd); }


// User Interface and State Machine
StateMachine state_machine;
MotorConfig cfg;

// CANBUS
CANBus can_bus(CAN_SHDN, CAN_TERM);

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

String inputString = "";

void SerialEvent();
void can_tx_rx(void);
void setup_simplefoc();
void encoder_mode();
void calibration_mode();
void setup_mode();
void motor_mode();
bool isConfigEmpty(const MotorConfig &c);
void setDefaultMotorConfig(MotorConfig &c);
float read_vbus();
void set_dead_time_minimum(bool value);

void setup() {
    delay(7000);
    pinMode(LED_BUILTIN, OUTPUT);
    pinMode(CAN_TERM,OUTPUT);
    pinMode(V_SENSE, INPUT_ANALOG);
    
    // Initalize CORDIC
    SimpleFOC_CORDIC_Config();

    
    // Init Serial USB
    Serial.begin(115200);
    inputString.reserve(200);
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
    
    // Init CAN
    can_bus.init(&cfg);

    // Setup CAN RX/TX
    can_bus.can_rx_init();
    can_bus.can_tx_init();
    
    // Start CAN Bus
    can_bus.start();
    
    Serial.print("Version: ");
    Serial.println(VERSION_NUM);
    state_machine.print_menu();
    motor.disable();
}

void loop() {
    SerialEvent();
    can_tx_rx();
    // Update Sensor if loopFOC isn't running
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

void SerialEvent(){
  if(Serial.available()){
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

  float target = max(min( Kp * (can_bus.commands.position - sensor.getAngle()) + Kd *(motor.velocity_limit - sensor.getVelocity()),motor.voltage_limit),-motor.voltage_limit);
  motor.target = target*motor.sensor_direction;
  // motor.target = target_position;
  motor.loopFOC();
  motor.move();
  if (now - lastPrintTime2 >= 100) {
      lastPrintTime2 += 20;
      Serial.print("\rPos ");
      Serial.print(can_bus.commands.position);
      Serial.print(" Vel: ");
      Serial.print(can_bus.commands.velocity);
      Serial.print(" Kp: ");
      Serial.print(can_bus.commands.Kp);
      Serial.print(" Kd: ");
      Serial.print(can_bus.commands.Kd);
      Serial.print(" Tff ");
      Serial.print(can_bus.commands.tff);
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
  c.CAN_ENABLE = true;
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

void can_tx_rx(void){
  unsigned int now = millis();
	int no_message = HAL_FDCAN_GetRxMessage(&can_bus.hfdcan1, FDCAN_RX_FIFO0, &can_bus.can_rx.rx_header, can_bus.can_rx.data);
  // if (now - lastPrintTime2 >= 100) {
  //     lastPrintTime2 += 20;
  //     Serial.print("Message ");
  //     Serial.println(no_message == HAL_OK ? "Received" : "None");

  //   }
	if(!no_message){

    // Pack commands
		can_bus.pack_reply(&can_bus.can_tx, cfg.CAN_ID,  motor.shaftAngle()/cfg.GR, motor.shaftVelocity()/cfg.GR, currentSense.getDCCurrent()*cfg.KT*cfg.GR);	// Pack response
		HAL_FDCAN_AddMessageToTxFifoQ(&can_bus.hfdcan1, &can_bus.can_tx.tx_header, can_bus.can_tx.data);	// Send response
	  if(((can_bus.can_rx.data[0]==0xFF) & (can_bus.can_rx.data[1]==0xFF) & (can_bus.can_rx.data[2]==0xFF) & (can_bus.can_rx.data[3]==0xFF) & (can_bus.can_rx.data[4]==0xFF) & (can_bus.can_rx.data[5]==0xFF) & (can_bus.can_rx.data[6]==0xFF) & (can_bus.can_rx.data[7]==0xFC))){
		  state_machine.setState(SystemState::MOTOR_MODE);
		  }
	  else if(((can_bus.can_rx.data[0]==0xFF) & (can_bus.can_rx.data[1]==0xFF) & (can_bus.can_rx.data[2]==0xFF) & (can_bus.can_rx.data[3]==0xFF) * (can_bus.can_rx.data[4]==0xFF) & (can_bus.can_rx.data[5]==0xFF) & (can_bus.can_rx.data[6]==0xFF) & (can_bus.can_rx.data[7]==0xFD))){
		  state_machine.setState(SystemState::MENU_MODE);
		  }
	  else if(((can_bus.can_rx.data[0]==0xFF) & (can_bus.can_rx.data[1]==0xFF) & (can_bus.can_rx.data[2]==0xFF) & (can_bus.can_rx.data[3]==0xFF) * (can_bus.can_rx.data[4]==0xFF) & (can_bus.can_rx.data[5]==0xFF) & (can_bus.can_rx.data[6]==0xFF) & (can_bus.can_rx.data[7]==0xFE))){
		  state_machine.setState(SystemState::ZERO_MODE);
		  }
	  else{
      // Unpack commands
		  can_bus.unpack_cmd(can_bus.can_rx);

      // Reset timeout counter
		  can_bus.timeout = 0;
	  }
	}
}