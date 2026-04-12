#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include "hw_config.h"
#include "user_configs.h"
#include "SimpleFOC.h"

enum SystemState {
  MENU_MODE,  
  CALIBRATION_MODE,
  MOTOR_MODE,
  SETUP_MODE,
  ENCODER_MODE,
  INIT_TEMP_MODE,
  ZERO_MODE
};  

#define MENU_CMD		27
#define MOTOR_CMD		'm'
#define CAL_CMD			'c'
#define ENCODER_CMD		'e'
#define SETUP_CMD	    's'
#define ZERO_CMD	    'z'
#define ENTER_CMD	    13
#define CAN_CMD         "r"


// Mode Selection Class
class StateMachine 
{
public:
    StateMachine();

    void setState(SystemState next);
    void onEnter(SystemState state);

    SystemState getState() const { return currentState; }

    SystemState currentState;
    void print_menu();
    void print_setup();
    void processCommand(String cmd);
    void setMotorConfig(MotorConfig* cfgPtr) { motor_cfg_ptr = cfgPtr; }
    bool m_print_menu = true;
    bool m_in_setup = true;
    int loop_counter = 0;
    
private:
    SystemState nextState;
    bool stateChange;

    // pointer to external config
    MotorConfig* motor_cfg_ptr = nullptr;

};
#endif //STATE_MACHINE_H