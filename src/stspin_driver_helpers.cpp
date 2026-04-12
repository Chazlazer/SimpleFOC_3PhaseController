#include "stspin_driver_helpers.h"

void set_dead_time_minimum(STSPIN32G4 driver, bool value){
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

void set_deglitch_time_vds(STSPIN32G4 driver, int value){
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