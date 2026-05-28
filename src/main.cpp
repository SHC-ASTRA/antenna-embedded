/**
 * @file main.cpp
 * @author Iggy Cusack (bc1054@uah.edu)
 * @brief Tracking antenna code, controls motor based on GPS information
 *
 */
//----------//
// Includes //
//----------//
#include "AstraMisc.h"
#include "AstraSensors.h"
#include <Arduino.h>
#include "ODriveCAN.h"
#include "ODriveESP32TWAI.hpp"
#include "driver/twai.h"

#define CAN_BAUDRATE 1000000
#define ODRV0_NODE_ID 0
#define CAN_TX 21
#define CAN_RX 48

// how close to the target angle (in degrees) before stop
// can probably decrease with calibration
#define ANGLE_DEADZONE 10.0f
#define MOTOR_VELOCITY 0.5f // (rev/s)

struct ODriveUserData
{
  Heartbeat_msg_t last_heartbeat;
  bool received_heartbeat = false;
  Get_Encoder_Estimates_msg_t last_feedback;
  bool received_feedback = false;
};

SFE_UBLOX_GNSS myGNSS;
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x29);
ESP32TWAIIntf can_intf;
ODriveCAN odrv0(wrap_can_intf(can_intf), ODRV0_NODE_ID);
ODriveCAN *odrives[] = {&odrv0};
ODriveUserData odrv0_user_data;

String latestCommand = "";
bool gpsFoundOnBoot = false;

// Angle targeting state
bool hasTargetAngle = false;
float targetAngle = 0.0f; // degrees, same frame as yaw (-180 to +180)
bool isStopped = false;

bool setupCan()
{
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX, (gpio_num_t)CAN_RX, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK)
    return false;
  if (twai_start() != ESP_OK)
  {
    twai_driver_uninstall();
    return false;
  }
  return true;
}

void onHeartbeat(Heartbeat_msg_t &msg, void *user_data)
{
  ODriveUserData *odrv_user_data = static_cast<ODriveUserData *>(user_data);
  odrv_user_data->last_heartbeat = msg;
  odrv_user_data->received_heartbeat = true;
}

void onFeedback(Get_Encoder_Estimates_msg_t &msg, void *user_data)
{
  ODriveUserData *odrv_user_data = static_cast<ODriveUserData *>(user_data);
  odrv_user_data->last_feedback = msg;
  odrv_user_data->received_feedback = true;
}

void onCanMessage(const CanMsg &msg)
{
  for (auto odrive : odrives)
    onReceive(msg, *odrive);
}

/**
 * Wraps an angle to the range (-180, +180].
 */
float wrapAngle(float angle)
{
  while (angle > 180.0f)
    angle -= 360.0f;
  while (angle <= -180.0f)
    angle += 360.0f;
  return angle;
}

/**
 * Returns the shortest signed angular error from current to target.
 * Positive = target is CCW from current (or whichever direction atan2 increases).
 * Negative = target is CW.
 */
float angularError(float current, float target)
{
  return wrapAngle(target - current);
}

void ensureClosedLoop()
{
  if (odrv0_user_data.last_heartbeat.Axis_State ==
      ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL)
    return;

  odrv0.clearErrors();
  odrv0.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
  // Pump events briefly to let the state transition complete
  for (int i = 0; i < 15; ++i)
  {
    delay(10);
    pumpEvents(can_intf);
  }
}

enum class AntennaCommand
{
  NONE,
  ANGLE,
  RECENTER,
  STOP
};

struct ParsedCommand
{
  AntennaCommand type = AntennaCommand::NONE;
  float angle = 0.0f;
};

/**
 * Parse incoming serial commands:
 *   "angle,{value}\n"  -> ANGLE
 *   "recenter\n"       -> RECENTER
 *   "stop\n"           -> STOP=
 */
ParsedCommand parseCommand(const String &cmd)
{
  ParsedCommand result;
  if (cmd.startsWith("angle,"))
  {
    String valueStr = cmd.substring(6);
    valueStr.trim();
    if (valueStr.length() > 0)
    {
      result.type = AntennaCommand::ANGLE;
      result.angle = wrapAngle(valueStr.toFloat());
    }
  }
  else if (cmd == "recenter")
  {
    result.type = AntennaCommand::RECENTER;
  }
  else if (cmd == "stop")
  {
    result.type = AntennaCommand::STOP;
  }
  return result;
}

void setup()
{
  Wire.begin(8, 9);
  Serial.begin(SERIAL_BAUD);
  for (int i = 0; i < 30 && !Serial; i++)
  {
    delay(100);
  }
  delay(500);

  Serial.println("[INFO] Serial beginning");

  if (!bno.begin())
  {
    Serial.println("NO BNO055");
  }
  else
  {
    Serial.println("YES BNO055");
  }

  gpsFoundOnBoot = myGNSS.begin();
  if (!gpsFoundOnBoot)
  {
    Serial.println("NO GPS");
  }
  else
  {
    Serial.println("YES GPS");
    myGNSS.setI2COutput(COM_TYPE_UBX);
    myGNSS.setNavigationFrequency(30);
  }

  odrv0.onFeedback(onFeedback, &odrv0_user_data);
  odrv0.onStatus(onHeartbeat, &odrv0_user_data);

  if (!setupCan())
  {
    Serial.println("CAN failed to initialize: reset required");
    while (true)
      ;
  }

  Serial.println("Enabling closed loop control...");
  unsigned long startTime = millis();
  while (odrv0_user_data.last_heartbeat.Axis_State !=
         ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL)
  {

    if (millis() - startTime > 5000)
    {
      Serial.println("[WARN] ODrive closed loop timeout — continuing anyway");
      break;
    }

    odrv0.clearErrors();
    delay(1);
    odrv0.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
    for (int i = 0; i < 15; ++i)
    {
      delay(10);
      pumpEvents(can_intf);
    }
  }

  Serial.println("[INFO] End of setup");
}

void loop()
{
  pumpEvents(can_intf);

  // command handling
  if (Serial.available())
  {
    latestCommand = Serial.readStringUntil('\n');
    latestCommand.trim();

    if (latestCommand == "ping")
    {
      Serial.println("pong");
    }

    ParsedCommand cmd = parseCommand(latestCommand);
    switch (cmd.type)
    {

    case AntennaCommand::ANGLE:
      targetAngle = cmd.angle;
      hasTargetAngle = true;
      isStopped = false;
      ensureClosedLoop();
      Serial.print("[INFO] TARGET ANGLE: ");
      Serial.println(targetAngle);
      break;

    case AntennaCommand::RECENTER:
      targetAngle = 0.0f;
      hasTargetAngle = true;
      isStopped = false;
      ensureClosedLoop();
      Serial.println("[INFO] RECENTER");
      break;

    case AntennaCommand::STOP:
      hasTargetAngle = false;
      isStopped = true;
      odrv0.setVelocity(0.0f);
      odrv0.setState(ODriveAxisState::AXIS_STATE_IDLE);
      Serial.println("[INFO] STOP");
      break;

    default:
      break;
    }
  }

  // magnetometer reading
  sensors_event_t event;
  bno.getEvent(&event);
  uint8_t system, gyro, accel, mag;
  system = gyro = accel = mag = 0;
  bno.getCalibration(&system, &gyro, &accel, &mag);

  sensors_event_t magEvent;
  bno.getEvent(&magEvent, Adafruit_BNO055::VECTOR_MAGNETOMETER);

  float magX = magEvent.magnetic.x;
  float magY = magEvent.magnetic.y;
  float magZ = magEvent.magnetic.z;
  float yaw = atan2(magX, magY) * 180.0f / 3.14159f; // -180 to +180, 0 = North

  // serial string for sending to antenna node
  String latestInfo = "info,";
  latestInfo.concat(myGNSS.getLatitude());
  latestInfo += ",";
  latestInfo.concat(myGNSS.getLongitude());
  latestInfo += ",";
  latestInfo.concat(myGNSS.getSIV());
  latestInfo += ",";
  latestInfo.concat(myGNSS.getAltitude());
  latestInfo += ",";
  latestInfo.concat(event.orientation.x);
  latestInfo += ",";
  latestInfo.concat(event.orientation.y);
  latestInfo += ",";
  latestInfo.concat(event.orientation.z);
  latestInfo += ",";
  latestInfo.concat(String(yaw, 3));
  latestInfo += ",";
  latestInfo.concat(targetAngle);
  latestInfo += ",";
  latestInfo.concat(mag);

  Serial.println(latestInfo);

  // motor control
  if (isStopped)
  {
    // motor is in IDLE - moves freely
  }
  else if (hasTargetAngle)
  {
    float error = angularError(yaw, targetAngle);

    if (abs(error) <= ANGLE_DEADZONE)
    {
      odrv0.setVelocity(0.0f); // within deadzone, stay still
    }
    else
    {
      // outside deadzone (either seeking or correcting drift)
      float velocity = (error > 0) ? MOTOR_VELOCITY : -MOTOR_VELOCITY;
      odrv0.setVelocity(velocity);
    }
  }

  delay(100);
}
