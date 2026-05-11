/**
 * @file main.cpp
 * @author Madeline Teer (mgt0010@uah.edu)
 * @brief Tracking antenna code, controls motor based on GPS information
 *
 */

//----------//
// Includes //
//----------//

#define SFE_UBLOX_REDUCED_PROG_MEM

#include <Arduino.h>

#include "AstraSensors.h"
#include "AstraMisc.h"
#include "ODriveCAN.h"

// ------------------ //
// Component Classes //
// ------------------ //

SFE_UBLOX_GNSS myGNSS;

Adafruit_BNO055 bno;


//------------//
//  Settings  //
//------------//

//#define ENABLE_MOVE
//#define DEBUG_PRINTS




//--------------//
//  CAN Setup  //
//------------//

    #define CAN_BAUDRATE 250000
    #define ODRV0_NODE_ID 0

    // See https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/twai.html
    #include "driver/twai.h"
    #include "ODriveESP32TWAI.hpp"

    #define ESP32_TWAI_TX_PIN 47
    #define ESP32_TWAI_RX_PIN 48

    ESP32TWAIIntf can_intf;

    bool setupCan() {
        twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
            (gpio_num_t)ESP32_TWAI_TX_PIN,
            (gpio_num_t)ESP32_TWAI_RX_PIN,
            TWAI_MODE_NORMAL
        );

        twai_timing_config_t t_config;
        switch (CAN_BAUDRATE) {
            case 1000000: t_config = TWAI_TIMING_CONFIG_1MBITS(); break;
            case 800000:  t_config = TWAI_TIMING_CONFIG_800KBITS(); break;
            case 500000:  t_config = TWAI_TIMING_CONFIG_500KBITS(); break;
            case 250000:  t_config = TWAI_TIMING_CONFIG_250KBITS(); break;
            case 125000:  t_config = TWAI_TIMING_CONFIG_125KBITS(); break;
            case 100000:  t_config = TWAI_TIMING_CONFIG_100KBITS(); break;
            case 50000:   t_config = TWAI_TIMING_CONFIG_50KBITS(); break;
            case 25000:   t_config = TWAI_TIMING_CONFIG_25KBITS(); break;
            default:      t_config = TWAI_TIMING_CONFIG_250KBITS(); break;
        }

        twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

        if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
            return false;
        }

        if (twai_start() != ESP_OK) {
            twai_driver_uninstall();
            return false;
        }

        return true;
    }


// ----------------- //
// Global Variables //
// --------------- //

bool gpsFoundOnBoot = false;

// Timming
long lastAlignment = 0;
long lastRoverPos = 0;
long lastPrint = 0;
long lastTelemetry = 0;
long lastSensorPoll = 0;


double roverlat = 0;
double roverlon = 0;
double my_pos[4] = {0};



// --------------------- //
// Function Decleration //
// --------------------//
void msgProcessing(String msg);

// ------------- //
// ODrive Setup //
// ------------//

// Instantiate ODrive objects
ODriveCAN odrv0(wrap_can_intf(can_intf), ODRV0_NODE_ID); // Standard CAN message ID
ODriveCAN* odrives[] = {&odrv0}; // Make sure all ODriveCAN instances are accounted for here

struct ODriveUserData {
  Heartbeat_msg_t last_heartbeat;
  bool received_heartbeat = false;
  Get_Encoder_Estimates_msg_t last_feedback;
  bool received_feedback = false;
};

// Keep some application-specific user data for every ODrive.
ODriveUserData odrv0_user_data;

// Called every time a Heartbeat message arrives from the ODrive
void onHeartbeat(Heartbeat_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_heartbeat = msg;
  odrv_user_data->received_heartbeat = true;
}

// Called every time a feedback message arrives from the ODrive
void onFeedback(Get_Encoder_Estimates_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_feedback = msg;
  odrv_user_data->received_feedback = true;
}

// Called for every message that arrives on the CAN bus
void onCanMessage(const CanMsg& msg) {
  for (auto odrive: odrives) {
    onReceive(msg, *odrive);
  }
}


//------------------------------------------------------------------------------------------------//
//  Setup
//------------------------------------------------------------------------------------------------//

void setup() {

    //--------//
    //  Pins  //
    //--------//

    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(1000);
    digitalWrite(LED_BUILTIN, LOW);

    //-----------------//
    // Communications //
    //-----------------//

    Serial.begin(SERIAL_BAUD); 



    //-----------//
    //  Sensors  //
    //-----------//

    if(!bno.begin())
        Serial.println("BNO055 failed");
    else
        Serial.println("BNO055 started successfully");

    gpsFoundOnBoot = myGNSS.begin();
    if(!gpsFoundOnBoot)
        Serial.println("GPS not working");
    else
        Serial.println("GPS is working");

    // Setup for GPS (copied directly from Core)

    myGNSS.setI2COutput(COM_TYPE_UBX); //Set the I2C port to output UBX only (turn off NMEA noise)
    myGNSS.setNavigationFrequency(30);
    // Create storage for the time pulse parameters
    UBX_CFG_TP5_data_t timePulseParameters;

    // Get the time pulse parameters
    if (myGNSS.getTimePulseParameters(&timePulseParameters) == false)
    {
        Serial.println(F("getTimePulseParameters failed! not Freezing..."));
    }

    // Print the CFG TP5 version
    Serial.print(F("UBX_CFG_TP5 version: "));
    Serial.println(timePulseParameters.version);

    timePulseParameters.tpIdx = 0; // Select the TIMEPULSE pin
    //timePulseParameters.tpIdx = 1; // Or we could select the TIMEPULSE2 pin instead, if the module has one

    // We can configure the time pulse pin to produce a defined frequency or period
    // Here is how to set the frequency:

    // While the module is _locking_ to GNSS time, make it generate 2kHz
    timePulseParameters.freqPeriod = 2000; // Set the frequency/period to 2000Hz
    timePulseParameters.pulseLenRatio = 0x55555555; // Set the pulse ratio to 1/3 * 2^32 to produce 33:67 mark:space

    // When the module is _locked_ to GNSS time, make it generate 1kHz
    timePulseParameters.freqPeriodLock = 1000; // Set the frequency/period to 1000Hz
    timePulseParameters.pulseLenRatioLock = 0x80000000; // Set the pulse ratio to 1/2 * 2^32 to produce 50:50 mark:space

    timePulseParameters.flags.bits.active = 1; // Make sure the active flag is set to enable the time pulse. (Set to 0 to disable.)
    timePulseParameters.flags.bits.lockedOtherSet = 1; // Tell the module to use freqPeriod while locking and freqPeriodLock when locked to GNSS time
    timePulseParameters.flags.bits.isFreq = 1; // Tell the module that we want to set the frequency (not the period)
    timePulseParameters.flags.bits.isLength = 0; // Tell the module that pulseLenRatio is a ratio / duty cycle (* 2^-32) - not a length (in us)
    timePulseParameters.flags.bits.polarity = 1; // Tell the module that we want the rising edge at the top of second. (Set to 0 for falling edge.)

    // Now set the time pulse parameters
    if (myGNSS.setTimePulseParameters(&timePulseParameters) == false)
    {
        Serial.println(F("setTimePulseParameters failed!"));
    }
    else
    {
        Serial.println(F("Success! (setTimePulseParameters)"));
    }

    // !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    // MADDY IMPORTANT ADD ODRIVE
    // MADDY HUGE
    // !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!

    // Register callbacks for the heartbeat and encoder feedback messages
        odrv0.onFeedback(onFeedback, &odrv0_user_data);
        odrv0.onStatus(onHeartbeat, &odrv0_user_data);
     if (!setupCan()) {
        Serial.println("CAN failed to initialize: reset required");
     }

    while (!odrv0_user_data.received_heartbeat) {
        pumpEvents(can_intf); //doccumentation shows taht this has been found to reduce the # of dropped messages
    }                        // ^^ should be droped for applications requiring over 100Hz

    odrv0.clearErrors();
    odrv0.setControllerMode(
        CONTROL_MODE_POSITION_CONTROL,
        INPUT_MODE_TRAP_TRAJ
    );
    
    // ASK DAVID
    odrv0.setLimits(
    0.3, // velocity limit (turns/sec)
    2.0  // current limit (amps)
    );

    odrv0.setState(AXIS_STATE_CLOSED_LOOP_CONTROL);
    delay(100);

    
}

//------------------------------------------------------------------------------------------------//
//  Loop
//------------------------------------------------------------------------------------------------//

void loop() {

    pumpEvents(can_intf);
    
    // Timeouts
    if (millis() - lastRoverPos > 5000 && millis() - lastAlignment < 1000 && millis() > 5000) {
        // Stop if no rover position received in 5 seconds
    }
    if(Serial.available()){
        String message = Serial.readStringUntil('\n');
        msgProcessing(message);

    }

    // Polling sensors
    if (millis() - lastSensorPoll > 100) {
        lastSensorPoll = millis();

        // Poll BNO055 for orientation data
        sensors_event_t orientationData;
        bno.getEvent(&orientationData, Adafruit_BNO055::VECTOR_EULER);

        // Poll GNSS for position data
        getPosition(myGNSS, my_pos);
       
        //SENDING TO BASE STATION FEEDBACK
        // lat, long, alti, sats, oX, oY, oZ
        Serial.println(String(my_pos[0]) + "," + String(my_pos[1]) + "," + String(my_pos[3]) + "," + String(my_pos[2]) + "," + String(orientationData.orientation.x) + "," + String(orientationData.orientation.y) + "," + String(orientationData.orientation.z));

    }

    

#ifdef DEBUG_PRINTS
    if(millis()-lastPrint > 2000) {
        lastPrint = millis();

        uint8_t system, gyro, accel, mag = 0;
        bno.getCalibration(&system, &gyro, &accel, &mag);
        Serial.println();
        Serial.print("Calibration: Sys=");
        Serial.print(system);
        Serial.print(" Gyro=");
        Serial.print(gyro);
        Serial.print(" Accel=");
        Serial.print(accel);
        Serial.print(" Mag=");
        Serial.print(mag);
        Serial.println();

         if (!gpsFoundOnBoot) {
            Serial.println("GPS not found on boot.");
        }
        Serial.print("   My position: ");
        Serial.print(my_pos[0], 7);
        Serial.print(",  ");
        Serial.print(my_pos[1], 7);
        Serial.print(" (");
        Serial.print(my_pos[3]);
        Serial.print(" sats)");
        Serial.println();

        Serial.print("Rover position: ");
        Serial.print(roverlat, 7);
        Serial.print(",  ");
        Serial.print(roverlon, 7);
        Serial.println();

        Serial.print("Current Heading: ");
        Serial.println(currentHeading);
        Serial.print("Required Heading: ");
        Serial.println(requiredHeading);

        if(odrv0_user_data.received_feedback){
        Serial.print("Motor Pos: ");
        Serial.println(odrv0_user_data.last_feedback.Pos_Estimate);
        }

        Serial.print("Axis State: ");
        Serial.println(odrv0_user_data.last_heartbeat.Axis_State);

        
        if(odrv0_user_data.last_heartbeat.Axis_Error != 0){
            Serial.print("ODrive Error: ");
            Serial.println(odrv0_user_data.last_heartbeat.Axis_Error);
        }

    }
#endif
    

}

//------------------------------------------------------------------------------------------------//
//  Function definitions
//------------------------------------------------------------------------------------------------//
void msgProcessing(String message){
    message.toLowerCase(); 

    if(message=="ping"){
        Serial.println("pong");
    }
    else if(message=="center"){
        //add logic

    }
    else if(message == "stop"){
        // Hold current position
            float currentPos =
                odrv0_user_data.last_feedback.Pos_Estimate;

            odrv0.setPosition(currentPos);    
    }
    else {
        if(message.substring(0, 5)=="angle"){

            // add zero offset meaning trns becomes (angle-offset)/360 * gearRatio
            float gearRatio = 10;
            float angle = message.substring(5).toFloat();
            angle = constrain(angle, -170, 170);
            float turns = angle / 360.0 * gearRatio;
            odrv0.setPosition(turns);
        }

    }
}

