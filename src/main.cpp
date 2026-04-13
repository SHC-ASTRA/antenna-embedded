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
#include "AccelStepper.h" // --> Documentation: https://www.airspayce.com/mikem/arduino/AccelStepper/classAccelStepper.html


// ------------------ //
// Component Classes //
// ------------------ //

SFE_UBLOX_GNSS myGNSS;

Adafruit_BNO055 bno;

// Motor Driver
#define STOPPER_PIN
#define MOTOR_STEPS 200
#define RPM 
#define MICROSTEPS 
#define DIR 16
#define STEP 23
#define SLEEP 3
#define M0 4
#define M1 2
#define ENABLE_PIN 19
AccelStepper stepper(AccelStepper::DRIVER, STEP, DIR);

//------------//
//  Settings  //
//------------//

//#define ENABLE_MOVE
//#define DEBUG_PRINTS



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

enum MoveMode {
    LIMP = 0,
    HOLD,
    TRACK
} moveMode;


// --------------------- //
// Function Decleration //
// --------------------//

void msgProcessing(String msg);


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
    // MADDY IMPORTANT ADD STEPPER MOTOR DRIVER
    // MADDY HUGE
    // !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!

    //-----------------//
    //  Motor Driver  //
    //---------------//
    pinMode(M0, OUTPUT);
    pinMode(M1, OUTPUT);
    /* microstepping settings for DRV8834
        Mo  M1
        0   0   Full step
        0   1   1/8 step
        1   0   1/2 step
        z   0   1/4 step
        1   1   1/16 step
        1   z   1/32 step
        impeedance on a pin can be set by -> pinMode(pin, INPUT);
    */
    digitalWrite(M0, LOW);          // 1/8 microstep
    digitalWrite(M1, HIGH);         // 1/8 microstep

    stepper.setMaxSpeed(250);       // steps per second
    stepper.setAcceleration(80);   // steps per second^2
    delay(10000);
}

//------------------------------------------------------------------------------------------------//
//  Loop
//------------------------------------------------------------------------------------------------//

void loop() {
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
        Serial.println("bno done");

        // Poll GNSS for position data
        getPosition(myGNSS, my_pos);
        Serial.println("gps done");

        // !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
        // MADDY IMPORTANT LOOK INTO AND FIX IN A DIFFERENT WAY THAN WRAPPING AROUND
    /*
        if (requiredHeading > 170) {
            // If the required heading is greater than 170, we can assume it is a wraparound issue and set it to 170
        } else if (requiredHeading < -170) {
            // If the required heading is greater than -170, we can assume it is a wraparound issue and set it to -170
        }
    */
       

        // lat, long, alti, sats, oX, oY, oZ
        Serial.println(String(my_pos[0]) + "," + String(my_pos[1]) + "," + String(my_pos[3]) + "," + String(my_pos[2]) + "," + String(orientationData.orientation.x) + "," + String(orientationData.orientation.y) + "," + String(orientationData.orientation.z));

    }
   stepper.run();
    // !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    // MADDY IMPORTANT ADD SERIAL PRINTS FOR DEBUGGING SENSORS AND POS OF STEPPER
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

        Serial.print("Stepper State: ");
        Serial.print(stepper.currentPosition());
        if(digitalRead(ENABLE_PIN) == HIGH) {
            Serial.print(" Stepper Enabled");
        } 
        else {
            Serial.print(" Stepper Disabled"); //double check this logic
        }

    }
#endif
    // !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    // MADDY IMPORTANT ADD SEND TO BS 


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
        // add logic
        stepper.stop();
    }
    else {
        if(message.substring(0, 5)=="angle"){
            float angle = message.substring(5).toFloat();
            angle = (angle * 360)/ 1600
        }

    }
}

