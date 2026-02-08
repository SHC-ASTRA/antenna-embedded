/**
 * @file main.cpp
 * @author Riley McLain (rjm0037@uah.edu)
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
#include "DRV8834.h"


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
#define DIR 20
#define STEP 11
#define SLEEP 7
#define M0 18
#define M1 16
#define ENABLE_PIN 5
DRV8834 stepper(MOTOR_STEPS, DIR, STEP, SLEEP, M0, M1);


//------------//
//  Settings  //
//------------//

#define ENABLE_MOVE
#define DEBUG_PRINTS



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
double my_pos[3] = {0};
int currentHeading = 0;
int requiredHeading = 0;

enum MoveMode {
    LIMP = 0,
    HOLD,
    TRACK
} moveMode;


// --------------------- //
// Function Decleration //
// ------------------- //
int calcHeading(double mylat, double mylon, double targetlat, double targetlon);
float clamp_angle(float angle);


//------------------------------------------------------------------------------------------------//
//  Setup
//------------------------------------------------------------------------------------------------//
//
//
//------------------------------------------------//
//                                                //
//      ////////    //////////    //////////      //
//    //                //        //        //    //
//    //                //        //        //    //
//      //////          //        //////////      //
//            //        //        //              //
//            //        //        //              //
//    ////////          //        //              //
//                                                //
//------------------------------------------------//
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

    Serial.begin(SERIAL_BAUD); // Didnt use astramsc.h because of the vectors header and AVR compatability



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

}

//------------------------------------------------------------------------------------------------//
//  Loop
//------------------------------------------------------------------------------------------------//
//
//
//-------------------------------------------------//
//                                                 //
//    /////////      //            //////////      //
//    //      //     //            //        //    //
//    //      //     //            //        //    //
//    ////////       //            //////////      //
//    //      //     //            //              //
//    //       //    //            //              //
//    /////////      //////////    //              //
//                                                 //
//-------------------------------------------------//
void loop() {
    // Timeouts
    if (millis() - lastRoverPos > 5000 && millis() - lastAlignment < 1000 && millis() > 5000) {
        // Stop if no rover position received in 5 seconds
    }

    // Polling sensors
    if (millis() - lastSensorPoll > 100) {
        lastSensorPoll = millis();

        // Poll BNO055 for orientation data
        sensors_event_t orientationData;
        bno.getEvent(&orientationData, Adafruit_BNO055::VECTOR_EULER);
        currentHeading = orientationData.orientation.x;

        // Poll GNSS for position data
        getPosition(myGNSS, my_pos);

        requiredHeading = calcHeading(my_pos[0], my_pos[1], roverlat, roverlon);

        currentHeading = clamp_angle(currentHeading);
        requiredHeading = clamp_angle(requiredHeading);

        // !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
        // MADDY IMPORTANT LOOK INTO AND FIX IN A DIFFERENT WAY
    
        if (requiredHeading > 170) {
            // If the required heading is greater than 170, we can assume it is a wraparound issue and set it to 170
        } else if (requiredHeading < -170) {
            // If the required heading is greater than -170, we can assume it is a wraparound issue and set it to -170
        }
    }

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
        Serial.print(my_pos[2]);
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
        Serial.print(stepper.getCurrentState());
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
//
//
//----------------------------------------------------//
//                                                    //
//    //////////    //          //      //////////    //
//    //            //\\        //    //              //
//    //            //  \\      //    //              //
//    //////        //    \\    //    //              //
//    //            //      \\  //    //              //
//    //            //        \\//    //              //
//    //            //          //      //////////    //
//                                                    //
//----------------------------------------------------//

int calcHeading(double mylat, double mylon, double targetlat, double targetlon)
{
    double my_lat_r = mylat * M_PI / 180.0;
    double my_lon_r = mylon * M_PI / 180.0;
    double t_lat_r = targetlat * M_PI / 180.0;
    double t_lon_r = targetlon * M_PI / 180.0;
    double x = cos(t_lat_r) * sin(t_lon_r - my_lon_r);
    double y = cos(my_lat_r) * sin(t_lat_r) - sin(my_lat_r) * cos(t_lat_r) * cos(t_lon_r - my_lon_r);

    int deg = atan2(x, y) * 180.0 / M_PI;  // Calculate angle and convert to degrees [-180, 180]
    return (deg + 360) % 360;  // Normalize to 0-360 degrees
}

float clamp_angle(float angle)
{
      angle = fmod(angle, 360.0);
    if (angle < 0) {
        angle += 360;
    }
    if (angle > 180) {
        angle -= 360;
    }
    return angle;

}
