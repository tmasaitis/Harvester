/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       orion                                                     */
/*    Created:      12/1/2026, 6:16:02 PM                                     */
/*    Description:  V5 project                                                */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include <vector>
#include <numeric>
#include <cmath>
#include <fstream>

using namespace vex;

// A global instance of competition
brain Brain;
competition Competition;
controller Controller;


motor motorL1 = motor(0, ratio18_1, true);
motor motorL2 = motor(1, ratio18_1, true);
motor motorL3 = motor(2, false);
motor motorR1 = motor(9, ratio18_1, false);
motor motorR2 = motor(8, ratio18_1, false);
motor motorR3 = motor(7, true);

motor_group motorsL = motor_group(motorL1, motorL2, motorL3);
motor_group motorsR = motor_group(motorR1, motorR2, motorR3);



void saveVectorToCSV(const std::vector<std::vector<double>>& data, const char* filename) {

    if (!Brain.SDcard.isInserted()) {
        Brain.Screen.print("Error: No SD Card inserted");
        return;
    }

    std::ofstream file(filename);
    if (!file.is_open()) {
        Brain.Screen.print("Error: Could not open file");
        return;
    }

    file << "Quality,X,Y,Heading\n";

    for (size_t i = 0; i < data.size(); ++i) {
        for (size_t j = 0; j < data[i].size(); ++j) {
            file << data[i][j];
            if (j < data[i].size() - 1) {
                file << ","; 
            }
        }
        file << "\n";
    }
    file.close();
}



inertial accelSensor(10);
gps gpsSensor(11);
rotation odomSensor(12);

std::vector<double> quality;
std::vector<double> sampleX;
std::vector<double> sampleY;
std::vector<double> sampleHeading;



enum class Mode {
  ACCEL,
  GPS,
  ODOM
};


Mode mode = Mode::ACCEL;




double getVariance(const std::vector<double>& data, bool isSample = true) {
    size_t n = data.size();
    if (n <= 1) return 0.0;

    double sum = std::accumulate(data.begin(), data.end(), 0.0);
    double mean = sum / n;

    double sq_diff_sum = std::accumulate(data.begin(), data.end(), 0.0,
        [mean](double acc, double val) {
            return acc + std::pow(val - mean, 2);
        });

    return sq_diff_sum / (isSample ? (n - 1) : n);
}




void display()
{
  
  Brain.Screen.print("X variance: %lf", getVariance(sampleX));
  Brain.Screen.newLine();
  Brain.Screen.print("Y variance: %lf", getVariance(sampleY));
  Brain.Screen.newLine();
  Brain.Screen.print("Heading variance: %lf", getVariance(sampleHeading));
  Brain.Screen.newLine();

  while(true)
  {
    wait(1000, msec);
  }
}


void harvestAccel()
{
  for(size_t i = 0; i < 10000; i++)
  {
    sampleX.push_back(accelSensor.acceleration(xaxis));
    sampleY.push_back(accelSensor.acceleration(yaxis));
    sampleHeading.push_back(accelSensor.rotation(degrees));
    wait(1, msec);
  }
}


void harvestGPS()
{
  while(!Controller.ButtonB.pressing())
  {
    quality.push_back(gpsSensor.quality());
    sampleX.push_back(gpsSensor.xPosition(mm));
    sampleY.push_back(gpsSensor.yPosition(mm));
    sampleHeading.push_back(gpsSensor.heading(degrees));
    wait(10, msec);
  }
  std::vector<std::vector<double>> output = {quality, sampleX, sampleY, sampleHeading};
  saveVectorToCSV(output, "GPSData.csv");
}


bool driving = false;

void toggleDrive()
{
  driving = !driving;
  if(!driving)
  {
    sampleY.push_back(odomSensor.position(degrees));
    odomSensor.setPosition(0, degrees);
  }
   
}


void userDrive()
{
  int throttle = driving * 10;

  if (driving) {
    
    motorsL.spin(forward, throttle, percent);
    motorsR.spin(forward, throttle, percent);

  } else {
    motorsL.stop(brake);
    motorsR.stop(brake);
  }
}

void harvestOdom()
{
  odomSensor.setPosition(0, degrees);

  Controller.ButtonA.pressed(toggleDrive);

  while(!Controller.ButtonB.pressing())
  {
    wait(10, msec);
  }
}


void usercontrol(void)
{

  switch(mode)
  {
    case Mode::ACCEL:
      harvestAccel();
      break;
    case Mode::GPS:
      harvestGPS();
      break;
    case Mode::ODOM:
      harvestOdom();
      break;
  }
}


int main() {

  Competition.drivercontrol(usercontrol);

  while (true) {
    wait(100, msec);
  }
}
