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

using namespace vex;

// A global instance of competition
competition Competition;


inertial accelSensor(10);
gps gpsSensor(11);
rotation odomSensor(12);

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
  
  Brain.screen.print("X variance: %lf", getVariance(sampleX));
  Brain.screen.newLine();
  Brain.screen.print("Y variance: %lf", getVariance(sampleY));
  Brain.screen.newLine();
  Brain.screen.print("Heading variance: %lf", getVariance(sampleHeading));
  Brain.screen.newLine();

  while(true)
  {
    wait(1000, msec)
  }
}


void harvestAccel()
{
  for(size_t i; i < 10000; i++)
  {
    sampleX.push_back(accelSensor.acceleration(xaxis));
    sampleY.push_back(accelSensor.acceleration(yaxis));
    sampleHeading.push_back(accelSensor.rotation(degrees));
    wait(1, msec);
  }
}


void usercontrol(void)
{

  switch mode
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
