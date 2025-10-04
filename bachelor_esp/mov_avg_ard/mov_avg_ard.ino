#include <Arduino.h>
#include <TFT_eSPI.h>
#include <SPI.h>
// #include <BasicLinearAlgebra.h>
// using namespace BLA;

//screen setup and naming
TFT_eSPI tft = TFT_eSPI();

// make true/false to enable/disable sensors
const bool botsens = false;
const bool botmidsens = false;
const bool topmidsens = false;
const bool topsens = true;

// Sensorpins
const int bottomSensorPin = 26;
const int bottomMiddleSensorPin = 25;
const int topMiddleSensorPin = 33;
const int topSensorPin = 32;

// Sensor values
int bottomReading;
int bottomMidReading;
int topMidReading;
int topReading;


// pressure test
const unsigned long sampleTime = 200;
#define CONVERSION 50.0/3500.0
#define WIN_SIZE 5
double filterread[WIN_SIZE];
int inx = 0;
double sum = 0.0;

double movAvgFilter(double &filterSum, double *window, int &index, const int winSize, int reading);

void readSensors()  {
  if (botsens)    {bottomReading = analogRead(bottomSensorPin);}
  if (botmidsens) {bottomMidReading = analogRead(bottomMiddleSensorPin);}
  if (topmidsens) {topMidReading = analogRead(topMiddleSensorPin);}
  if (topsens)    {topReading = analogRead(topSensorPin);}
}

// void  printSensors()  {
//   if (botsens)    {Serial.println("bottom: " + String(bottomReading));}
//   if (botmidsens) {Serial.println("botmid: " + String(bottomMidReading));}
//   if (topmidsens) {Serial.println("topmid: " + String(topMidReading));}
//   if (topsens)    {Serial.println("top:    " + String(topReading));}
// }


void setup() {
  // put your setup code here, to run once:
  // Screen startup
  tft.init();
  tft.setRotation(3);
  tft.invertDisplay(true);
  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(1);

  // Pinmodes
  pinMode(bottomSensorPin, INPUT);
  pinMode(bottomMiddleSensorPin, INPUT);
  pinMode(topMiddleSensorPin, INPUT);
  pinMode(topSensorPin, INPUT);
  

  Serial.begin(115200);

  for (int i=0; i<WIN_SIZE; i++) {
    filterread[i] = 0;
  }
}

void loop() {
  // reading sensors
  readSensors();

  double filterOutput = (movAvgFilter(sum, filterread, inx, WIN_SIZE,topReading));
  if (filterOutput < 0.0001) filterOutput = 0.0;
  Serial.print(filterOutput);
  Serial.print(",");
  
  delay(sampleTime);
}

double movAvgFilter(double &filterSum, double *window, int &index, const int winSize, int reading){
  filterSum -= window[index];
  double convertedReading = static_cast<double>(reading*CONVERSION);
  window[index] = convertedReading;
  filterSum += convertedReading;
  index = (index+1) % winSize;
  return filterSum/winSize;
}