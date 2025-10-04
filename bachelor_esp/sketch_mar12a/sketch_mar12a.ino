#include <TFT_eSPI.h> // Graphics and font library for ST7735 driver chip
#include <SPI.h>

TFT_eSPI tft = TFT_eSPI(); 

int sensorPin[4] = {A4, A5, A18, A19};   // select the input pin for the potentiometer
float sensorValue[4] = {0,0,0,0};  // variable to store the value coming from the sensor

const float SCALING = 50.0/3500.0;

void setup() {
  Serial.begin(115200);

  tft.init();
  tft.setRotation(1);

}

void loop() {

  tft.fillScreen(TFT_BLACK);
  tft.setCursor(0, 0, 1);
  tft.setTextColor(TFT_WHITE);
  tft.setTextSize(4);


  sensorValue[0] = analogRead(sensorPin[0]); //4
  sensorValue[1] = analogRead(sensorPin[1]); //3
  sensorValue[2] = analogRead(sensorPin[2]); //1c:\Users\pesce\Documenti\GitHub\IELET2920\bachelor_esp_kalman\src\main.cpp
  sensorValue[3] = analogRead(sensorPin[3]); //2

  Serial.print(sensorValue[0]*SCALING);
  Serial.print(",");
  Serial.print(sensorValue[1]*SCALING);
  Serial.print(",");
  Serial.print(sensorValue[3]*SCALING);
  Serial.print(",");
  Serial.print(sensorValue[2]*SCALING);
  Serial.print("\n");

  //Serial.println(sensorValue[1]);
  //Serial.println(sensorValue[2]);
  //Serial.println(sensorValue[3]);

  //tft.println(sensorValue[0]);
  //tft.println(sensorValue[1]);
  //tft.println(sensorValue[2]);
  //tft.println(sensorValue[3]);
  delay(200);

}
