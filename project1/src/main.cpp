#include <Adafruit_GFX.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_SSD1306.h>

#include <Wire.h>
#include <DHT.h>
#include <MPU6050.h>

#include <avr/io.h>
#include <util/delay.h>

// Define OLED display size.
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

#define dhtPin 19
#define mq2Pin A0
#define dhtType DHT22

#define buzzerPin 10
#define redLedPin 9
#define greenLedPin 8

#define redRGBPin 6
#define greenRGBPin 5
#define blueRGBPin 3

#define G_FORCE_THRESHOLD 1.0
#define GAS_LEVEL_THRESHOLD 850

#define ON HIGH
#define OFF LOW

// Addresses for I2C
#define SAMPLE_RATE_DIVIDER_REGISTER 0x19
#define FILTER_CONFIG_REGISTER 0x1A
#define GYROSCOPE_SENSIVITY_CONFIG_REGISTER 0x1B
#define ACCELEROMETER_SENSIVITY_CONFIG_REGISTER 0x1C

#define ACCELEROMETER_X_AXIS_HIGH_BYTE_REGISTER 0x3B
#define GYROSCOPE_X_AXIS_HIGH_BYTE_REGISTER 0x43
#define MPU6050_ADDRESS 0x68
#define POWER_MANAGEMENT_REGISTER 0x6B

DHT dht(dhtPin, dhtType);

// We are making this definition since we are connecting it with using I2C:
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// Declare battery level
int battery = 100;

void initI2C() {
    TWSR = 0x00;
    TWBR = 0x77;
    TWCR = (1 << TWEN);
}

void startI2C() {
    TWCR = (1 << TWSTA) | (1 << TWEN) | (1 << TWINT);
    while (!(TWCR & (1 << TWINT)));
}

void stopI2C() {
    TWCR = (1 << TWSTO) | (1 << TWEN) | (1 << TWINT);
    while (TWCR & (1 << TWSTO));
}

void writeI2C(uint8_t data) {
    TWDR = data;
    TWCR = (1 << TWEN) | (1 << TWINT);
    while (!(TWCR & (1 << TWINT)));
}

uint8_t readI2C() {
    TWCR = (1 << TWEN) | (1 << TWINT);
    while (!(TWCR & (1 << TWINT)));
    return TWDR;
}

void writeMPU6050(uint8_t reg, uint8_t data) {
  startI2C();
  writeI2C(MPU6050_ADDRESS << 1);
  writeI2C(reg);
  writeI2C(data);
  stopI2C();
}

uint8_t readMPU6050(uint8_t reg) {
    uint8_t data;
    startI2C();
    writeI2C(MPU6050_ADDRESS << 1);
    writeI2C(reg);
    startI2C();
    writeI2C((MPU6050_ADDRESS << 1) | 0x01);
    data = readI2C();
    stopI2C();
    return data;
}

// MPU6050 functions are inspired from the project report sample provided in the website
void initMPU6050() {
    writeMPU6050(POWER_MANAGEMENT_REGISTER, 0x00);
    writeMPU6050(SAMPLE_RATE_DIVIDER_REGISTER, 0x07);
    writeMPU6050(FILTER_CONFIG_REGISTER, 0x00);
    writeMPU6050(GYROSCOPE_SENSIVITY_CONFIG_REGISTER, 0x18);
    writeMPU6050(ACCELEROMETER_SENSIVITY_CONFIG_REGISTER, 0x00);
}

void readAcceMPU6050(int16_t *ax, int16_t *ay, int16_t *az) {
    *ax = (readMPU6050(ACCELEROMETER_X_AXIS_HIGH_BYTE_REGISTER) << 8) | readMPU6050(ACCELEROMETER_X_AXIS_HIGH_BYTE_REGISTER + 1);
    *ay = (readMPU6050(ACCELEROMETER_X_AXIS_HIGH_BYTE_REGISTER + 2) << 8) | readMPU6050(ACCELEROMETER_X_AXIS_HIGH_BYTE_REGISTER + 3);
    *az = (readMPU6050(ACCELEROMETER_X_AXIS_HIGH_BYTE_REGISTER + 4) << 8) | readMPU6050(ACCELEROMETER_X_AXIS_HIGH_BYTE_REGISTER + 5);
}

void readGyroMPU6050(int16_t *gx, int16_t *gy, int16_t *gz) {
    *gx = (readMPU6050(GYROSCOPE_X_AXIS_HIGH_BYTE_REGISTER) << 8) | readMPU6050(GYROSCOPE_X_AXIS_HIGH_BYTE_REGISTER + 1);
    *gy = (readMPU6050(GYROSCOPE_X_AXIS_HIGH_BYTE_REGISTER + 2) << 8) | readMPU6050(GYROSCOPE_X_AXIS_HIGH_BYTE_REGISTER + 3);
    *gz = (readMPU6050(GYROSCOPE_X_AXIS_HIGH_BYTE_REGISTER + 4) << 8) | readMPU6050(GYROSCOPE_X_AXIS_HIGH_BYTE_REGISTER + 5);
}

// Convert the raw acceleration value into the g force
float convert_to_g(int16_t raw_value) {
    return raw_value / 16384.0;
}

void playBuzzer(uint16_t frequency, uint16_t duration_ms) {
    uint32_t period_us = 1000000UL / frequency;
    uint32_t half_period_us = period_us / 2;
    uint32_t num_cycles = (duration_ms * 1000UL) / period_us;

    for (uint32_t i = 0; i < num_cycles; i++) {
        PORTB |= (1 << PB4);  // 10th pin HIGH
        _delay_ms(half_period_us);
        PORTB &= ~(1 << PB4); // 10th pin LOW
        _delay_ms(half_period_us);
    }
}

void buzzerOn() {
  tone(buzzerPin, 100, 500); // Play a 100Hz tone for 500ms
  _delay_ms(100);
}

void buzzerOff() {
  noTone(buzzerPin);
  _delay_ms(100);
}

void playAlertTone() {
  buzzerOff(); // Mute it first, to prevent a possible collision
  buzzerOn();
  _delay_ms(100);
}

void initRedLed() {
  DDRH |= (1 << DDH6);
}

void initGreenLed() {
  DDRH |= (1 << DDH5);
}

void turnOffRedLed() {
  PORTH &= ~(1 << PORTH6); 
}

void turnOffGreenLed() {
  PORTH &= ~(1 << PORTH5); 
}

void turnOnRedLed() {
  turnOffGreenLed();
  PORTH |= (1 << PORTH6); 
  _delay_ms(100);
}

void turnOnGreenLed() {
  turnOffRedLed();
  PORTH |= (1 << PORTH5);
  _delay_ms(100);
}

void turnOffRGB() {
  DDRH &= ~(1 << DDH3); // Red
  DDRE &= ~(1 << DDE3); // Green
  DDRE &= ~(1 << DDE5); // Blue
}

void turnOffSSD1336() {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.display();
}

void turnOnSSD1336() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
}

void displaySSD1336(int gas, float celcius, float humidity, bool emergencySituation) {
  float fahrenheit = celcius * (9.0 / 5.0) + 32; // Calculate fahrenheit, using celcius
  turnOnSSD1336();
  display.print(F("Gas Level= "));
  display.println(gas);

  display.print(F("Celcius= "));
  display.print(celcius);
  display.println("'C");

  display.print(F("Fahrenheit= "));
  display.print(fahrenheit);
  display.println("'F");

  display.print(F("Humidity= "));
  display.print(humidity);
  display.println("%");

  display.print(F("Gas Status= "));
  if (gas >= 210 && gas < 370) {
    display.println("Safe");
  }
  if (gas >= 370 && gas < 530) {
    display.println("Mild");
  } 
  if (gas >= 530 && gas < 690) {
    display.println("Moderate");
  }
  if (gas >= 690 && gas < 850) {
    display.println("Harsh");
  } 
  if (gas >= 850 && gas <= 1010) {
    if (gas >= 850 && gas < 930) display.println("Severe");
    else display.println("Mortal");
  }

  display.print(F("Battery= "));
  display.print(battery);
  display.println("%");
  display.println(" ");
  
  if (emergencySituation == true) {
    display.println("Emergency Alert!");
  }
  display.display();
}

void initRGB() {
  DDRH |= (1 << DDH3); // Red
  DDRE |= (1 << DDE3); // Green
  DDRE |= (1 << DDE5); // Blue
}

void initRedRGB() {
  DDRH |= (1 << DDH3);
  TCCR4A |= (1 << COM4A1) | (1 << WGM40);
  TCCR4B |= (1 << WGM42) | (1 << CS41) | (1 << CS40);
}

void initGreenRGB() {
  DDRE |= (1 << DDE3);
  TCCR3A |= (1 << COM3A1) | (1 << WGM30);
  TCCR3B |= (1 << WGM32) | (1 << CS31) | (1 << CS30);
}

void initBlueRGB() {
  DDRE |= (1 << DDE5);
  TCCR3A |= (1 << COM3C1) | (1 << WGM30);
  TCCR3B |= (1 << WGM32) | (1 << CS31) | (1 << CS30);
}

void initMQ2() {
  DDRF |= (1 << DDF0);
}

void turnOffMQ2() {
  DDRF &= ~(1 << DDF0);
}

int readGasLevel() { // 0 → A0, 1 → A1, 2 → A2, etc.
  ADMUX = (1 << REFS0) | (0); // AVCC reference for the A0 pin (We used AVCC as the reference voltage)
  ADCSRA |= (1 << ADEN); // Enable ADC
  ADCSRA |= (1 << ADSC); // Start transformation

  while (ADCSRA & (1 << ADSC)); // Wait until the transformation ends

  int gas = ADC;
  return gas;
}

void turnOffSystem() {
  turnOffSSD1336();
  turnOffRedLed();
  turnOffGreenLed();
  turnOffRGB();
  turnOffMQ2();
}

/* Calculate the RGB code of the RGB led, it will be used to determine the color of this led. In safe situations, the color will be greenish. But in dangerous situations, the color will be reddish. In intermediate 
scenarios, it will be orangish-yellowish which is the mixture of the red and green. The color depends on the gas level (power of red is right proportional to the gas level, power of green is inverse proportional) */
void calculateRGB(int gas) {
    int adjustedGas = gas;
    int minGas = 210;
    int maxGas = 1010;

    // Calculate the ratio for the RGB value (it will be a value between 0 and 1)
    float ratio = constrain((float)(adjustedGas - minGas) / (maxGas - minGas), 0.0, 1.0);

    // RGB calculation (for red and green, since blue will always be 0)
    int red = (int)(255 * ratio);
    int green = (int)(255 * (1 - ratio));
    int blue = 0;

    /* Necessary incrementation, neither red or green can be zero for the system to work properly. Because when either green or red is 0, the RGB led shows yellow color in highest and lowest levels of the 
    gas level. This increment fixed that. Minimum value accepted for red and green is 1, instead of 0 */
    if (red == 0) red++;
    if (green == 0) green++;

    // Turn on the RGB ports, depending on the level
    OCR4A = red;    // analogWrite(redRGBPin, red);
    OCR3A = green; // analogWrite(greenRGBPin, green);
    OCR3C = blue; // analogWrite(blueRGBPin, blue);
}

void initializeSerialCommunication() {
  Wire.begin();
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) { // 0x3C == Address of the OLED
      Serial.println(F("SSD1336 screen is not found! Please try again later..."));
      for(;;); // Enter the infinite loop, since there are no screen yet.
  }
}

void setup() {
  Serial.begin(9600);
  dht.begin();

  /// -- Input Pins --
  initI2C();
  initMQ2();
  initMPU6050();

  /// -- Output Pins --
  // Leds (RGB)
  initRedRGB();
  initGreenRGB();
  initBlueRGB();

  //  Leds
  initRedLed();
  initGreenLed();

  // Initialize serial communication
  initializeSerialCommunication();

  // Turn on the SSD1336 window
  display.display();

  // Set a delay for long time for showing to opening screen of the SSD1336 Screen
  _delay_ms(3000);
}

void loop() {
  bool emergencySituation = false;
  int16_t ax, ay, az, gx, gy, gz;
  float g_ax, g_ay, g_az;

  while (battery > 0) { 
    // DHT sensor uses a special library for measuring humidity and temperature
    float humidity = dht.readHumidity();
    float temperature = dht.readTemperature();

    // MQ2 sensor uses I2C for measuring gas level
    int gas = readGasLevel();              
    
    // Accelerometer and Gyroscope. Instead of using mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz); I used these:
    readAcceMPU6050(&ax, &ay, &az);
    readGyroMPU6050(&gx, &gy, &gz);

    // Convert acceleration units into the G Force
    g_ax = convert_to_g(ax);
    g_ay = convert_to_g(ay);
    g_az = convert_to_g(az);

    // If G Force of acceleration exceedes or if the dangerous gas level exceedes the fixed value, set the situation into emergency mode
    if ((abs(g_ax) > G_FORCE_THRESHOLD || abs(g_ay) > G_FORCE_THRESHOLD || abs(g_az) > G_FORCE_THRESHOLD) || gas > GAS_LEVEL_THRESHOLD) emergencySituation = true;
    else emergencySituation = false;
    
    displaySSD1336(gas, temperature, humidity, emergencySituation);
    calculateRGB(gas);
 
    // Play alarm and turn on the red led in emergency situations, turn on the green led in idle situations
    if (emergencySituation) {
      playAlertTone();
      turnOnRedLed();
    }
    else {
      turnOnGreenLed();
    }
    // Decrease battery level
    static unsigned long lastHourUpdate = 0;
    if (millis() - lastHourUpdate > 1800000) {
      battery -= 10;
      if (battery < 10) battery = 0;
      lastHourUpdate = millis();
    }
  } 
  turnOffSystem();
}