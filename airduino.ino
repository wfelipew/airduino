// Black -> rear
// Red -> front
// Receiver -> left
// screen -L /dev/ttyUSB0 38400;  mv screenlog.0 Documents/drone-datalog.csv

/*

##### IMPORTANT FOR MPU6050 WITH DMP ######
TO THIS WORK PROPERLY YOU NEED TO MATCH THE DMP FREQUENCY TO THE OUR PID CALCULATION FREQUENCY (250HZ)
BY DEFAULT THE DMP IS 100Hz. TO FIX THAT YOU NEED MAKE THE FOLLOWING CHANGE ON THE MPU6050_6Axis_MotionApps20.c library:
setRate(4) -> setRate(3)
#define MPU6050_DMP_FIFO_RATE_DIVISOR 0x01 -> #define MPU6050_DMP_FIFO_RATE_DIVISOR 0x00
###########################################

######## IMPORTANT FOR LSM6DS3 ############
TO THIS WORK PROPERLY YOU NEED DISABLE THE wire.begin() AND COMMENT OUT THE ERROR CHECK
ReturnError = IMU_HW_ERROR; -> // returnError = IMU_HW_ERROR;
Wire.begin(); -> // Wire.begin();
###########################################

######## IMPORTANT FOR DSHOT ##############
The DShotRMT lib set the RMT_TX_BUFFER_SYMBOLS = 64; which is the total buffer memory
availabe on some EPS32 versions but not on the Arduino Nano ESP32 so it should be reduced
to 48. Set the RMT_TX_BUFFER_SYMBOLS = 48 on the "dshot_definitions.h".
If not set, only 2 motor will work.
###########################################

############### FOR BMP581 ################
Replace the pow() with powf() on the adafruit lib to increase the performance
###########################################

TO BE Tested (test it also inverting the begin order to the front engine):
1. revert it back to 64
2. flash it
3. turn ardunio off de usb cable
4. turn it on with the batterry
5. arm check and check the motors (only 2 should work) 
6. plug usb
7. set buffer to 48
8. flash it
9. arm check if the issue happens

*/

#define MPU6050_BOARD 0
#define LSM6DS3_BOARD 1
#define ISM330DHCX_BOARD 3

#define BARO_BMP388 0
#define BARO_BMP390 1
#define BARO_BMP581 3

#define RC_PWM 0
#define RC_ELRS 1

#define RC_TYPE RC_ELRS

#define PROTOCOL_I2C 0
#define PROTOCOL_SPI 1

// #define BARO_BOARD BARO_BMP581
#define BARO_BOARD BARO_BMP581
#define BARO_PROTOCOL PROTOCOL_SPI 
#define ESC_PROTOCOL_DSHOT 1

// #define BARO_DISABLED 1



#define IMU_BOARD ISM330DHCX_BOARD
#define IMU_PROTOCOL PROTOCOL_SPI 
// #define IMU_BOARD MPU6050_BOARD


#if defined(ARDUINO_NANO_ESP32) || defined(ARDUINO_ARCH_ESP32)
  #if defined(ESC_PROTOCOL_DSHOT)
    #include <DShotRMT.h>
  #else
    #include <ESP32_FastPWM.h>
  #endif
#elif defined(ARDUINO_SAMD_NANO_33_IOT) || defined(ARDUINO_ARCH_SAMD)
  #include <SAMD_PWM.h>
#else
  #error "Unsupported board architecture selected!"
#endif
#if defined(ARDUINO_NANO_ESP32) || defined(ARDUINO_ARCH_ESP32)
  #define SERVOINPUT_DISABLE_PIN_CHECK
#endif




#if RC_TYPE == RC_ELRS
  #include <AlfredoCRSF.h>
  AlfredoCRSF crsf;
#else
  #include <ServoInput.h>
  ServoInputPin<3> rf_throttle;
  ServoInputPin<A1> rf_pitch;
  ServoInputPin<A7> rf_roll;
  ServoInputPin<11> rf_yaw;
  ServoInputPin<13> rf_switch;
#endif
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <SD_MMC.h>
#include <MadgwickAHRS.h>

#if IMU_BOARD == MPU6050_BOARD
  #include "I2Cdev.h"
  #include "MPU6050.h"
  MPU6050 mpu;
#elif IMU_BOARD == LSM6DS3_BOARD
  #include "SparkFunLSM6DS3.h"
  LSM6DS3 myIMU(I2C_MODE, 0x6A);
#elif IMU_BOARD == ISM330DHCX_BOARD
  #include "SparkFun_ISM330DHCX.h"
  #if IMU_PROTOCOL == PROTOCOL_I2C
    SparkFun_ISM330DHCX myISM;
  #elif IMU_PROTOCOL == PROTOCOL_SPI
    SparkFun_ISM330DHCX_SPI myISM;
  #endif

#endif

#define RAD_TO_DEG_MULT 57.295779513f 

#define SEALEVELPRESSURE_HPA (1013.25)

#if BARO_BOARD == BARO_BMP388
  #include <DFRobot_BMP3XX.h>
  DFRobot_BMP388_I2C bmp(&Wire, bmp.eSDOVDD);
#elif BARO_BOARD == BARO_BMP581
  #include <Adafruit_Sensor.h>
  #include "Adafruit_BMP5xx.h"
  Adafruit_BMP5xx bmp; // Create BMP5xx object
  bmp5xx_powermode_t desiredMode = BMP5XX_POWERMODE_NORMAL; // Cache desired power mode
#endif

#if defined(ARDUINO_NANO_ESP32)
void IRAM_ATTR baroISR();
#else
void baroISR();
#endif

bool readBarometer(bool force = false);
/*
Todo list:
- Tune PID parameters
- Detect RC signal lost (DONE)
- Add battery voltage reading and compensation (DONE)
- Add yaw control (DONE)
- ON/OFF switch from RC (DONE)
- Check if there is realiable (async) way to write to the flight data to sdcard
- Check if doable to send telemetry over wifi (DONE with bluetooth HS-05)
- Add barometer to control altitude (IN-PROGRESS)
- Add GPS control
- Add colision sensors
- Calculate the lift force
- Calculate the battery duration estimation

Evaluate list:
- Replace DMP with madgwick (DONE)
- Replace MPU with arduino internal IMU LSM6DS3 (DONE)
- Replace LSM6DS3 with ISM330DHCX_BOARD (DONE)
*/

// #define DEBUG_MODE true
// #define PRINT_PARAMETERS true
// #define TEST_ENGINES true
#define COLLECT_METRICS true



#define GYRO_RATE 2000

#if GYRO_RATE == 500
  #define GYRO_DIVISOR 65.5f
#elif GYRO_RATE == 2000
  // #define GYRO_DIVISOR 16.4f
  #define GYRO_DIVISOR 14.286f
#endif


#define MPU6050_ADDRESS 0x68
#define BARO_INT_PIN 2 //MPU6050 Interrupt pin

#define pinESC1 D12 //leftRear
#define pinESC2 A0 //rightRear
#define pinESC3 D11 //leftFront
#define pinESC4 A1 //rightFront

#define pinButton 3
#define pinBattery A4
#define pinBatteryLED B0

#define testSpeed 0

#define PID_ANGLE_AMP 3
#define PID_MIN_SPEED_THRESHOLD 1100
#define PID_TAKEOFF_THRESHOLD 1100
#define MAX_RATE_SETPOINT_DPS 164

#define LOOP_TIME 2000 //US
#define LOOP_TIME_S (LOOP_TIME / 1000000.0f)
#define LOOP_FREQUENCY 1000000.0f/LOOP_TIME
#define LOOP_TIME_PID_RATE_SCALE (LOOP_TIME / 4000.0f)   // 1.0 at 250 Hz, the initial tune

#define SPEED_LIMIT_RAW 1800
#define SPEED_MAX_OUTPUT 1900
#define SPEED_MIN_OUTPUT 1010

#define LEVEL_FILTER_ALPHA 0.05f
#define LEVEL_GAIN_PITCH 3.0f
#define LEVEL_GAIN_ROLL  3.0f

#define PID_P_GAIN_PITCH 1.2f //1.1f //1.3
#define PID_I_GAIN_PITCH (0.04f * LOOP_TIME_PID_RATE_SCALE)//0.004
#define PID_D_GAIN_PITCH (14.0f / LOOP_TIME_PID_RATE_SCALE) //10.0f//16

#define PID_P_GAIN_ROLL 1.2f //0.8
#define PID_I_GAIN_ROLL (0.04f * LOOP_TIME_PID_RATE_SCALE) //0.004 // 0.002 was ok with bad esc
#define PID_D_GAIN_ROLL (14.0f / LOOP_TIME_PID_RATE_SCALE) //15 8 12

#define PID_P_GAIN_YAW 4 // 1
#define PID_I_GAIN_YAW (0.01f * LOOP_TIME_PID_RATE_SCALE) //0.02//0.002//0.02
#define PID_D_GAIN_YAW 0

#define PID_P_GAIN_ALT 2

#define PID_P_GAIN_ALT_VEL 50.0f  
#define PID_I_GAIN_ALT_VEL 10.0f   
#define PID_D_GAIN_ALT_VEL 0.1f


#define PID_I_MAX 400 //150
#define PID_I_YAW_MAX 150 //150
#define PID_YAW_MAX 250 //150

#define REFERENCE_VOLTAGE  3.3f  // Nano 33 IoT logic level
#define BATTERY_R1  10000.0f
#define BATTERY_R2  2000.0f

#define RC_MISSING_THRESHOLD 50

#define STATE_OFF 0
#define STATE_STARTING 1
#define STATE_ON 2

#define SEALEVELPRESSURE_HPA 1013.25f
// #define SEALEVELPRESSURE_PA 101325.0f


Madgwick filter;

void dshotTask(void*);

#if defined(ARDUINO_NANO_ESP32) || defined(ARDUINO_ARCH_ESP32)
  #if defined(ESC_PROTOCOL_DSHOT)
    // Define the GPIO pin connected to the motor ESC
    const gpio_num_t ESC1_PIN = (gpio_num_t)digitalPinToGPIONumber(pinESC1);
    const gpio_num_t ESC2_PIN = (gpio_num_t)digitalPinToGPIONumber(pinESC2);
    const gpio_num_t ESC3_PIN = (gpio_num_t)digitalPinToGPIONumber(pinESC3);
    const gpio_num_t ESC4_PIN = (gpio_num_t)digitalPinToGPIONumber(pinESC4);
    DShotRMT esc1(ESC1_PIN, DSHOT300, false);
    DShotRMT esc2(ESC2_PIN, DSHOT300, false);
    DShotRMT esc3(ESC3_PIN, DSHOT300, false);
    DShotRMT esc4(ESC4_PIN, DSHOT300, false);
    volatile uint16_t escThrottle[4] = {0, 0, 0, 0};   // 0 = disarmed, 48..2047 = throttle

    void dshotTask(void*) {
      for (;;) {
        esc1.sendThrottle(escThrottle[0]);
        esc2.sendThrottle(escThrottle[1]);
        esc3.sendThrottle(escThrottle[2]);
        esc4.sendThrottle(escThrottle[3]);
        // vTaskDelay(1);            // ~1 kHz with the default 1000 Hz tick
        vTaskDelay(2);            // ~1 kHz with the default 1000 Hz tick
      }
    }

  #else
    ESP32_FAST_PWM* esc1;
    ESP32_FAST_PWM* esc2;
    ESP32_FAST_PWM* esc3;
    ESP32_FAST_PWM* esc4;
    float frequency = 250.0f;
    int resolution = 12; // 12-bit (0-4095 steps)

    float usToDuty(uint32_t microSeconds) {
      // Example: If your SAMD code used raw percentage (0.0 to 100.0)
      // 1000us at 250Hz is 25.0%, 2000us is 50.0%
      return (microSeconds / 4000.0f) * 100.0f;
    }
  #endif
  
  #define SPI_SCK  D4
  #define SPI_MISO D6
  #define SPI_MOSI D5

  #define SPI_IMU_CS D7
  #define SPI_BARO_CS D8

  #define SDMMC_CLK  D13     // breakout SCK
  #define SDMMC_CMD  D10    // breakout MOSI
  #define SDMMC_D0   D9    // breakout MISO
#elif defined(ARDUINO_SAMD_NANO_33_IOT) || defined(ARDUINO_ARCH_SAMD)
  SAMD_PWM* esc1;
  SAMD_PWM* esc2;
  SAMD_PWM* esc3;
  SAMD_PWM* esc4;
#endif




const int SDA_PIN = A5; 
const int SCL_PIN = A5;

int rc_missing_count = 0;
int stick_arm_count = 0;
int toogleSwitchRaw = 1000;

uint8_t  acceptedBand = 0, candidateBand = 0, stableCount = 0;
int      pMin = 0, pMax = 0;
uint32_t lastSwitchTick = 0;

int engineSpeed = 1000;
int rfThrottle = 1000;
int rfThrottle_raw = 1000;
int previous_rfThrottle_raw = 1000;
int master_state = STATE_OFF;
bool alt_hold_mode = true, previous_alt_hold_mode = true;
bool gyroCalibrationDone = false;

bool toogle_on = false;
bool toogle_altitude_hold = false;

float current_altitude = 0, previous_altitude = 0, filtered_altitude = 0, ground_altitude=0, filtered_a_up_g = 0, raw_pressure =0, home_altitude=0, bias=0;
float temperature;
float current_vertical_speed = 0, target_vertical_speed = 0;
float altitude_setpoint = 0, altitude_error=0, altitude_vel_setpoint=0;
unsigned long last_baro_read = 0, last_altitude_estimate =0;
volatile bool baroDataReady;
bool baroDataReadDone = false;

// Complementary filter state: fuses integrated accel with the noisy barometer
float vvel_estimate = 0;   // fused vertical velocity, m/s (+ = up), replaces raw baro derivative
float alt_estimate  = 0;   // fused altitude, m
#define ALT_FUSION_KB 0.5//0.05f
#define ALT_FUSION_KP 0.12//0.3f  // 0-1, how hard each new baro sample pulls the altitude estimate
#define ALT_FUSION_KV 12//0.005f  // how hard each new baro sample pulls the velocity estimate - tune on the bench
// #define ALT_FUSION_KV 0.03f 
float alt_vel_error = 0, alt_vel_error_previous = 0;
float pid_p_alt = 0, pid_i_alt = 1100, pid_d_alt = 0;
float refG = 1.0f;

int batteryADCRaw = 0;
float batteryADC = 0;
float batteryVin = 0;
float batteryVinRaw = 0;

// MPU control/status vars
bool dmpReady = false;  // set true if DMP init was successful
// uint8_t mpuIntStatus;   // holds actual interrupt status byte from MPU
uint8_t devStatus;      // return status after each device operation (0 = success, !0 = error)
uint16_t packetSize;    // expected DMP packet size (default is 42 bytes)
uint16_t fifoCount;     // count of all bytes currently in FIFO
uint8_t fifoBuffer[64]; // FIFO storage buffer

// orientation/motion vars
float gx_dps, gy_dps, gz_dps, ax_gf, ay_gf, az_gf;

int16_t last_ax_raw, last_ay_raw, last_az_raw;
int16_t frozen_counter = 0;

// Angle variables
float angle_pitch, angle_roll, angle_yaw;
float ypr[3];           // [yaw, pitch, roll]   yaw/pitch/roll container and gravity vector
int16_t gyro[3];        // [yaw, pitch, roll]
float gyro_filtered[3];  //
float gyro_offset[3];
int16_t gyro_internal_offset[3];
float accel_offset[3];

uint16_t telemetry_counter = 0;
uint8_t log_counter = 0;
bool telemetry_enabled = true;

struct log {
  float gyro_pitch;
  float gyro_roll;
  float gyro_yaw;
  float angle_pitch;
  float angle_roll;
  float angle_yaw;
  int rc_engine_speed;
  float rc_pitch;
  float rc_roll;
  float rc_yaw;
  float error_pitch;
  float error_roll;
  float error_yaw;
  float i_pitch;
  float i_roll;
  float i_yaw;
  int leftRear;
  int rightRear;
  int leftFront;
  int rightFront;
  float batteryVin;
  bool rcLost;
  int master_state;
  float altitude;
  float ground_altitude;
  float vertical_speed;
  float raw_pressure;
  int toogleSwitch;
  float rc_vspeed_raw;
  float a_net;
  float alt_estimate;
  float altitude_setpoint;
  float altitude_vel_setpoint;
  float rc_vspeed_filtered;
  float altitude_raw;
  float bias;
  bool toogle_altitude_hold;
  float temperature;
} flightLog;

// Timers
unsigned long loop_timer;
unsigned long log_timer;
volatile unsigned long baro_isr_micros;
unsigned long lastGoodPacket = 0;

// Status
volatile bool mpuInterrupt = false;     // indicates whether MPU interrupt pin has gone high

// Control
float pitchAngle = 0, rollAngle=0, yawAngle=0, altitudeStick=0;
float pitch_level_adjust = 0, roll_level_adjust = 0, yaw_level_adjust = 0;
long pitchAngle_raw = 0, rollAngle_raw = 0, yawAngle_raw = 0, toogleMode_raw=0;
float rc_vspeed_raw=0, previous_rc_vspeed_raw=0,rc_vspeed_filtered=0;
long previous_pitchAngle_raw = 0, previous_rollAngle_raw = 0, previous_yawAngle_raw = 0 ;


// PID
float pid_p_roll, pid_i_roll, pid_d_roll, pid_roll_output, roll_error, roll_error_previous;
float pid_p_yaw, pid_i_yaw, pid_d_yaw, pid_yaw_output, yaw_error, yaw_error_previous;
float pid_p_pitch, pid_i_pitch, pid_d_pitch, pid_pitch_output, pitch_error, pitch_error_previous, pitch_gyro_desired, roll_gyro_desired, yaw_gyro_desired;
float pid_max = 400; //400;

String buf;
char fdr_name[20];

File fdr_file;

#if defined(ARDUINO_NANO_ESP32) || defined(ARDUINO_ARCH_ESP32)
  // Set the flight data record data queue
  QueueHandle_t logQ;

  // Set the logger task
  void loggerTask(void*){
    static  uint8_t buf[4096];
    size_t n = 0, written;
    int tries = 0;
    
    uint32_t lastFlush = millis();
    decltype(flightLog) rec;
    while(true){
      if (xQueueReceive(logQ,&rec,pdMS_TO_TICKS(5))==pdTRUE){
        if(n+sizeof(rec) > sizeof(buf)){
          written=fdr_file.write(buf,n); //write to the file
          // Serial.printf("Written:%d\n",written);
          if (written == 0) {
            tries++;
            vTaskDelay(pdMS_TO_TICKS(2));
            if (tries == 3) { 
              Serial.printf("REOPEN\n");
              fdr_file.close(); 
              fdr_file = SD_MMC.open(fdr_name, FILE_APPEND); 
              tries=0;
            }
          }
          if (written != n) Serial.printf("write fail w=%d errno=%d\n", (int)written, errno);
          n=0; //reset buffer position
        }
        memcpy(buf+n,&rec,sizeof(rec)); //Append record to the buffer
        n+= sizeof(rec); //Increment the position   
      }
      //Flush the file every 1s
      if (millis() - lastFlush > 1000 ){
        fdr_file.flush();
        lastFlush = millis();
      }
    }
  }
#endif


void setup() {
  // Serial.begin(230400);
  // delay(2000);
  // delay(2000);
  #if defined(ARDUINO_NANO_ESP32) || defined(ARDUINO_ARCH_ESP32)
    #if defined(ESC_PROTOCOL_DSHOT)
    
    // Serial.println("Starting ESC Dshot");
    auto r1 = esc1.begin(); Serial.println(r1.success ? "esc1 ok" : "esc1 FAIL");
    auto r2 = esc2.begin(); Serial.println(r2.success ? "esc2 ok" : "esc2 FAIL");
    auto r3 = esc3.begin(); Serial.println(r3.success ? "esc3 ok" : "esc3 FAIL");
    auto r4 = esc4.begin(); Serial.println(r4.success ? "esc4 ok" : "esc4 FAIL");
    // xTaskCreatePinnedToCore(dshotTask, "dshot", 4096, NULL, 3, NULL, 0);
    esc1.sendThrottle(0);
    esc2.sendThrottle(0);
    esc3.sendThrottle(0);
    esc4.sendThrottle(0);

    pinMode(LED_RED, OUTPUT);
    pinMode(LED_GREEN, OUTPUT);
    pinMode(LED_BLUE, OUTPUT);

    digitalWrite(LED_RED, HIGH);
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_BLUE, HIGH);

    #else
      esc1 = new ESP32_FAST_PWM(pinESC1, frequency, 0.0f, 0, resolution);
      if (esc1) esc1->setPWM_DCPercentage_manual(pinESC1, usToDuty(1000));
      
      esc2 = new ESP32_FAST_PWM(pinESC2, frequency, 0.0f, 1, resolution);
      if (esc2) esc2->setPWM_DCPercentage_manual(pinESC2, usToDuty(1000));

      esc3 = new ESP32_FAST_PWM(pinESC3, frequency, 0.0f, 2, resolution);
      if (esc3) esc3->setPWM_DCPercentage_manual(pinESC3, usToDuty(1000));

      esc4 = new ESP32_FAST_PWM(pinESC4, frequency, 0.0f, 3, resolution);
      if (esc4) esc4->setPWM_DCPercentage_manual(pinESC4, usToDuty(1000));
    #endif

    //Blackbox (FDR) -- Section
    logQ = xQueueCreate(64,sizeof(flightLog));
    xTaskCreatePinnedToCore(loggerTask, "blackbox", 6144, NULL, 1, NULL, 0);
    
    //battery reader task
    xTaskCreatePinnedToCore(batteryTask, "battery", 2048, NULL, 2, NULL, 0);
    
  #elif defined(ARDUINO_SAMD_NANO_33_IOT) || defined(ARDUINO_ARCH_SAMD)
    esc1 = new SAMD_PWM(pinESC1, 250.0f, 25.0f);
    esc2 = new SAMD_PWM(pinESC2, 250.0f, 25.0f);
    esc3 = new SAMD_PWM(pinESC3, 250.0f, 25.0f);
    esc4 = new SAMD_PWM(pinESC4, 250.0f, 25.0f);

    // And then set it the esc to 1000 to arm the engines
    esc1->setPWM(pinESC1,250.0f,1000/40.0f);
    esc2->setPWM(pinESC2,250.0f,1000/40.0f);
    esc3->setPWM(pinESC3,250.0f,1000/40.0f);
    esc4->setPWM(pinESC4,250.0f,1000/40.0f);
  #endif

  #ifdef TEST_ENGINES
    testEngines();
    while(true);
  #endif

  // Attach the servo inputs


  

  // Start serial communication
  Serial.begin(230400);
  // Enale it to get Arduino debug info on serial
  // Serial.setDebugOutput(true);

  // Start HC-05 serial comm
  #if RC_TYPE == RC_ELRS
    // Serial1.setRxBufferSize(1024);
    Serial1.begin(CRSF_BAUDRATE, SERIAL_8N1, A2, A3);
    crsf.begin(Serial1);
    xTaskCreatePinnedToCore(crsfTask, "crsf", 4096, NULL, 3, NULL, 0);  // priority 3 > logger's 1
  #else
    rf_throttle.attach();
    rf_pitch.attach();
    rf_roll.attach();
    rf_yaw.attach();
    rf_switch.attach();
    #if defined(ARDUINO_NANO_ESP32) || defined(ARDUINO_ARCH_ESP32)
      Serial1.begin(57600, SERIAL_8N1, D0, D1);
    #else
      Serial1.begin(57600);
    #endif
  #endif
  // Serial1.begin(9600);
  // delay(8000);
  Serial.println("Starting setup");

  // Battery stuff
  analogReadResolution(12);
  batteryADC = (float)analogRead(pinBattery);
  // pinMode(pinBatteryLED, OUTPUT);
  

  // Start I2C communication
  Wire.begin();
  // Wire.setClock(400000);
  Wire.setClock(1000000);
  // Wire.setWireTimeout(3000, true); //Only available on AVR based arduino

  // Setup SPI
  pinMode(SPI_IMU_CS, OUTPUT);
  digitalWrite(SPI_IMU_CS, HIGH);
  pinMode(SPI_BARO_CS, OUTPUT);
  digitalWrite(SPI_BARO_CS, HIGH);
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI,-1);

  Serial.println("Starting setup");
  
  setupBoard();
  setupBarometerBoard();
  delay(5);

  pinMode(BARO_INT_PIN, INPUT);

  // enable Arduino interrupt detection
  Serial.print(F("Enabling interrupt detection (Arduino external interrupt "));
  Serial.print(digitalPinToInterrupt(BARO_INT_PIN));
  Serial.println(F(")..."));
  // attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
  attachInterrupt(
        digitalPinToInterrupt(BARO_INT_PIN),
        baroISR,
        RISING
    );
  
  delay(5);
  
  //Get gyro offset
  int samples_count=2000;
  float samples[3] = {0,0,0};
  for(int i=0; i < samples_count; i++){
      int16_t gx_raw, gy_raw, gz_raw;
      getRotation(&gx_raw, &gy_raw, &gz_raw); // direct register read, independent of the DMP FIFO
        samples[0] += gx_raw;
        samples[1] += gy_raw;
        samples[2] += gz_raw;
        delay(3);
  }

  gyro_offset[0] = samples[0] / samples_count;
  gyro_offset[1] = samples[1] / samples_count;
  gyro_offset[2] = samples[2] / samples_count;

  gyro_filtered[0]=0;
  gyro_filtered[1]=0;
  gyro_filtered[2]=0;

  calibrateGRefOffset();
  // Setup madgwick filter
  filter.begin(LOOP_FREQUENCY);
  
  Serial.print("Starting loop\n");
  Serial.print("\n");



  // Setup SD card
  // SD.h implementation
  // SPI.begin(SD_SCK, SD_MISO, SD_MOSI, A7);
  // if(!SD.begin(A7,SPI,16000000)){
  //   Serial.println(F("SD initialization failed!"));
  //   while(1); // voltar
  // }else{}
  // Serial.println("SD initialization done.");

  
  if (!SD_MMC.setPins(SDMMC_CLK, SDMMC_CMD, SDMMC_D0)) {
    Serial.println("SD_MMC setPins failed");
    while(1);
  }
  // if (!SD_MMC.begin("/sdcard", true, false, 4000)) {
  if (!SD_MMC.begin("/sdcard", true, false)) {
  // if (!SD_MMC.begin("/sdcard", true, false, 20000)) {
    Serial.println("SD_MMC mount failed");
    while(1);
  }

  Serial.printf("Card type %d, size %llu MB\n",
                SD_MMC.cardType(), SD_MMC.cardSize() / (1024ULL * 1024ULL));
  
  int idx = 0;
  do {
    snprintf(fdr_name, sizeof(fdr_name), "/fdr%03d.log", idx++);
  } while (SD_MMC.exists(fdr_name) && idx < 1000);

  if (idx >= 1000) {
    Serial.println(F("No free log slots"));
    while (1);
  }

  //Open flight record file
  fdr_file = SD_MMC.open(fdr_name, FILE_WRITE);
  if(!fdr_file){
    Serial.println(F("FDR File open failed"));
    while(1);
  }

      Serial.printf("Reset reason: %d\n",
                  (int)esp_reset_reason());
}

void loop() {
  buf="";
  processIMUData();
  // readRC();

  if(!isRCSignalLost()){

    // toogleSwitchRaw = rf_switch.getPulse();
    // flightLog.toogleSwitch = toogleSwitchRaw;
    // readToogles();
    alt_hold_mode=toogle_altitude_hold;
    flightLog.toogle_altitude_hold=toogle_altitude_hold;
    
    if(alt_hold_mode && !previous_alt_hold_mode){
      pid_i_alt = constrain(rfThrottle, 1300, 1700);
      // last_baro_read = baro_isr_micros;
      // vvel_estimate = 0;
      // readBarometer(true);
      estimateAltitude();
      rc_vspeed_raw = 0;
      previous_rc_vspeed_raw = 0;
      rc_vspeed_filtered=0;
      altitude_setpoint = alt_estimate;
      
    }
    if(!alt_hold_mode && previous_alt_hold_mode){
      engineSpeed = pid_i_alt;
      previous_rfThrottle_raw = engineSpeed;
      altitude_setpoint = alt_estimate;
    }

    /*TODO wait for 3 valid readings before enter on althold mode on NANO IOT*/
    // if(!previous_alt_hold_mode && baro_pre_readings>=3){
    //   previous_alt_hold_mode=alt_hold_mode;
    // }else(previous_alt_hold_mode){
    //   previous_alt_hold_mode=alt_hold_mode;
    // }
    previous_alt_hold_mode=alt_hold_mode;

    if(alt_hold_mode){
      if(baroDataReadDone){
        // baroDataReadDone=false;

        if(alt_hold_mode && master_state == STATE_ON){
          
          rc_vspeed_raw = ((float)mapCrsfDeadzone(rfThrottle,1,0.3));
          
          if(abs(rc_vspeed_raw - previous_rc_vspeed_raw) > 1.5){
            rc_vspeed_raw=previous_rc_vspeed_raw;
          }
          // rc_vspeed_filtered = (rc_vspeed_filtered*0.8) + (rc_vspeed_raw*0.2);
          rc_vspeed_filtered = rc_vspeed_raw;
          flightLog.rc_vspeed_raw = rc_vspeed_raw;
          flightLog.rc_vspeed_filtered = rc_vspeed_filtered;
          
          //rc_vspeed will control the climb rate
          float climb = rc_vspeed_filtered;
          
          // If absolut climb rate (RC control) out of 0, increase the altitude setpoint (why 0.02)
          if (fabs(climb) > 0.01){
            altitude_setpoint += climb * (0.002f * LOOP_TIME_PID_RATE_SCALE);
          }

          //Dont allow the altitude setpoint to be higher the 1.5m than the current altitue
          altitude_setpoint = constrain(altitude_setpoint, alt_estimate - 1.5f, alt_estimate + 1.5f);
          
          //Altitude error is the diff between the setpoint and current altitude
          altitude_error = altitude_setpoint - alt_estimate;
          
          //Altitude velocity setpoint is the altitude error * P (+climb rate, is it feedforward?)
          altitude_vel_setpoint = (altitude_error *  PID_P_GAIN_ALT)+climb ;
          altitude_vel_setpoint = constrain(altitude_vel_setpoint,-3,3);
          alt_vel_error = altitude_vel_setpoint - current_vertical_speed;
          
          //TODO Set hover throotle
          //TODO Apply tilt compensation
          float tilt_comp = cos(radians(ypr[1])) * cos(radians(ypr[2]));
          tilt_comp = constrain(tilt_comp, 0.8f, 1.0f);


          flightLog.altitude_setpoint = altitude_setpoint;
          flightLog.altitude_vel_setpoint = altitude_vel_setpoint;
          float dt_loop = LOOP_TIME_S;
          pid_p_alt = alt_vel_error * PID_P_GAIN_ALT_VEL;
          pid_i_alt += alt_vel_error * PID_I_GAIN_ALT_VEL * dt_loop;
          pid_i_alt = constrain(pid_i_alt, 1100, 1700);
          pid_d_alt = ((alt_vel_error - alt_vel_error_previous)/dt_loop) * PID_D_GAIN_ALT_VEL;
          alt_vel_error_previous = alt_vel_error;

          engineSpeed = pid_i_alt + pid_p_alt + pid_d_alt;
          float thrust = engineSpeed - 1000;
          float tilt_compensated_engineSpeed = 1000 + thrust / sqrtf(tilt_comp);
          
          engineSpeed = constrain(tilt_compensated_engineSpeed, 1000, 1700);

          previous_rc_vspeed_raw = rc_vspeed_raw;
        }
      }
      
    }else{
      // #if RC_TYPE == RC_ELRS
      // #else
      //   engineSpeed_raw = rf_throttle.getPulse();
      // #endif
      // if(abs(engineSpeed_raw - previous_engineSpeed_raw) > 500){
      //   engineSpeed_raw= previous_engineSpeed_raw;
      // }
      // engineSpeed = (0.8 * engineSpeed) +  (0.2 * engineSpeed_raw);
      engineSpeed = rfThrottle;
    }

    flightLog.rcLost=false;
  }else{
    flightLog.rcLost=true;


    pitchAngle = 0;
    rollAngle = 0;
    yawAngle = 0;

    pitchAngle_raw=0;
    rollAngle_raw=0;
    yawAngle_raw=0;
    rc_vspeed_raw=0;
  
    previous_pitchAngle_raw = 0;
    previous_rollAngle_raw = 0;
    previous_yawAngle_raw = 0;

    pid_i_alt = 1000;
    // last_baro_read =0; 

    // If lost RC in-flight start emergency land
    if(engineSpeed >= 1039) {
      if(rc_missing_count % 2 == 0){
        engineSpeed-=2;
        rfThrottle_raw=engineSpeed;
        previous_rfThrottle_raw=rfThrottle_raw;
      }
    }
  }

  #if !defined(ARDUINO_NANO_ESP32)
    readBatteryVoltage();
    Serial.println("HERE BATTERY");
  #endif

  //Master Switch control
    // Serial.print("Ch1 (Roll): ");      Serial.print(rollAngle_raw);
    // Serial.print(" | Ch2 (Pitch): ");   Serial.print(pitchAngle_raw);
    // Serial.print(" | Ch3 (Throttle): ");Serial.print(engineSpeed_raw);
    // Serial.print(" | Ch4 (Yaw): ");     Serial.print(yawAngle_raw);
    // Serial.print(" | Ch10 (Toogle): ");     Serial.print(toogleMode_raw);
    
  if(master_state==STATE_OFF && engineSpeed<1040 && (MAX_RATE_SETPOINT_DPS - yawAngle ) <= 20 ){
    stick_arm_count++;
    if(stick_arm_count>100){
      master_state=STATE_STARTING;
      stick_arm_count=0;
    }
  }else if(master_state==STATE_STARTING ){
    digitalWrite(LED_BLUE, LOW);
    if(!gyroCalibrationDone)
      calibrateOffset();

    calibrateGroundAltitude();
    calibrateGRefOffset();
    last_baro_read = 0;
    readBarometer(true);
    home_altitude = current_altitude;
    pid_i_pitch = 0;
    pid_i_roll = 0;
    pid_i_yaw = 0;
    pid_i_alt = 1000;
    alt_vel_error = 0;
    alt_vel_error_previous = 0;
    pitchAngle = 0; rollAngle = 0; yawAngle = 0;
    pitchAngle_raw = 0; rollAngle_raw = 0; yawAngle_raw = 0;
    previous_pitchAngle_raw = 0; previous_rollAngle_raw = 0; previous_yawAngle_raw = 0; 
    rc_missing_count = 0;
    alt_estimate = current_altitude;
    vvel_estimate = 0;
    bias = 0;
    filtered_a_up_g = refG;
    last_altitude_estimate = 0;
    
    master_state=STATE_ON;
    digitalWrite(LED_BLUE, HIGH);
    digitalWrite(LED_GREEN, LOW);
  }else if(master_state==STATE_ON && engineSpeed<1040 && (MAX_RATE_SETPOINT_DPS +yawAngle ) <= 20 ){
    stick_arm_count++;
    if(stick_arm_count>100){
      pid_i_alt = 1000;
      master_state=STATE_OFF;
      digitalWrite(LED_GREEN, HIGH);
      stick_arm_count=0;
    }
  }else{
    stick_arm_count = 0;
  }
  
  // Serial.printf("/n%d/n",engineSpeed);
  if( engineSpeed<1040 || master_state==STATE_OFF || master_state==STATE_STARTING ){
    // Serial.println("disabled");
    disableEngines();
  }else{
    // crsf.setFlightMode("ARMED"); 
    // Serial.println("################");
    setAllEnginesSpeed(engineSpeed);
  }

  //Disable readings when not in alt-hold on NANO IOT as it introduce latency on the loop
  #if defined(ARDUINO_NANO_ESP32) || defined(ARDUINO_ARCH_ESP32)
    estimateAltitude();
  #elif defined(ARDUINO_SAMD_NANO_33_IOT) || defined(ARDUINO_ARCH_SAMD)
    if(alt_hold_mode){
      estimateAltitude();
    }
  #endif

  #ifdef COLLECT_METRICS
    flightLog.rc_engine_speed = engineSpeed;
    flightLog.rc_pitch = pitchAngle;
    flightLog.rc_roll = rollAngle;
    flightLog.rc_yaw = yawAngle;
    flightLog.batteryVin = batteryVin;
    flightLog.master_state = master_state;
    flightLog.ground_altitude = filtered_altitude - home_altitude;
  #endif

  #ifdef PRINT_PARAMETERS
    // Serial.print(buf);
    // if(micros() - log_timer > 100000 ){
      if(true ){
      char buffer[300];
      // sprintf(buffer,"%d,%f,%f,%f,%f,%f,%f,%d,%f,%f,%f,%f,%d,%f,%f,%f,%d,%f,%f", flightLog.master_state,
      //                                           flightLog.gyro_pitch,
      //                                           flightLog.gyro_roll,
      //                                           flightLog.gyro_yaw,
      //                                           flightLog.angle_pitch,
      //                                           flightLog.angle_roll,
      //                                           flightLog.angle_yaw,
      //                                           flightLog.rc_engine_speed,
      //                                           flightLog.rc_pitch,
      //                                           flightLog.rc_roll,
      //                                           flightLog.rc_yaw,
      //                                           flightLog.batteryVin,
      //                                           flightLog.rcLost,
      //                                           flightLog.altitude,
      //                                           flightLog.vertical_speed,
      //                                           flightLog.ground_altitude,
      //                                           flightLog.toogleSwitch,
      //                                           flightLog.rc_vspeed_raw,
      //                                           flightLog.a_net);
        // sprintf(buffer,"%d,%f,%f,%f,%f,%f,%f", flightLog.master_state,
        //                                         flightLog.gyro_pitch,
        //                                         flightLog.gyro_roll,
        //                                         flightLog.gyro_yaw,
        //                                         flightLog.angle_pitch,
        //                                         flightLog.angle_roll,
        //                                         flightLog.angle_yaw
        //                                         );                                                
      sprintf(buffer,"%f,%f,%f,%f,%f,%f,%f,%d,%f,%f,%f,%d,%f,%f",
                                                flightLog.altitude_raw,   
                                                flightLog.altitude,
                                                flightLog.alt_estimate,
                                                flightLog.vertical_speed,
                                                flightLog.raw_pressure,
                                                flightLog.a_net,
                                                flightLog.altitude_setpoint,
                                                flightLog.rc_engine_speed,
                                                flightLog.rc_vspeed_raw,
                                                flightLog.rc_vspeed_filtered,
                                                flightLog.bias,
                                                flightLog.toogle_altitude_hold,
                                                flightLog.temperature,
                                                flightLog.batteryVin
                                                );
      Serial.println(buffer);
      log_timer = micros();
    }

  #endif

  #if RC_TYPE == RC_ELRS
    telemetry_counter++;
    if (telemetry_counter >= 25 ) {
        telemetry_counter = 0;
        // xQueueSend(logQ,&flightLog,0);
        sendTelemetry();
    }
  #else
    if (telemetry_enabled){
      telemetry_counter++;
      if (telemetry_counter >= 25 ) {
        telemetry_counter = 0;
        sendTelemetry();
      }
    }
  #endif
  #if defined(ARDUINO_NANO_ESP32) || defined(ARDUINO_ARCH_ESP32)
    if (++log_counter >= 0) {            // 250 Hz / 5 = 50 Hz
      log_counter = 0;
      xQueueSend(logQ,&flightLog,0);
    }
  #endif
    #ifdef DEBUG_MODE
    Serial.print("\nLoop Timer:");
    Serial.print(micros() - loop_timer);
    Serial.print("\n");
  #endif
  while(micros() - loop_timer < LOOP_TIME );                                      //We wait until 4000us are passed. // VOLTAR
  // #ifdef DEBUG_MODE
  //   Serial.print("\nLoop Timer:");
  //   Serial.print(micros() - loop_timer);
  //   Serial.print("\n");
  // #endif
  loop_timer = micros();
  
  // comment out writing to file, as it could impact on the loop frquency
  // fdr_file.println(buf);

}

void disableEngines(){
  #if defined(ARDUINO_NANO_ESP32)
    #if defined(ESC_PROTOCOL_DSHOT)
      escThrottle[0] = 0;
      escThrottle[1] = 0;
      escThrottle[2] = 0;
      escThrottle[3] = 0;
      esc1.sendThrottle(escThrottle[0]);
      esc2.sendThrottle(escThrottle[1]);
      esc3.sendThrottle(escThrottle[2]);
      esc4.sendThrottle(escThrottle[3]);
    #else
      esc1->setPWM_DCPercentage_manual(pinESC1, usToDuty(1000));
      esc2->setPWM_DCPercentage_manual(pinESC2, usToDuty(1000));
      esc3->setPWM_DCPercentage_manual(pinESC3, usToDuty(1000));
      esc4->setPWM_DCPercentage_manual(pinESC4, usToDuty(1000));
    #endif
  #elif defined(ARDUINO_SAMD_NANO_33_IOT)
    esc1->setPWM(pinESC1,250.0f,1000/40.0f);
    esc2->setPWM(pinESC2,250.0f,1000/40.0f);
    esc3->setPWM(pinESC3,250.0f,1000/40.0f);
    esc4->setPWM(pinESC4,250.0f,1000/40.0f);
  #endif
}

void enableEngines(){

}


void setAllEnginesSpeed(int speed){

  int leftRear,rightRear,leftFront,rightFront; 

  if(speed > SPEED_LIMIT_RAW){
    speed = SPEED_LIMIT_RAW;
  }
  
  pitch_gyro_desired = constrain(( pitchAngle - ((ypr[1] * 5.0 ))),-MAX_RATE_SETPOINT_DPS, MAX_RATE_SETPOINT_DPS);
  roll_gyro_desired =  constrain(( rollAngle - ((ypr[2] * 5.0 ))),-MAX_RATE_SETPOINT_DPS, MAX_RATE_SETPOINT_DPS);

  yaw_gyro_desired = yawAngle;

  pitch_error = pitch_gyro_desired - gyro_filtered[1];
  roll_error  = roll_gyro_desired - gyro_filtered[0];
  yaw_error = yaw_gyro_desired - gyro_filtered[2];

  #ifdef COLLECT_METRICS
    flightLog.error_pitch = pitch_error;
    flightLog.error_roll = roll_error;
    flightLog.error_yaw = yaw_error;
  #endif

  if(speed >= PID_MIN_SPEED_THRESHOLD){

    int throttle_headroom = speed - PID_MIN_SPEED_THRESHOLD;

    if (throttle_headroom < 0) {
        throttle_headroom = 0;
    }

    if (throttle_headroom < 400 ){
      pid_max = throttle_headroom;
    }else
    {
      pid_max = 400;
    }
    
    // Calculate  pid_pitch_output 
    pid_p_pitch  = pitch_error * PID_P_GAIN_PITCH;
    if( speed > PID_TAKEOFF_THRESHOLD){
      pid_i_pitch  += pitch_error * PID_I_GAIN_PITCH;
      if (pid_i_pitch > PID_I_MAX) {
          pid_i_pitch = PID_I_MAX;      
      }else if(pid_i_pitch < PID_I_MAX * -1){
          pid_i_pitch = PID_I_MAX * -1;
      }
    }else{
      pid_i_pitch = 0;
    }
    pid_d_pitch  = (pitch_error - pitch_error_previous) * PID_D_GAIN_PITCH;

    pid_pitch_output = pid_p_pitch + pid_i_pitch + pid_d_pitch;
    if (pid_pitch_output > pid_max) {
        pid_pitch_output = pid_max;      
    }else if(pid_pitch_output < pid_max * -1){
        pid_pitch_output = pid_max * -1;    
    }
    pitch_error_previous = pitch_error;

    // Calculate  pid_roll_output  
    pid_p_roll = roll_error * PID_P_GAIN_ROLL;
    if( speed > PID_TAKEOFF_THRESHOLD){
      pid_i_roll += roll_error * PID_I_GAIN_ROLL;
      if (pid_i_roll > PID_I_MAX) {
          pid_i_roll = PID_I_MAX;      
      }else if(pid_i_roll < PID_I_MAX * -1){
          pid_i_roll = PID_I_MAX * -1;
      }
    }else{
      pid_i_roll = 0;
    }       
    pid_d_roll = (roll_error - roll_error_previous) * PID_D_GAIN_ROLL;

    pid_roll_output = pid_p_roll + pid_i_roll + pid_d_roll;

    if (pid_roll_output > pid_max) {
        pid_roll_output = pid_max;      
    }else if(pid_roll_output < pid_max * -1){
        pid_roll_output = pid_max * -1;    
    }

    roll_error_previous = roll_error;

    // Calculate  pid_yaw_output  
    pid_p_yaw = yaw_error * PID_P_GAIN_YAW;
    if( speed > PID_TAKEOFF_THRESHOLD){
      pid_i_yaw += yaw_error * PID_I_GAIN_YAW; 
      if (pid_i_yaw > PID_I_YAW_MAX) {
          pid_i_yaw = PID_I_YAW_MAX;      
      }else if(pid_i_yaw < PID_I_YAW_MAX * -1){
          pid_i_yaw = PID_I_YAW_MAX * -1;
      }
    }else{
      pid_i_yaw = 0;
    }
    pid_d_yaw = (yaw_error - yaw_error_previous) * PID_D_GAIN_YAW;

    pid_yaw_output = pid_p_yaw + pid_i_yaw + pid_d_yaw;
    if (pid_yaw_output > pid_max) {
        pid_yaw_output = pid_max;      
    }else if(pid_yaw_output < pid_max * -1){
        pid_yaw_output = pid_max * -1;    
    }
    yaw_error_previous = yaw_error;
  }

  leftRear = speed +   ((-pid_pitch_output + pid_roll_output - pid_yaw_output));
  rightRear = speed +  ((-pid_pitch_output - pid_roll_output + pid_yaw_output));
  leftFront= speed +   ((pid_pitch_output + pid_roll_output + pid_yaw_output));
  rightFront = speed + ((pid_pitch_output - pid_roll_output - pid_yaw_output));

  // Battery drop compensation
  if (batteryVin < 12.4f && batteryVin > 8.0f) {
    float compensation = (12.4f - batteryVin) / 35.0f;
    leftRear   += leftRear * compensation;
    rightRear  += rightRear * compensation;
    leftFront  += leftFront * compensation;
    rightFront += rightFront * compensation;
  }



  if(leftRear > SPEED_MAX_OUTPUT){
    leftRear = SPEED_MAX_OUTPUT;
  }
  if(rightRear > SPEED_MAX_OUTPUT){
    rightRear = SPEED_MAX_OUTPUT;
  }
  if(leftFront > SPEED_MAX_OUTPUT){
    leftFront = SPEED_MAX_OUTPUT;
  }
  if(rightFront > SPEED_MAX_OUTPUT){
    rightFront = SPEED_MAX_OUTPUT;
  }

  if(leftRear < SPEED_MIN_OUTPUT){
    leftRear = SPEED_MIN_OUTPUT;
  }
  if(rightRear < SPEED_MIN_OUTPUT){
    rightRear = SPEED_MIN_OUTPUT;
  }
  if(leftFront < SPEED_MIN_OUTPUT){
    leftFront = SPEED_MIN_OUTPUT;
  }
  if(rightFront < SPEED_MIN_OUTPUT){
    rightFront = SPEED_MIN_OUTPUT;
  }

  if(speed < PID_MIN_SPEED_THRESHOLD){
    leftRear    = speed;
    rightRear   = speed;
    leftFront   = speed;
    rightFront  = speed;
    pid_i_pitch = 0; //REMOVE IF WRONG
    pid_i_roll = 0;
    pid_i_yaw = 0;
    pitch_error_previous = 0;
    roll_error_previous = 0;
    yaw_error_previous = 0;
  }

  #if defined(ARDUINO_NANO_ESP32)
    #if defined(ESC_PROTOCOL_DSHOT)
      escThrottle[0] = constrain(map(leftRear,1000,2000,48,2047),48, 2047);
      escThrottle[1] = constrain(map(rightRear,1000,2000,48,2047),48, 2047);
      escThrottle[2] = constrain(map(leftFront,1000,2000,48,2047),48, 2047);
      escThrottle[3] = constrain(map(rightFront,1000,2000,48,2047),48, 2047);
      esc1.sendThrottle(escThrottle[0]);
      esc2.sendThrottle(escThrottle[1]);
      esc3.sendThrottle(escThrottle[2]);
      esc4.sendThrottle(escThrottle[3]);
    #else
      //Rear engines
      esc1->setPWM_DCPercentage_manual(pinESC1, usToDuty(leftRear));
      esc2->setPWM_DCPercentage_manual(pinESC2, usToDuty(rightRear));

      //Front engines
      esc3->setPWM_DCPercentage_manual(pinESC3, usToDuty(leftFront));
      esc4->setPWM_DCPercentage_manual(pinESC4, usToDuty(rightFront));
    #endif
  #elif defined(ARDUINO_SAMD_NANO_33_IOT)
    //Rear engines
    esc1->setPWM(pinESC1,250.0f,leftRear/40.0f);
    esc2->setPWM(pinESC2,250.0f,rightRear/40.0f);

    //Front engines
    esc3->setPWM(pinESC3,250.0f,leftFront/40.0f);
    esc4->setPWM(pinESC4,250.0f,rightFront/40.0f);
  #endif

  #ifdef COLLECT_METRICS
    
    flightLog.i_pitch = pid_i_pitch;
    flightLog.i_roll = pid_i_roll;
    flightLog.i_yaw = pid_i_yaw;

    flightLog.leftRear = leftRear;
    flightLog.rightRear = rightRear;
    flightLog.leftFront = leftFront;
    flightLog.rightFront = rightFront;

  #endif
   
}

void dmpDataReady() {
    mpuInterrupt = true;
}

void resetWire(){
  #ifdef DEBUG_MODE
    Serial.println("DMP disabled/stuck, reseting WIRE communication");
  #endif
  Wire.end();
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, OUTPUT);
  digitalWrite(SCL_PIN, HIGH);
  delayMicroseconds(5);

  // If SDA is held low by a slave, pump the clock line to force it to release SDA
  for (int i = 0; i < 9; i++) {
    if (digitalRead(SDA_PIN) == HIGH) {
      break; // Slave released the line, we can stop
    }
    digitalWrite(SCL_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(SCL_PIN, HIGH);
    delayMicroseconds(5);
  }

  // Send a STOP condition manually
  pinMode(SDA_PIN, OUTPUT);
  digitalWrite(SDA_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(SCL_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(SDA_PIN, HIGH); // SDA goes high while SCL is high = STOP
  delayMicroseconds(5);

  Wire.begin();
  Wire.setClock(400000);
}

void setupBarometerBoard(){
  
  #ifdef BARO_DISABLED
    return;
  #endif
  #if BARO_BOARD == BARO_BMP388
    if (bmp.begin()!=ERR_OK) {
      Serial.println("Could not find a valid BMP3 sensor, check wiring!");
      while(1);
    } else {
      Serial.println("BMP3XX Barometer initialized successfully!");
      bool ok = bmp.setSamplingMode(bmp.eNormalPrecision2);

      if(ok){
        Serial.println("BMP Samp Config OK");
      }else{
        Serial.println("BMP Samp Config Failed");
        while(1);
      }
      Serial.println("BMP Samp period");
      Serial.println(bmp.getSamplingPeriodUS());

      bmp.setINTMode(
          bmp.eINTPinPP |
          bmp.eINTPinActiveLevelHigh |
          // bmp.eINTLatchEN |
          bmp.eINTLatchDIS |
          bmp.eIntFWtmDis |
          bmp.eINTFFullDIS |
          bmp.eINTInitialLevelLOW |
          bmp.eINTDataDrdyEN
      );
      // bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);
      // bmp.setPressureOversampling(BMP3_OVERSAMPLING_8X);
      // bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
      // bmp.setOutputDataRate(BMP3_ODR_50_HZ);
    }
  #elif BARO_BOARD == BARO_BMP581
    #if BARO_PROTOCOL == PROTOCOL_I2C
      if (!bmp.begin(BMP5XX_ALTERNATIVE_ADDRESS, &Wire)) {
        Serial.println(F("Could not find a valid BMP5xx sensor, check wiring!"));
        while (1); 
      }
    #elif BARO_PROTOCOL == PROTOCOL_SPI
      while (!bmp.begin(SPI_BARO_CS, &SPI)) {
        Serial.println(F("Could not find a valid BMP5xx sensor, check wiring!"));
        delay(10); 
      }
      // if (!bmp.begin(SPI_BARO_CS, &SPI)) {
      //   Serial.println(F("Could not find a valid BMP5xx sensor, check wiring!"));
      //   while (1); 
      // }
    #endif
    Serial.println(F("BMP5xx found!"));
    Serial.println();

    Serial.println(F("Setting temperature oversampling to 2X..."));
    bmp.setTemperatureOversampling(BMP5XX_OVERSAMPLING_2X);

    Serial.println(F("Setting pressure oversampling to 8X..."));
    // bmp.setPressureOversampling(BMP5XX_OVERSAMPLING_8X);
    bmp.setPressureOversampling(BMP5XX_OVERSAMPLING_16X);

    Serial.println(F("Setting IIR filter to coefficient 3..."));
    bmp.setIIRFilterCoeff(BMP5XX_IIR_FILTER_COEFF_3);

    Serial.println(F("Setting output data rate to 50 Hz..."));
    bmp.setOutputDataRate(BMP5XX_ODR_50_HZ);

    Serial.println(F("Setting power mode to normal..."));
    desiredMode = BMP5XX_POWERMODE_NORMAL;
    bmp.setPowerMode(desiredMode);

    Serial.println(F("Enabling pressure measurement..."));
    bmp.enablePressure(true);
    #if BARO_PROTOCOL == PROTOCOL_I2C
      bmp.configureInterrupt(BMP5XX_INTERRUPT_PULSED, BMP5XX_INTERRUPT_ACTIVE_HIGH, BMP5XX_INTERRUPT_PUSH_PULL, BMP5XX_INTERRUPT_DATA_READY, true);
    #elif BARO_PROTOCOL == PROTOCOL_SPI
      bmp.configureInterrupt(BMP5XX_INTERRUPT_PULSED, BMP5XX_INTERRUPT_ACTIVE_HIGH, BMP5XX_INTERRUPT_PUSH_PULL, BMP5XX_INTERRUPT_DATA_READY, false);
    #endif

  #endif
  calibrateGroundAltitude();
}

void setupBoard()
{
  delay(5000);
  Serial.println("Setup IMU board.");
  #if IMU_BOARD == MPU6050_BOARD
    mpu.setClockSource(MPU6050_CLOCK_PLL_XGYRO);
    mpu.setDLPFMode(MPU6050_DLPF_BW_42);
    #ifdef GYRO_RATE == 2000
      mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_2000);
    #elif GYRO_RATE == 500
      mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_500);
    #endif
    mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_8);
    mpu.setRate(3);
    mpu.setSleepEnabled(false);

    // Calibrate MPU6050
  
    // Calibration Time: generate offsets and calibrate our MPU6050
    // mpu.CalibrateAccel(15);
    // mpu.CalibrateGyro(15);

    // 13:27:08.558 -> ....................	XAccel			YAccel				ZAccel			XGyro			YGyro			ZGyro
    // 13:27:43.732 ->  [-2101,-2100] --> [-35,9]	[-1933,-1932] --> [-2,2]	[1124,1125] --> [16262,16395]	[-56,-55] --> [0,2]	[108,109] --> [-3,2]	[64,65] --> [-8,2]
    // 13:27:45.346 ->  [-2101,-2100] --> [-49,9]	[-1933,-1932] --> [-3,2]	[1124,1125] --> [16191,16395]	[-56,-55] --> [0,2]	[108,109] --> [-4,2]	[64,65] --> [-11,2]
    // 13:28:15.699 -> -------------- done --------------

    // supply your own gyro offsets here, scaled for min sensitivity
    mpu.setXGyroOffset(-56); //-55
    mpu.setYGyroOffset(108); //112
    mpu.setZGyroOffset(64); //63
    mpu.setXAccelOffset(-2101); // -2101
    mpu.setYAccelOffset(-1933); // -1933
    mpu.setZAccelOffset(1124); // 1124
  #elif IMU_BOARD == LSM6DS3_BOARD
    myIMU.settings.accelEnabled = 1;
    myIMU.settings.accelRange = 8;          // Keep your 8g Range
    myIMU.settings.accelSampleRate = 416;   // Keep your 260Hz ODR
    myIMU.settings.accelBandWidth = 50;

    myIMU.settings.gyroEnabled = 1;
    myIMU.settings.gyroRange = GYRO_RATE;        // <-- Sets Gyroscope to +/- 2000 dps range
    myIMU.settings.gyroSampleRate = 416;    // Keep your 260Hz ODR
    myIMU.settings.gyroBandWidth = 50;

    accel_offset[0] = 44; //55;
    accel_offset[1] = 40; //74; 
    accel_offset[2] = 24; //34;

    // Make a SensorSettings object to remember what you wanted to set everyhting to
    SensorSettings settingsIWanted;
    
    int test = myIMU.begin(&settingsIWanted);
    if (test != 0) {
      Serial.println("Device error or not connected.");
      Serial.println(test);
      while (1); 
    }
  #elif IMU_BOARD == ISM330DHCX_BOARD
    #if IMU_PROTOCOL == PROTOCOL_I2C
      if (!myISM.begin(0x6B)) { //
        Serial.println("IMU failed to initialize.");
        while (1);
      }
    #elif IMU_PROTOCOL == PROTOCOL_SPI
      while (!myISM.begin(SPI_IMU_CS)) { //
      // if (!myISM.begin(SPI, SPISettings(4000000, MSBFIRST, SPI_MODE3), SPI_IMU_CS)) {

          Serial.println("IMU failed to initialize. SPI");
          delay(10);
          // while (1);
      }
    #endif

    // 1. Match your 416Hz ODR and 50Hz Cutoff Filter natively
    myISM.deviceReset();
    delay(100);
    
    myISM.setDeviceConfig();
	  myISM.setBlockDataUpdate();

    #if LOOP_TIME == 2000
      myISM.setGyroDataRate(ISM_GY_ODR_833Hz);
      myISM.setAccelDataRate(ISM_XL_ODR_833Hz);
    #elif LOOP_TIME == 4000
      myISM.setGyroDataRate(ISM_GY_ODR_416Hz);
      myISM.setAccelDataRate(ISM_XL_ODR_416Hz);
    #endif

    // Set ranges to scale 
    myISM.setGyroFullScale(ISM_2000dps);
    myISM.setAccelFullScale(ISM_8g);

    // 1. Enable the Gyroscope's low-pass filter (LP1) circuit path
    myISM.setGyroFilterLP1();

    // 2. Select the specific filter bandwidth setting
    // At a 416Hz ODR: ISM_STRONG configures a ~50.7Hz hardware cutoff point
    myISM.setGyroLP1Bandwidth(ISM_STRONG);

    // 3. Optional: Enable the Accelerometer's digital low-pass filter (LP2)
    myISM.setAccelFilterLP2();

    // 4. Set the Accelerometer bandwidth to ODR / 100 (~4.16Hz) to clean motor vibrations
    #if LOOP_TIME == 2000
      myISM.setAccelSlopeFilter(ISM_LP_ODR_DIV_200);
    #elif LOOP_TIME == 4000
      myISM.setAccelSlopeFilter(ISM_LP_ODR_DIV_100); 
    #endif

    accel_offset[0] = 61;//82; //55;
    accel_offset[1] = -336; //-275; //74; 
    accel_offset[2] = 15; //18; //34;

    // if (!ism330dhcx.begin_I2C(0x6B)) {
    //   Serial.println("Failed to find ISM330DHCX chip");
    //   while (1) {
    //     delay(10);
    //   }
    // }
    // Serial.println("ISM330DHCX Found!");

    // ism330dhcx.setAccelRange(LSM6DS_ACCEL_RANGE_2_G);
    // ism330dhcx.setGyroRange(LSM6DS_GYRO_RANGE_2000_DPS);

    // ism330dhcx.setGyroDataRate(LSM6DS_RATE_416_HZ);
    // ism330dhcx.setAccelDataRate(LSM6DS_RATE_416_HZ);

    //check filtering

  #endif

}

void getRotation(int16_t* x, int16_t* y, int16_t* z){
  #if IMU_BOARD == MPU6050_BOARD
    mpu.getRotation(x, y, z);
  #elif IMU_BOARD == LSM6DS3_BOARD
    uint8_t buffer[6];
    // Start at register 0x22 (OUTX_L_G) and read 6 sequential bytes
    myIMU.readRegisterRegion(buffer, 0x22, 6);
    
    // Combine the Low and High bytes using bitwise math (Little Endian format)
    // Gyro data comes first in the memory map
    *x = ((int16_t)buffer[0] | int16_t(buffer[1] << 8));
    *y = (int16_t)buffer[2] | int16_t(buffer[3] << 8);
    *z = (int16_t)buffer[4] | int16_t(buffer[5] << 8);
  #elif IMU_BOARD == ISM330DHCX_BOARD
    sfe_ism_raw_data_t gyroRaw;
    if (myISM.checkStatus()) {
      myISM.getRawGyro(&gyroRaw);
      *x = gyroRaw.xData;
      *y = gyroRaw.yData;
      *z = gyroRaw.zData;
    }
  #endif

}

void getMotion(int16_t* ax, int16_t* ay, int16_t* az, int16_t* gx, int16_t* gy, int16_t* gz){
  #if IMU_BOARD == MPU6050_BOARD
    mpu.getMotion6(ax, ay, az,gx, gy, gz);
  #elif IMU_BOARD == LSM6DS3_BOARD
    uint8_t buffer[12];
    // Start at register 0x22 (OUTX_L_G) and read 12 sequential bytes
    myIMU.readRegisterRegion(buffer, 0x22, 12);
    
    // Combine the Low and High bytes using bitwise math (Little Endian format)
    // Gyro data comes first in the memory map
    *gx = ((int16_t)buffer[0] | int16_t(buffer[1] << 8)); 
    *gy = ((int16_t)buffer[2] | int16_t(buffer[3] << 8));
    *gz = ((int16_t)buffer[4] | int16_t(buffer[5] << 8)); 
    
    // Accelerometer data immediately follows
    *ax = ((int16_t)buffer[6] | int16_t(buffer[7] << 8));
    *ay = ((int16_t)buffer[8] | int16_t(buffer[9] << 8));
    *az = ((int16_t)buffer[10] | int16_t(buffer[11] << 8));
  #elif IMU_BOARD == ISM330DHCX_BOARD
    uint8_t buffer[12];
    // Start at register 0x22 (OUTX_L_G) and read 12 sequential bytes
    myISM.readRegisterRegion(0x22, buffer, 12);
    
    // Combine the Low and High bytes using bitwise math (Little Endian format)
    // Gyro data comes first in the memory map
    // if (myISM.checkStatus()) {
      *gx = ((int16_t)buffer[0] | int16_t(buffer[1] << 8)); 
      *gy = ((int16_t)buffer[2] | int16_t(buffer[3] << 8));
      *gz = ((int16_t)buffer[4] | int16_t(buffer[5] << 8)); 
      
      // Accelerometer data immediately follows
      *ax = ((int16_t)buffer[6] | int16_t(buffer[7] << 8));
      *ay = ((int16_t)buffer[8] | int16_t(buffer[9] << 8));
      *az = ((int16_t)buffer[10] | int16_t(buffer[11] << 8));
    // }

    // sensors_event_t accel, gyro, temp;
    // ism330dhcx.getEvent(&accel, &gyro, &temp);

    // // Gyro data comes first in the memory map
    // Serial.println(gyro.gyro.x);
    // Serial.println(gyro.gyro.y);
    // gx = gyro.gyro.x * RAD_TO_DEG_MULT; 
    // gy = gyro.gyro.y * RAD_TO_DEG_MULT;
    // gz = gyro.gyro.z * RAD_TO_DEG_MULT; 
    
    
    // // Accelerometer data immediately follows
    // *ax = accel.acceleration.x / SENSORS_GRAVITY_STANDARD;
    // *ay = accel.acceleration.y / SENSORS_GRAVITY_STANDARD;
    // *az = accel.acceleration.z / SENSORS_GRAVITY_STANDARD;
  // sfe_ism_raw_data_t accelRaw; 
  // sfe_ism_raw_data_t gyroRaw;  
  // if (myISM.checkStatus()) {  
    
  //   myISM.getRawGyro(&gyroRaw);
  //   myISM.getRawAccel(&accelRaw); 

  //   *ax = accelRaw.xData;
  //   *ay = accelRaw.yData;
  //   *az = accelRaw.zData;

  //   *gx = gyroRaw.xData;
  //   *gy = gyroRaw.yData;
  //   *gz = gyroRaw.zData;

  // }
  #endif
}

void readBatteryVoltage(){
  // Read analog value and smooth 
  #if defined(ARDUINO_NANO_ESP32)
    float mv = (float)analogReadMilliVolts(pinBattery);
    batteryADC = (batteryADC * 0.999f) + (mv * 0.001f);   // keep your smoothing, now on mV
    batteryVinRaw = batteryADC / 1000.0f;   
  #else
    batteryADCRaw = analogRead(pinBattery);
    batteryADC = (batteryADC * 0.999f) + ((float)batteryADCRaw * 0.001f);
    // Convert it analog PIN volts
    batteryVinRaw = (batteryADC / 4095.0) * REFERENCE_VOLTAGE;
  #endif
                 // volts at the pin
  batteryVin = batteryVinRaw * (BATTERY_R1 + BATTERY_R2) / BATTERY_R2;
  if(batteryVin < 10.5f ){ 
    digitalWrite(LED_RED, LOW);
    // digitalWrite(LED_GREEN, HIGH);
    // digitalWrite(LED_BLUE, HIGH);
  }else{
    digitalWrite(LED_RED, HIGH);
    // digitalWrite(LED_GREEN, HIGH);
    // digitalWrite(LED_BLUE, HIGH);
  }

}

void calibrateOffset(){
  //Get gyro offset
  int samples_count=2000;
  float samples[3] = {0,0,0};
  for(int i=0; i < samples_count; i++){
      int16_t gx_raw, gy_raw, gz_raw;
      getRotation(&gx_raw, &gy_raw, &gz_raw); // direct register read, independent of the DMP FIFO
        samples[0] += gx_raw;
        samples[1] += gy_raw;
        samples[2] += gz_raw;
        delay(3);
  }

  gyro_offset[0] = samples[0] / samples_count;
  gyro_offset[1] = samples[1] / samples_count;
  gyro_offset[2] = samples[2] / samples_count;

  gyroCalibrationDone=true;
}

bool isRCSignalLost(){
  #if RC_TYPE == RC_ELRS
    return !crsf.isLinkUp();
  #else
    if(!rf_throttle.available()){
      rc_missing_count++;
    }else{
      rc_missing_count=0;
    }
   
    if(rc_missing_count > RC_MISSING_THRESHOLD){
      return true;
    }
    return false;
  #endif 
}

void estimateAltitude(){
    bool baro_read = false;
    unsigned long current_altitude_estimate = micros();
    float dt_baro=0;
   
    // Read barometer if available
    if(readBarometer()){
      // unsigned long current_time = baro_isr_micros;
      unsigned long current_time = micros();
      if(last_baro_read == 0) {
        last_baro_read = current_time;
        alt_estimate = current_altitude;
        return;
      }
      dt_baro = (current_time - last_baro_read) / 1000000.0f;
      last_baro_read = current_time;
      baro_read = true;
    }

    // If first call initialize the last_altitude_estimate and the vvel_estimate
    if(last_altitude_estimate==0)
    {
      last_altitude_estimate = current_altitude_estimate;
      vvel_estimate = 0;
    }
    float dt_est_altitude = (current_altitude_estimate - last_altitude_estimate) / 1000000.0f;
    last_altitude_estimate = current_altitude_estimate;

    // filtered_altitude =  (filtered_altitude * 0.85) + (current_altitude * 0.15);
    filtered_altitude = current_altitude;


    // ---- Predict: integrate tilt-compensated vertical acceleration over dt_baro ----
    // Rotates the body-frame accelerometer reading into the earth vertical axis using
    // the current Madgwick pitch/roll, so the drone's own tilt isn't mistaken for climb/descent.
    float pitch_rad = radians(ypr[1]);
    float roll_rad  = radians(ypr[2])*-1;
    float a_up_g =  ax_gf * (-sin(pitch_rad))
                  + ay_gf * ( sin(roll_rad) * cos(pitch_rad))
                  + az_gf * ( cos(roll_rad) * cos(pitch_rad));
    // NOTE: verify this sign on the bench - az_gf should read ~+1.0g sitting level and still.
    // If a_up_g reads ~-1.0g level instead, flip all three signs above.
    // Checked it is around 1
    filtered_a_up_g = (filtered_a_up_g * 0.7) + (a_up_g * 0.3);
    // float a_net = (filtered_a_up_g - 1.0f) * 9.81f;  // strip gravity -> net vertical accel, m/s^2
    float a_net = (filtered_a_up_g - refG) * 9.81f; 
    // a_net-=refG;
    #ifdef COLLECT_METRICS
      flightLog.a_net = a_net;
      // flightLog.raw_pressure= raw_pressure;
    #endif
    a_net-=bias;
    bias = constrain(bias, -0.05f, 0.05f);
    vvel_estimate += a_net * dt_est_altitude;
    alt_estimate  += vvel_estimate * dt_est_altitude;

    // If read baro fusion it with the estimator to smooth bias, this will run at 50hz
    if(baro_read){
      // ---- Correct: nudge the smooth-but-drifting accel estimate toward the noisy-but-
      // ---- unbiased barometer reading. This is a multiply by a fixed gain, NOT a divide
      // ---- by dt, which is what turned every bit of baro noise into m/s of fake velocity. ----
      float alt_error = filtered_altitude - alt_estimate;
      bias -= ALT_FUSION_KB * alt_error * dt_baro;
      bias = constrain(bias, -0.05f, 0.05f);
      flightLog.bias = bias;
      alt_estimate  += ALT_FUSION_KP * alt_error; // CHECK THIS looks like the values are coming from the gyro as well
      // vvel_estimate += ALT_FUSION_KV * alt_error * dt_baro;
      vvel_estimate += (ALT_FUSION_KV * alt_error)  * dt_baro;
    }

    current_vertical_speed = vvel_estimate;
    // current_vertical_speed = (current_vertical_speed * 0.85) + (baro_velocity * 0.15);
    // current_vertical_speed = baro_velocity;
    flightLog.altitude_raw = current_altitude;
    flightLog.altitude = filtered_altitude;
    flightLog.alt_estimate = alt_estimate;
    flightLog.vertical_speed = current_vertical_speed;
}

bool readBarometer(bool force){
  float current_raw_altitude = 0;
  
  #if BARO_PROTOCOL == PROTOCOL_I2C
    if(baroDataReady || force){
  #elif BARO_PROTOCOL == PROTOCOL_SPI
    if(true){
  #endif
    
    baroDataReady = false;
    
    
    #if BARO_BOARD == BARO_BMP388
      current_raw_altitude =  bmp.readAltitudeM() - ground_altitude;
      temperature = bmp.readTempC();
      #ifdef COLLECT_METRICS
        raw_pressure = bmp.readPressPa() / 100;
        flightLog.raw_pressure= raw_pressure;
        flightLog.temperature = temperature;
      #endif
    #elif BARO_BOARD == BARO_BMP581
      if (!bmp.dataReady()) {
        return false;
      }
      // Data is ready, perform reading
      // if (!bmp.performReading()) {
      //   return false;
      // }
      current_raw_altitude = bmp.readAltitude(SEALEVELPRESSURE_HPA) - ground_altitude;
      temperature = bmp.readTemperature();
      #ifdef COLLECT_METRICS
        flightLog.raw_pressure= bmp.readPressure();
        flightLog.temperature = temperature;
      #endif
    #endif
    
    current_altitude = current_raw_altitude; // This to heavy for Arduino NANO IOT
    baroDataReadDone=true;
    return true;
    
  }
    return false;
}

#if defined(ARDUINO_NANO_ESP32)
void IRAM_ATTR baroISR()
#else
void baroISR()
#endif
{
    //  Serial.println("Barometer Ready");
    baro_isr_micros = micros();
    baroDataReady = true;
}

uint8_t toogleBand(int p) {                 // same thresholds as readToogles()
  if (p < 1200) return 0;
  if (p < 1500) return 1;               // alt-hold only
  if (p < 1800) return 2;
  return 3;                             // both
}

uint8_t toogle3BandCRSF(int p) {                 // same thresholds as readToogles()
  // Low Position (Raw: 1000)
  if (p < 1300) return 0;
  // Mid Position (Raw: 1503)
  if (p < 1700) return 1; // alt-hold only  
  // High Position (Raw: 2000)
  return 2; //alternative mode
}


// Sends one compact binary telemetry packet over the HC-05 (Serial1). Format:
//   byte 0-1:  sync 0xAA 0x55
//   byte 2-5:  uint32 millis()
//   byte 6:    master_state
//   byte 7:    alt_hold_mode
//   byte 8-9:  int16  altitude_cm        (alt_estimate * 100)
//   byte 10-11:int16  vspeed_cms         (current_vertical_speed * 100)
//   byte 12-13:int16  altitude_sp_cm     (altitude_setpoint * 100)
//   byte 14-15:uint16 engineSpeed
//   byte 16-17:uint16 battery_cV         (batteryVin * 100)
//   byte 18-19:int16  roll_ddeg          (ypr[2] * 10)
//   byte 20-21:int16  pitch_ddeg         (ypr[1] * 10)
//   byte 22-23:int16  yaw_ddeg           (ypr[0] * 10)
//   byte 24-25:int16  filtered_alt_cm    (filtered_altitude * 100)
//   byte 26:   checksum (XOR of bytes 2..25)
// 27 bytes total vs. ~70-90 for the equivalent ASCII CSV line.
void sendTelemetry() {
  #if RC_TYPE == RC_ELRS
    // Serial.println("Sending telemetry");
    crsf_sensor_battery_t crsfBatt = { 0 };

    // Values are MSB first (BigEndian)
    crsfBatt.voltage = htobe16((uint16_t)(batteryVin * 10.0));   //Volts
    crsfBatt.current = htobe16((uint16_t)(0 * 10.0));   //Amps
    crsfBatt.capacity = htobe24((uint32_t)(4000));        //mAh (24 bit field, max 16777215mAh)
    crsfBatt.remaining = (uint8_t)(100);                //percent
    crsf.queuePacket(CRSF_SYNC_BYTE, CRSF_FRAMETYPE_BATTERY_SENSOR, &crsfBatt, sizeof(crsfBatt));



    crsf_sensor_baro_altitude_t crsfBaroAltitude = { 0 };

    // Values are MSB first (BigEndian)
    crsfBaroAltitude.altitude = htobe16((uint16_t)(alt_estimate *10.0 + 10000.0)); //decimeters + 10000dm
    crsfBaroAltitude.verticalspd = htobe16((int16_t)(current_vertical_speed*100.0));     //cm/s
    crsf.queuePacket(CRSF_SYNC_BYTE, CRSF_FRAMETYPE_BARO_ALTITUDE, &crsfBaroAltitude, sizeof(crsfBaroAltitude));

    crsf_sensor_attitude_t crsfAttitude = { 0 };
    crsfAttitude.pitch = htobe16((int16_t)(ypr[1]*10000.0));
    crsfAttitude.roll = htobe16((int16_t)(ypr[2]*10000.0));
    crsfAttitude.yaw = htobe16((int16_t)(ypr[0]*10000.0));
    crsf.queuePacket(CRSF_SYNC_BYTE, CRSF_FRAMETYPE_ATTITUDE, &crsfAttitude, sizeof(crsfAttitude));


  #else

  uint8_t buf[29];
  uint8_t i = 0;
  buf[i++] = 0xAA;
  buf[i++] = 0x55;

  uint32_t t = millis();
  memcpy(&buf[i], &t, 4); i += 4;

  buf[i++] = (uint8_t)master_state;
  buf[i++] = (uint8_t)alt_hold_mode;

  int16_t alt_cm = (int16_t)(alt_estimate * 100.0f);
  memcpy(&buf[i], &alt_cm, 2); i += 2;

  int16_t vspeed_cms = (int16_t)(current_vertical_speed * 100.0f);
  memcpy(&buf[i], &vspeed_cms, 2); i += 2;

  int16_t setpoint_cm = (int16_t)(altitude_setpoint * 100.0f);
  memcpy(&buf[i], &setpoint_cm, 2); i += 2;

  uint16_t eng = (uint16_t)engineSpeed;
  memcpy(&buf[i], &eng, 2); i += 2;

  uint16_t batt_cv = (uint16_t)(batteryVin * 100.0f);
  memcpy(&buf[i], &batt_cv, 2); i += 2;

  int16_t roll_dd = (int16_t)(ypr[2] * 10.0f);
  memcpy(&buf[i], &roll_dd, 2); i += 2;

  int16_t pitch_dd = (int16_t)(ypr[1] * 10.0f);
  memcpy(&buf[i], &pitch_dd, 2); i += 2;

  int16_t yaw_dd = (int16_t)(ypr[0] * 10.0f);
  memcpy(&buf[i], &yaw_dd, 2); i += 2;
  
  // New filtered altitude entry
  int16_t filtered_alt_cm = (int16_t)(filtered_altitude * 100.0f);
  memcpy(&buf[i], &filtered_alt_cm, 2); i += 2;

  // Test adding vspeed setpoint
  int16_t vspeed_setpoint_cm = (int16_t)(altitude_vel_setpoint * 100.0f);
  memcpy(&buf[i], &vspeed_setpoint_cm, 2); i += 2;

  uint8_t checksum = 0;
  for (uint8_t j = 2; j < i; j++) {
    checksum ^= buf[j];
  }
  buf[i++] = checksum;
  Serial1.write(buf, i); 
  #endif
}

void testEngines(){
  #if defined(ARDUINO_NANO_ESP32)
  #elif defined(ARDUINO_SAMD_NANO_33_IOT)
    delay(15000);
    // Test rear engines
    Serial.println("testing rear engines");
    //Rear engines
    esc1->setPWM(pinESC1,250.0f,1100/40.0f);
    esc2->setPWM(pinESC2,250.0f,1100/40.0f);
    //Front engines
    esc3->setPWM(pinESC3,250.0f,1000/40.0f);
    esc4->setPWM(pinESC4,250.0f,1000/40.0f);
    delay(15000);

    // Test front engines
    Serial.println("testing front engines");
    //Rear engines
    esc1->setPWM(pinESC1,250.0f,1000/40.0f);
    esc2->setPWM(pinESC2,250.0f,1000/40.0f);
    //Front engines
    esc3->setPWM(pinESC3,250.0f,1100/40.0f);
    esc4->setPWM(pinESC4,250.0f,1100/40.0f);
    delay(15000);


    // Test left engines
    Serial.println("testing left engines");
    esc1->setPWM(pinESC1,250.0f,1100/40.0f);
    esc2->setPWM(pinESC2,250.0f,1000/40.0f);
    //Front engines
    esc3->setPWM(pinESC3,250.0f,1100/40.0f);
    esc4->setPWM(pinESC4,250.0f,1000/40.0f);
    delay(15000);

    // Test right engines
    Serial.println("testing right engines");
    esc1->setPWM(pinESC1,250.0f,1000/40.0f);
    esc2->setPWM(pinESC2,250.0f,1100/40.0f);
    //Front engines
    esc3->setPWM(pinESC3,250.0f,1000/40.0f);
    esc4->setPWM(pinESC4,250.0f,1100/40.0f);
    delay(15000);

    // Disable all engines
    //Rear engines
    esc1->setPWM(pinESC1,250.0f,1000/40.0f);
    esc2->setPWM(pinESC2,250.0f,1000/40.0f);
    //Front engines
    esc3->setPWM(pinESC3,250.0f,1000/40.0f);
    esc4->setPWM(pinESC4,250.0f,1000/40.0f);
    delay(15000);
  #endif

}


void calibrateGroundAltitude(){
  float current_raw_altitude = 0;
  float altitude_sum = 0;
  int samples = 50;
  #if BARO_BOARD == BARO_BMP388
    Serial.println(F("Calibrating ground altitude..."));
    for (int i = 0; i < samples; i++) {
      altitude_sum +=  bmp.readAltitudeM();
      delay(2);
    }
  #elif BARO_BOARD == BARO_BMP581
    Serial.println(F("Calibrating ground altitude..."));
    for (int i = 0; i < samples; i++) {
      while(!bmp.dataReady()) {
      }
      while (!bmp.performReading()) {
      }
      altitude_sum += bmp.readAltitude(SEALEVELPRESSURE_HPA);
    }
  #endif
  
  ground_altitude = altitude_sum / samples;
  Serial.print(F("Ground altitude calibrated: "));
  Serial.println(ground_altitude);
}

void calibrateGRefOffset(){
  float pitch_rad;
  float roll_rad; 
  float a_up_g = 0 ;

  int samples = 50;
  for (int i = 0; i < samples; i++) {
    processIMUData();
    pitch_rad = radians(ypr[1]);
    roll_rad  = radians(ypr[2])*-1;
    a_up_g +=  ax_gf * (-sin(pitch_rad))
                  + ay_gf * ( sin(roll_rad) * cos(pitch_rad))
                  + az_gf * ( cos(roll_rad) * cos(pitch_rad));
    delay(3);
  }
  refG = a_up_g/samples;

}

void processIMUData(){
  int16_t gx_raw, gy_raw, gz_raw;
  int16_t ax_raw, ay_raw, az_raw;
  getMotion(&ax_raw, &ay_raw, &az_raw,&gx_raw, &gy_raw, &gz_raw);

  if (ax_raw == last_ax_raw && ay_raw == last_ay_raw && az_raw == last_az_raw) {
    frozen_counter++;
  } else {
    frozen_counter = 0; // Reset counter if data changes
  }

  //Apply gyro offset
  gx_raw-=gyro_offset[0];
  gy_raw-=gyro_offset[1];
  gz_raw-=gyro_offset[2]; 

  //Apply accel offset
  #if IMU_BOARD == LSM6DS3_BOARD || IMU_BOARD == ISM330DHCX_BOARD
  ax_raw -= accel_offset[0];
  ay_raw -= accel_offset[1];
  az_raw -= accel_offset[2];
  #endif

  // Convert gyro raw data to degrees per second
  gx_dps = gx_raw / GYRO_DIVISOR; 
  gy_dps = gy_raw / GYRO_DIVISOR;
  gz_dps = gz_raw / GYRO_DIVISOR;

  // Convert accel raw data to g-force
  ax_gf = ax_raw / 4096.0; 
  ay_gf = ay_raw / 4096.0;
  az_gf = az_raw / 4096.0;

  // Apply sensor fusion using madgwick
  #if IMU_BOARD == MPU6050_BOARD
    if(frozen_counter >=3){ // Check if still needed, and how to detect the issue
      resetWire();
    }else{
      filter.updateIMU(gx_dps,gy_dps,gz_dps,ax_gf,ay_gf,az_gf);
    }
    ypr[0] = filter.getYaw();
    ypr[1] = filter.getPitch();
    ypr[2] = filter.getRoll();
    gy_dps *=-1;
  #elif IMU_BOARD == LSM6DS3_BOARD
    filter.updateIMU(gx_dps,gy_dps,gz_dps,ax_gf,ay_gf,az_gf);
    ypr[0] = filter.getYaw() * -1;
    ypr[1] = filter.getPitch();
    ypr[2] = filter.getRoll() * -1;
    gx_dps *=-1;
  #elif IMU_BOARD == ISM330DHCX_BOARD
    filter.updateIMU(gx_dps,gy_dps,gz_dps,ax_gf,ay_gf,az_gf);
    ypr[0] = filter.getYaw() * -1;
    ypr[1] = filter.getPitch();
    ypr[2] = filter.getRoll()* -1;
    gx_dps *=-1;
  #endif

  //Apply complementay filter on gyro data
  if( ! (abs(gx_dps) > 400 || abs(gy_dps) > 400 || abs(gz_dps) > 400)  ){
    gyro_filtered[0]= ( (0.7 * gyro_filtered[0])  + (0.3 * gx_dps) );
    gyro_filtered[1]= ( (0.7 * gyro_filtered[1])  + (0.3 * gy_dps) );
    gyro_filtered[2]= ( (0.7 * gyro_filtered[2])  + (0.3 * gz_dps) );

  }
  lastGoodPacket = millis();

  last_ax_raw = ax_raw;
  last_ay_raw = ay_raw;
  last_az_raw = az_raw;

  #ifdef COLLECT_METRICS
    flightLog.gyro_pitch = gyro_filtered[1];
    flightLog.gyro_roll = gyro_filtered[2];
    flightLog.gyro_yaw = gyro_filtered[0];

    flightLog.angle_pitch = ypr[1];
    flightLog.angle_roll = ypr[2];
    flightLog.angle_yaw = ypr[0];
  #endif
}

void readRC(){
  uint32_t now = millis();
  #if RC_TYPE == RC_ELRS
    crsf.update();
    rfThrottle_raw = crsf.getChannel(3);
    pitchAngle_raw = (mapCrsfDeadzone(crsf.getChannel(2),MAX_RATE_SETPOINT_DPS,0.02))*-1;
    rollAngle_raw = mapCrsfDeadzone(crsf.getChannel(1),MAX_RATE_SETPOINT_DPS,0.02);
    yawAngle_raw = mapCrsfDeadzone(crsf.getChannel(4),MAX_RATE_SETPOINT_DPS,0.02);
    // Channel 5 for arm-disarm
    if(crsf.isLinkUp()){
      toogleMode_raw = crsf.getChannel(9);
    }else{
      stableCount = 0;
    }

    if (now - lastSwitchTick >= 20){          // one sample per 20 ms

      lastSwitchTick = now;
      if (toogleMode_raw < 900 || toogleMode_raw > 2100)    { stableCount = 0; }   // invalid: ignore
      if (toogleMode_raw < 900 || toogleMode_raw > 2100)    { stableCount = 0; }   // invalid: ignore

      uint8_t b = toogle3BandCRSF(toogleMode_raw);


      if (b != candidateBand) {             // new band: restart the debounce
        candidateBand = b; stableCount = 0; pMin = pMax = toogleMode_raw;
      } else {
        if (toogleMode_raw < pMin) pMin = toogleMode_raw;
        if (toogleMode_raw > pMax) pMax = toogleMode_raw;
        if (pMax - pMin > 60) {             // not steady (ramping or noisy)
          stableCount = 0; pMin = pMax = toogleMode_raw;
        } else if (stableCount < 255) {
          stableCount++;
        }
      }

      bool wantsAlt = (candidateBand == 1 || candidateBand == 2);

      uint8_t need  = wantsAlt ? 10 : 3;    // slow on (200 ms), quick off (60 ms)
      if (stableCount >= need) acceptedBand = candidateBand;

      toogle_altitude_hold = (acceptedBand == 1 || acceptedBand == 2);
    }

    rfThrottle = (0.5 * rfThrottle) +  (0.5 * rfThrottle_raw);
    pitchAngle = (0.5 * pitchAngle) + (0.5 * pitchAngle_raw);
    rollAngle = (0.5 * rollAngle) + (0.5 * rollAngle_raw);
    yawAngle = (0.5 * yawAngle) + (0.5 * yawAngle_raw);

 

    previous_pitchAngle_raw = pitchAngle_raw;
    previous_rollAngle_raw = rollAngle_raw;
    previous_yawAngle_raw = yawAngle_raw;
    previous_rfThrottle_raw = rfThrottle_raw;
  #else
  
    rfThrottle_raw = rf_throttle.getPulse();
    pitchAngle_raw = rf_pitch.mapDeadzone(-MAX_RATE_SETPOINT_DPS, MAX_RATE_SETPOINT_DPS, 0.1) *-1;
    rollAngle_raw = rf_roll.mapDeadzone(-MAX_RATE_SETPOINT_DPS, MAX_RATE_SETPOINT_DPS, 0.1);
    yawAngle_raw = rf_yaw.mapDeadzone(-MAX_RATE_SETPOINT_DPS, MAX_RATE_SETPOINT_DPS, 0.1);
    if (rf_switch.available()){ 
      toogleMode_raw = rf_switch.getPulse();
    }else{
      stableCount = 0;
    }

    if(abs(rfThrottle_raw - previous_rfThrottle_raw) > 500){
      rfThrottle_raw= previous_rfThrottle_raw;
    }

    if(abs(pitchAngle_raw - previous_pitchAngle_raw) > 60){
      pitchAngle_raw = previous_pitchAngle_raw;
    }

    if(abs(rollAngle_raw - previous_rollAngle_raw) > 60){
      rollAngle_raw = previous_rollAngle_raw;
    }

    if(abs(yawAngle_raw - previous_yawAngle_raw) > 60){
      yawAngle_raw = previous_yawAngle_raw;
    }


    if (now - lastSwitchTick >= 20){          // one sample per 20 ms
      lastSwitchTick = now;
      if (toogleMode_raw < 900 || toogleMode_raw > 2100)    { stableCount = 0; }   // invalid: ignore
      if (toogleMode_raw < 900 || toogleMode_raw > 2100)    { stableCount = 0; }   // invalid: ignore

      uint8_t b = toogleBand(toogleMode_raw);
      if (b != candidateBand) {             // new band: restart the debounce
        candidateBand = b; stableCount = 0; pMin = pMax = toogleMode_raw;
      } else {
        if (toogleMode_raw < pMin) pMin = toogleMode_raw;
        if (toogleMode_raw > pMax) pMax = toogleMode_raw;
        if (pMax - pMin > 60) {             // not steady (ramping or noisy)
          stableCount = 0; pMin = pMax = toogleMode_raw;
        } else if (stableCount < 255) {
          stableCount++;
        }
      }

      bool wantsAlt = (candidateBand == 1 || candidateBand == 3);
      uint8_t need  = wantsAlt ? 10 : 3;    // slow on (200 ms), quick off (60 ms)
      if (stableCount >= need) acceptedBand = candidateBand;

      toogle_altitude_hold = (acceptedBand == 1 || acceptedBand == 3);
    }

    rfThrottle = (0.8 * rfThrottle) +  (0.2 * rfThrottle_raw);
    pitchAngle = (0.7 * pitchAngle) + (0.3 * pitchAngle_raw);
    rollAngle = (0.7 * rollAngle) + (0.3 * rollAngle_raw);
    yawAngle = (0.7 * yawAngle) + (0.3 * yawAngle_raw);

    previous_pitchAngle_raw = pitchAngle_raw;
    previous_rollAngle_raw = rollAngle_raw;
    previous_yawAngle_raw = yawAngle_raw;
    previous_rfThrottle_raw = rfThrottle_raw;
  #endif
}

float mapCrsfDeadzone(float rawValue, float maxRate, float deadzone) {
    float axis = (rawValue - 1500) / 500.0f;
    if (axis > 1) axis = 1;
    if (axis < -1) axis = -1;
    return (axis > -deadzone && axis < deadzone) ? 0 : axis * maxRate;;    
}


void crsfTask(void*) {
  for (;;) {
    // crsf.update();
    readRC();
    vTaskDelay(4);   // 1 ms tick, frames arrive every 2-4 ms
  }
}

void batteryTask(void*){
  for (;;) {
    readBatteryVoltage();
    vTaskDelay(6);   // 1 ms tick, frames arrive every 2-4 ms
  }
}

