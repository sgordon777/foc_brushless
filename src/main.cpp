// Choose the motor
//#define MOT_42BLS02
//#define MOT_HUB
//#define MOT_RS2205
//#define MOT_D3536
//#define MOT_BIG
#define MOT_2208
//#define MOT_TOOL
//#define MOT_GM5208
//#define MOT_A2212_10T

// Choose the board
//#define ODESC23
//#define NUCLEO_G431KB_DRV8313
//#define NUCLEO_G474RE_DRV8301
//#define NUCLEO_G474RE_DRV8301_6PWM
//#define NUCLEO_G474RE_DRIVESHIELD
//#define ARDUINO_DISCO_B_G431B_ESC1
//#define IHM08M1
#define MICROSPORA

#include "foc_utils.h"
#include <Arduino.h>


#include <SimpleFOC.h>
#include "STM32HWEncoder.h"
#include <SimpleFOC.h>
#include "DRV8301.h"
#include "Wire.h"
#include "core_cm4.h"
#include "pinouts.h"
#include "motors.h"

// OPTIONS
//#define USE_DRV8301
#define MOD_FREQ (64000)
#define COMMANDER
//#define CURSENS
#define SHUNT_RNG SHUNT_GAIN_40
#define SHUNT_GAIN (40)
#define CLOSED_LOOP
#define MONITOR
//#define HALL
//#define ENCODER
//#define USE_SMOOTHSENSOR
//#define HB_IO PA2
//#define DIAL_SPEEDCONTROL


#ifdef USE_SMOOTHSENSOR
#include "smoothsensor.h"
#endif

#ifdef CLOSED_LOOP
#ifdef HALL
HallSensor sensor = HallSensor(ENC1_A, ENC1_B, ENC1_Z, MOTOR_PP); 
#else
STM32HWEncoder sensor = STM32HWEncoder(1024, ENC1_A, ENC1_B);
#endif // HALL
#endif // CLOSED_LOOP


// motor
BLDCMotor motor = BLDCMotor(MOTOR_PP, MOTOR_RES, MOTOR_K, MOTOR_IND); // uni motor

// gate driver
#if defined(IHM08M1)
// 6 PWM, no global enable
BLDCDriver6PWM driver = BLDCDriver6PWM(MOT1_AH, MOT1_AL, MOT1_BH, MOT1_BL, MOT1_CH, MOT1_CL);
#elif defined(ARDUINO_DISCO_B_G431B_ESC1)
BLDCDriver6PWM driver = BLDCDriver6PWM(MOT1_AH, MOT1_AL, MOT1_BH, MOT1_BL, MOT1_CH, MOT1_CL);
#elif defined(USE_DRV8301)
DRV8301 gate_driver = DRV8301(SPI_MOSI, SPI_MISO, SPI_SCK, SPI_M0CS, MOT1_EN, MOT1_FAULT); // MOSI, MISO, SCLK, CS, EN_GATE, FAULT
BLDCDriver6PWM driver = BLDCDriver6PWM(MOT1_AH, MOT1_AL, MOT1_BH, MOT1_BL, MOT1_CH, MOT1_CL, MOT1_EN);
#elif defined(MICROSPORA)
// 6PWM no enable so that simpleFOC can use the PWM pins to disable output
BLDCDriver6PWM driver = BLDCDriver6PWM(MOT1_AH, MOT1_AL, MOT1_BH, MOT1_BL, MOT1_CH, MOT1_CL);
#else
// 3PWM with PIO enable by default
BLDCDriver3PWM driver = BLDCDriver3PWM(MOT1_AH, MOT1_BH, MOT1_CH, MOT1_EN); 
#endif

#ifdef CURSENS
//LowsideCurrentSense current_sense = LowsideCurrentSense(0.0005, SHUNT_GAIN, MOT1_SO1, MOT1_SO2, MOT1_SO3);
//InlineCurrentSense current_sense = InlineCurrentSense(0.002f, 20.0f, A2, _NC, A0); // DRIVESHIELD
LowsideCurrentSense current_sense = LowsideCurrentSense(0.002f, 20.0f, A2, _NC, A0);
#endif

LowPassFilter lpf_dial(0.1f);


#ifdef HALL
void doA(){sensor.handleA();}
void doB(){sensor.handleB();}
void doC(){sensor.handleC();}
#endif // HALL

#ifdef COMMANDER
// commander communication instance
Commander command = Commander(Serial);
void doTarget(char* cmd) {command.scalar(&motor.target, cmd);}
void doLimit(char* cmd) {command.scalar(&motor.voltage_limit, cmd);}
void doMotor(char* cmd) { command.motor(&motor, cmd); }
void doInduct(char* cmd) { command.scalar(&motor.phase_inductance, cmd); }
#endif // COMMANDER

#ifdef USE_SMOOTHSENSOR
SmoothingSensor smooth = SmoothingSensor(sensor, motor);
#endif // USE_SMOOTHSENSOR

char msgbuf[256];

void setup() 
{
  // Make sure power section is disabled
  driver.disable();
  
  Serial.begin(921600); // WARNING: low value like 115200 cause distorted FOC

  // for timer analysis
  SimpleFOCDebug::enable(&Serial);
  //delay(5000);
  Serial.printf("enter setup...\n\r");

  // Enable trace + cycle counter
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;


#ifdef CLOSED_LOOP
#ifdef HALL
  sensor.pullup = Pullup::USE_INTERN;
  sensor.enableInterrupts(doA, doB, doC);
#endif // HALL

  sensor.init();
  // link the motor to the sensor

// dial encoder  
#ifdef NUCLEO_G474RE_DRIVESHIELD
pinMode(PA6, INPUT_PULLUP);
pinMode(PA7, INPUT_PULLUP);
init_tim3_encoder();
pinMode(PA5, INPUT_PULLUP); // button pin
#endif

#ifdef USE_SMOOTHSENSOR
#ifdef HALL
  smooth.phase_correction = -_PI_6; // FOR HALL SENSOR
#endif  
  motor.linkSensor(&smooth);
#else // USE_SMOOTHSENSOR
  motor.linkSensor(&sensor);
#endif

#endif // CLOSED_LOOP

  // driver config
#if defined (NUCLEO_G474RE_DRV8301) || defined (NUCLEO_G474RE_DRV8301_6PWM)
  // place motor into 3PWM mode and enable cycle-by-cycle overcurrent protection
  pinMode(MOT1_FAULT, INPUT);
  pinMode(MOT1_PWM_MODE, OUTPUT);
  pinMode(MOT1_OC, OUTPUT);

#ifdef NUCLEO_G474RE_DRV8301_6PWM
  digitalWrite(MOT1_PWM_MODE, LOW); // set 6PWM
#else
  digitalWrite(MOT1_PWM_MODE, HIGH); // set 3PWM
#endif
  digitalWrite(MOT1_OC, LOW); // CBC (cycle by cycle) overcurrent protection
#endif // defined (NUCLEO_G474RE_DRV8301) || defined (NUCLEO_G474RE_DRV8301_6PWM)

  // power supply voltage [V]
  driver.voltage_power_supply = SUPPLY_V;
  driver.voltage_limit = DRIVER_V_LIMIT;

#if defined(IHM08M1)
  driver.pwm_frequency = 25000; // 25 kHz (40 us period)
  driver.dead_zone = 0.0125;     // L6298 already has 150ns of deadtime, add 500ns for safety
#elif defined (MOD_FREQ)
  driver.pwm_frequency = MOD_FREQ;
#endif // MOD_FREQ

#if defined(MICROSPORA)
  // Set CS to high (or leave floating)

  // 
#endif


  driver.init();

#if defined(IHM08M1)
  enableHardwareBKIN();  // MUST CALL AFTER INIT AND BEFORE ENABLE
#endif


#ifdef USE_DRV8301
  // configure the DRV8301
  gate_driver.begin(PWM_INPUT_MODE_3PWM, SHUNT_RNG); 
  _delay(100);
  int reg1, reg2, reg3, reg4, fault;
  gate_driver.get_regs(&reg1, &reg2, &reg3, &reg4);
  fault = gate_driver.is_fault();
  sprintf(msgbuf, "DRV8301: fault=%x, STATREG1=0x%.4x, STATREG2=0x%.4x, CTRLREG1=0x%.4x, CTRLREG2=0x%.4x", fault, reg1, reg2, reg3, reg4);
  Serial.println(msgbuf);
#endif // USES_DRV8301

  // link driver
  motor.linkDriver(&driver);
  // link current sense and the driver
#ifdef CURSENS
  current_sense.linkDriver(&driver);
  // current sense init and linking
  if (current_sense.init())  
    Serial.println("Current sense init success!");
  else{
    Serial.println("Current sense init failed!");
    return;
  }
  motor.linkCurrentSense(&current_sense);
#endif // CURSENS

//  motor.motion_downsample = 10;
  // set the inital target value
  motor.target = 0;
#ifdef MONITOR
  motor.useMonitoring(Serial);
  motor.monitor_downsample = 0; // disable intially
  motor.monitor_variables = _MON_TARGET | _MON_VOLT_Q | _MON_VOLT_D | _MON_CURR_Q | _MON_CURR_D | _MON_VEL | _MON_ANGLE;  // monitor target velocity and angle
#endif

  // start
  driver.enable();

  // initialise motor
  // moduleation mode
  //motor.foc_modulation = SpaceVectorPWM;
  motor.init();

  // limts: MUST BE AFTER motor.init() to take effect
  motor.voltage_sensor_align = SENSOR_ALIGN_V;
  //motor.controller = MotionControlType::torque;
  motor.controller = CONTROL_TYPE;
  
  // WARNING: THESE WILL BE OVERWRITTEN BY STUFF BELOW GHSI
  motor.velocity_limit = MOTOR_VEL_LIMIT; // combined with pid velcotty limit
  motor.voltage_limit = MOTOR_V_LIMIT;   // irnored in current mode
  motor.current_limit = MOTOR_I_LIMIT;  // always ignored

  // Tune PID MUST BE AFTER motor.init() to take effect
#ifdef CLOSED_LOOP
  motor.PID_velocity.P = VEL_P; motor.PID_velocity.I = VEL_I; motor.PID_velocity.D = VEL_D; motor.PID_velocity.output_ramp = VEL_R; motor.PID_velocity.limit = VEL_L;  motor.LPF_velocity.Tf = VEL_F;
  motor.P_angle.P =     ANG_P;       motor.P_angle.I = ANG_I;      motor.P_angle.D = ANG_D;      motor.P_angle.output_ramp = ANG_R;      motor.P_angle.limit = ANG_L;     motor.LPF_angle.Tf = ANG_F;
#ifdef CURSENS
  motor.torque_controller = TorqueControlType::foc_current;
  // current q loop PID  1/40, 1/40
  motor.PID_current_q.P = CUR_PQ; motor.PID_current_q.I = CUR_IQ; motor.PID_current_q.D = CUR_DQ; motor.PID_current_q.output_ramp = CUR_RQ; motor.PID_current_q.limit = CUR_LQ; motor.LPF_current_q.Tf = CUR_FQ;
  // current d loop PID
  motor.PID_current_d.P = CUR_PD; motor.PID_current_d.I = CUR_ID; motor.PID_current_d.D = CUR_DD; motor.PID_current_d.output_ramp = CUR_RD; motor.PID_current_d.limit = CUR_LD; motor.LPF_current_d.Tf = CUR_FD;

 // Automatically measures R, Ld, and Lq at 2.5V and saves them to motor
//  motor.characteriseMotor(1.5f);
//  Serial.print("R (Ohms): "); Serial.println(motor.phase_resistance);
//  Serial.print("Ld (mH): ");  Serial.println(motor.axis_inductance.d * 1000.0f);
//  Serial.print("Lq (mH): ");  Serial.println(motor.axis_inductance.q * 1000.0f);

//motor.phase_resistance = 0.1f;
//motor.axis_inductance.d = 0.00001f;  // 10 uH
//motor.axis_inductance.q = 0.00001f;  // 10 uH
// Automatically sets PID_current_q, PID_current_d, and LPF_current filters for 500 Hz
// SETS 0.03, 316.16, 0.03
//motor.tuneCurrentController(500.0f);
  #endif // CURSENS

#endif // CLOSED_LOOP


#ifdef CLOSED_LOOP
  // align encoder and start FOC
  // for absolute encoder, set zero angle
  //motor.zero_electric_angle = 3.01;
  //motor.sensor_direction = CCW;
  motor.initFOC();
#endif // 


#ifdef COMMANDER
  // subscribe motor to the commander
  command.add('M',doMotor,"motor");
  command.verbose = VerboseMode::on_request;
#endif

  Serial.printf("setup complete...\n");
  _delay(1000);

#ifdef HB_IO
  pinMode(HB_IO, OUTPUT);
#endif // HB_IO

#ifdef BUT_IO
  pinMode(BUT_IO, INPUT_PULLUP);
#endif // BUT_IO
}

unsigned ctr = 0;
void loop() 
{
#ifdef MEASURE_CYCLES
static uint32_t maxcyc = 0;
static uint32_t mincyc = 100000000;
uint32_t t0 = DWT->CYCCNT;
#endif

#ifdef HB_IO
digitalToggle(HB_IO);
#endif

#ifdef CLOSED_LOOP
  // iterative setting FOC phase voltage
  motor.loopFOC();
#endif // CLOSED_LOOP

  // iterative function setting the outter loop target
  motor.move();

#ifdef MONITOR
  // motor monitoring
  motor.monitor();
#endif // MONITOR

#ifdef COMMANDER
  // user communication
  command.run();
#endif // COMMANDER

#ifdef MEASURE_CYCLES
uint32_t tel = DWT->CYCCNT - t0;
if (tel > maxcyc) maxcyc = tel;
if (tel < mincyc) mincyc = tel;
if (ctr++ % 100000 == 0) Serial.printf("loop cycles: %d, %d\r\n", maxcyc, mincyc);
#endif

#ifdef DIAL_SPEEDCONTROL
if (ctr++ % 100 == 0) 
{
  int32_t dial = 10 * read_tim3_encoder(); // 0.5 rad/s per count
  float dialf =  lpf_dial(dial);
  motor.target = dialf;
  //printf("dial: %d, %f, %f\r\n", dial, dialf, motor.target);
}
#endif // DIAL_SPEEDCONTROL

}


#ifdef IHM08M1
void enableHardwareBKIN() {
  // 1. Route PA6 to TIM1_BKIN (adjust pin/AF if using PB12 or PA11)
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM1; // Check datasheet AF table (AF1 for F4/F3, AF6 for G4)
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // 2. Configure TIM1 Break Input (Active-Low, latched off until reset)
  TIM1->BDTR &= ~TIM_BDTR_BKP; // 0 = Active-Low (triggers when BKIN drops to 0V)
  TIM1->BDTR &= ~TIM_BDTR_AOE; // 0 = Latch off (stays disabled until MOE is re-enabled)
  TIM1->BDTR |= TIM_BDTR_BKE;  // 1 = Enable hardware Break input
}
#endif