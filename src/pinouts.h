#include "Arduino.h"

#if defined(NUCLEO_G431KB_DRV8313)

// driver pionouts
  #define MOT1_A  PA6
  #define MOT1_B  PA4
  #define MOT1_C  PB0
  #define MOT1_EN PB5
  #define MOT2_A  PA8
  #define MOT2_B  PA9
  #define MOT2_C  PA10
  #define MOT2_EN PB6
  // encoder pinouts
  #define ENC1_A PA_11_ALT2
  #define ENC1_B PA_12_ALT1
  #define ENC2_A PA_0
  #define ENC2_B PA_1
  // I2C
  #define I2C1_SDA PB7
  #define I2C1_SCL PA15
  // UART
  #define UART_RX PB4
  #define UART_TX PB3
  // misc
  #define LED_IO PB8
  #define VBATTERY PA7
  #define BUT1 PA5
  // free
//  #define FREE3 PF0 ???
//  #define FREE4 PF1 ???
  #define UART_RX_DO_NOT_USE PA2
  #define UART_TX_DO_NOT_USE PA3

#elif defined (NUCLEO_G474RE_DRV8301)

// driver pionouts
  #define MOT1_AH  PC0
  #define MOT1_BH  PC1
  #define MOT1_CH  PC2
  #define MOT1_AL _NC
  #define MOT1_BL _NC
  #define MOT1_CL _NC
  #define MOT1_EN PC3
  #define MOT1_FAULT _NC
  // conflict with ENC1
  #define MOT1_SO1 PA0
  #define MOT1_SO2 PA1
  #define MOT1_SO3 _NC

  #define MOT2_EN PB6
  // encoder pinouts
  #define ENC1_A PA_0
  #define ENC1_B PA_1
  #define ENC1_Z _NC

  // SPI
  #define SPI_SCK _NC
  #define SPI_MISO _NC
  #define SPI_MOSI _NC
  #define SPI_CS _NC

#elif defined (NUCLEO_G474RE_DRV8301_6PWM)
// driver pionouts
  #define MOT1_AH  PC0
  #define MOT1_BH  PC1
  #define MOT1_CH  PC2
  #define MOT1_AL PA7
  #define MOT1_BL PB0
  #define MOT1_CL PB15
  #define MOT1_EN PC3
  #define MOT1_FAULT PA10
  #define MOT1_PWM_MODE PB4
  #define MOT1_OC PB13
  #define MOT1_SHNT_GAIN PC6
  #define MOT1_SO1 _NC
  #define MOT1_SO2 _NC
  #define MOT1_SO3 _NC
  // encoder pinouts
  //#define ENC1_A PA_1
  //#define ENC1_B PA_15
  #define ENC1_A PA_15
  #define ENC1_B PA_1
  #define ENC1_Z _NC
  // SPI
  #define SPI_SCK _NC
  #define SPI_MISO _NC
  #define SPI_MOSI _NC
  #define SPI_CS _NC  

#elif defined (NUCLEO_G474RE_DRIVESHIELD)
// driver pionouts
  #define MOT1_AH  PC0
  #define MOT1_BH  PC1
  #define MOT1_CH  PC2
  #define MOT1_AL _NC
  #define MOT1_BL _NC
  #define MOT1_CL _NC
  #define MOT1_EN PA9
  #define MOT1_SO1 PA4
  #define MOT1_SO2 PA0
  #define MOT1_SO3 _NC
  #define MOT1_FAULT PB0
  // encoder pinouts
  #define ENC1_A PA_1
  #define ENC1_B PA_15
  #define ENC1_AXX PB_3
  #define ENC1_BXX PA_10_ALT1
  #define ENC1_ZXX PB5
  // SPI
  #define SPI_SCK _NC
  #define SPI_MISO _NC
  #define SPI_MOSI _NC
  #define SPI_CS _NC 
  #define BUT1 PC13
  #define LED_IO PA5
  #define KNOB_BUTTON PA5
  #define KNOB_A PA6
  #define KNOB_B PA7
  #define MOT1_AHXX PB10
  #define MOT1_BHXX PB6
  #define MOT1_CHXX PB4


#elif defined (IHM08M1)
// driver pionouts
  #define MOT1_AH  PA8 /* */
  #define MOT1_BH  PA9 /* */
  #define MOT1_CH  PA10 /* */
  #define MOT1_AL PA7 /* */
  #define MOT1_BL PB0 /* */
  #define MOT1_CL PB1 /* */
  #define MOT1_EN _NC /* */
  #define MOT1_SO1 PA0 /* */
  #define MOT1_SO2 PC1 /* */
  #define MOT1_SO3 PC0 /* */
  #define MOT1_IREF PA1 /* */
  #define MOT1_TEMPSNS PC2 /* */
  #define MOT1_FAULT PA12 /* */
  #define MOT1_EMFSEL PC9 /* */
  #define MOT1_EMFA PC3 /* */
  #define MOT1_EMFB PB11 /* */
  #define MOT1_EMFC PB13 /* */
  // hardware protection, latches fault and zeros pwms
  #define MOT1_BKIN PA11 /* CHECK */
  // encoder pinouts
  #define ENC1_A PA_15
  #define ENC1_B PB_3
  #define ENC1_B PB_10
  
  // SPI
  #define KNOB_BUTTON PA5
  #define KNOB_A PA6
  #define KNOB_B PA7
  
#elif defined (ARDUINO_DISCO_B_G431B_ESC1)

#elif defined (ODESC23)
 // ODESCV4_3 : 1x fffffF405+DRV8301
  #define MOT1_AH PA8
  #define MOT1_BH PA9
  #define MOT1_CH PA10
  #define MOT1_AL PB13
  #define MOT1_BL PB14
  #define MOT1_CL PB15
  #define MOT1_EN PB12
  #define MOT1_FAULT PD2
  #define MOT1_SO1 PC0
  #define MOT1_SO2 PC1
  #define MOT1_SO3 _NC
  #define MOT2_AH PC6
  #define MOT2_BH PC7
  #define MOT2_CH PC8
  #define MOT2_AL PA7
  #define MOT2_BL PB0
  #define MOT2_CL PB1
  #define MOT2_EN  _NC
  #define MOT2_SO1 PC3
  #define MOT2_SO2 PC2
  #define MOT2_SO3 _NC
  // encoder pinouts
  #define ENC1_A PB_4
  #define ENC1_B PB_5
  #define ENC1_Z PC_9
  #define ENC2_A PB_6
  #define ENC2_B PB_7
  #define ENC2_Z PC_15
  // SPI
  #define SPI_SCK PC10
  #define SPI_MISO PC11
  #define SPI_MOSI PC12
  #define SPI_M0CS PC13
  #define SPI_M1CS PC14
  // uart
  #define UART_RX PA0
  #define UART_TX PA1
  
  // free

#elif defined (MICROSPORA)
// TODO
// SWITH UART TO 
  // motor
  #define MOT1_AH PA10
  #define MOT1_BH PA9
  #define MOT1_CH PA8
  #define MOT1_AL PB15
  #define MOT1_BL PB14
  #define MOT1_CL PB13
  #define MOT1_EN _NC
  #define MOT1_FAULT _NC
  #define MOT1_SO1 PA0
  #define MOT1_SO2 PA1
  #define MOT1_SO3 PA2
  #define MOT1_SCK PC10
  #define MOT1_MISO PB4
  #define MOT1_MOSI PB5
  #define MOT1_CS PC4
  // encoder
  #define ENC_CLK PA5
  #define ENC_SDO PA6
  #define ENC_CS PA4
  // CAN
  #define CAN_VIO PC13
  #define CAN_TX PB9
  #define CAN_RX PB8
  // UART
  #define UART_RX PC11
  #define UART_TX PC10 /* doubles as MISO_SCK */
  // MISC
  #define VBAT PB11
  #define LED PC6
  #define FREE_CN7_6 PC11
  #define FREE_CN13_3 PA14
  #define FREE_CN13_4 PA15
  #define FREE_CN13_5 PB6
  #define MAX_PWM_FREQ (200000)
  // free



  #endif
