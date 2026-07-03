#include <stdint.h>
#include "string.h"
#include "stdbool.h"
#include "stdio.h"
#include "math.h"
#include "main.h"
#define MOTOR_KUTUP_SAYISI 16.00

#define MAX_GAS_ADC 3200

#define MAX_PWM_VALUE 950
#define MAX_PID_VALUE 950
#define MAX_CURRENT 60.50
#define BOOST_CURRENT 70.50
#define gaz_ofseti 100


float Kp = 1.11; // Proportional katsayısı
float Ki = 0.325; // Integral katsayısı
float Kd = 0.35;  // Derivative katsayısı (Şimdilik 0 yapıyoruz, frenlemeyi kesecek)
float integral = 0;
float previous_current = 0; // Hatanın değil, ölçülen akımın değişimini takip edeceğiz

// 1000 PWM'e 5 Saniyede (5000 ms) ulaşmak için ideal ayar:
#define RAMP_DELAY_MS 5     // Her 5 milisaniyede bir artır
#define RAMP_STEP_VALUE 1   // Sadece 1 birim artır

/*// 1000 PWM'e 2 Saniyede (2000 ms) ulaşmak için ideal ayar:
#define RAMP_DELAY_MS 2     // Her 5 milisaniyede bir artır
#define RAMP_STEP_VALUE 1   // Sadece 1 birim artır
*/

#define ADC_MAX_COUNTS              4095.0f
#define ADC_REF_VOLT                3.3f

/* ========================= ACS758 =========================
   Varsayım:
   - sensör ADC'ye direkt gidiyor
   - sensör beslemesi 3.3V
   - 0A çıkışı ~1.65V
   - hassasiyet ~26.4mV/A
*/
#define ACS758_SENSOR_TO_ADC_GAIN   1.0f
#define ACS758_ZERO_VOLT            1.70f
#define ACS758_SENS_V_PER_A         0.0264f

/* ========================= ACS770-100U =========================
   Varsayım:
   - sensör 5V ile besleniyor
   - ADC öncesi direnç bölücü ile 5V -> 3.3V ölçekleniyor
   - unidirectional olduğu için 0A çıkışı ~0.5V
   - hassasiyet ~40mV/A
*/
#define ACS770_SENSOR_TO_ADC_GAIN   0.66f
#define ACS770_ZERO_VOLT            0.5f
#define ACS770_SENS_V_PER_A         0.040f
/*********************************************************************************************/

double termistor_hesapla(uint32_t teperature_adc_value);

long map(long x, long in_min, long in_max, long out_min, long out_max);// arduino map fonksiyonu

uint16_t gazHesapla(uint32_t in_adc);

double current_pid_control(double insted_current,double current_set);
int  ntcAdcOku(void);
uint32_t gazPedalOku(void);
uint8_t voltajOku(void);
float akimOku(void);
void  rpmPidReset(void);
void Ramp_Up(void);



/************************************************************************************************/

volatile bool interrupt_ok    = true;
volatile bool brake_per       = true;
volatile uint16_t adc_buf[4] = {0};  // 0: NTC, 1: akım, 2: voltaj, 3: gaz
volatile bool Astatus         = false;
volatile bool Bstatus         = false;
volatile bool Cstatus         = false;

volatile uint32_t revolationCounter        = 0;
volatile double   revolationTimerMs        = 0;
volatile uint32_t previusRevolationTimerMs = 0;
volatile uint32_t previusİnterruptTime     = 0;
volatile uint32_t rpmValue                 = 0;

volatile uint32_t speed_in_adc   = 0;
volatile int      temperatureValue = 0;
volatile uint8_t  voltageValue   = 0;
volatile float    currentValue   = 0;

volatile uint32_t step     = 0;
volatile bool     step_True = true;

volatile uint8_t  drive_status_val = 0;
volatile bool     FRW_RW     = false;
volatile bool     run_status = true;

volatile double   rpmPidVal  = 0;   // EXTI'de kullanılıyor
volatile uint16_t pwm_value  = 0;
volatile uint16_t duty_value = 0;

double error;
double control_signal=0;

float rpm_set =0; // Hedef hız

uint32_t previusIncreaseTime=0;

CAN_TxHeaderTypeDef TxHeader;
CAN_RxHeaderTypeDef RxHeader;
uint8_t TxData[8];
uint8_t RxData[8];
uint32_t TxMailbox;
