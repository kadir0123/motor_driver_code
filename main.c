/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include "stdbool.h"
#include "stdio.h"
#include "math.h"
#include <stdint.h>
#include <DEGISKENLER.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

CAN_HandleTypeDef hcan;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */

// NT İLE SICAKLIK HESAPLKAMA KODU
double termistor_hesapla(uint32_t teperature_adc_value) {

	// SIFIRA BÖLME KORUMASI BURAYA EKLENDİ
    if (teperature_adc_value == 0)
	   return 0;

	double temp;
	temp = log(((40960000 / teperature_adc_value) - 10000));
	temp = 1
			/ (0.001129148
					+ (0.000234125 + (0.0000000876741 * temp * temp)) * temp);
	temp = temp - 273.15;
	return temp;
}

long map(long x, long in_min, long in_max, long out_min, long out_max) {
	return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
/*
uint16_t gazHesapla(uint32_t in_adc) {
	if (in_adc > gaz_ofseti) {
		if (pwm_value < map(in_adc - gaz_ofseti, 0, MAX_GAS_ADC, 0, 1000)
				&& run_status) {
			if (HAL_GetTick() - previusIncreaseTime >= 1) {
				if (HAL_GPIO_ReadPin(TUN_GPIO_Port, TUN_Pin)) {
					pwm_value += 3;
				} else {
					pwm_value += 2;
				}

				previusIncreaseTime = HAL_GetTick();
			}
		} else {
			pwm_value = (uint16_t) map(in_adc - gaz_ofseti, 0, MAX_GAS_ADC, 0, 1000);
		}
		if (pwm_value >= MAX_PWM_VALUE) {
			pwm_value = MAX_PWM_VALUE;
		}

		return pwm_value; // ADC DEĞERİNİ İSTENİLEN RPM DEĞERİNE DÖNÜŞTÜRÜYORUZ.
	} else {
		return 0;
	}
}*/

uint16_t gazHesapla(uint32_t in_adc) {
    uint16_t target_pwm = (uint16_t) map(in_adc - gaz_ofseti, 0, MAX_GAS_ADC, 0, 1000);

    if (in_adc > gaz_ofseti) {
        // Hedef PWM mevcut PWM'den büyükse ve araç "run" durumundaysa
        if (pwm_value < target_pwm && run_status) {

            // Zaman kontrolü: 1ms yerine RAMP_DELAY_MS kullanıyoruz
            if (HAL_GetTick() - previusIncreaseTime >= RAMP_DELAY_MS) {

                // İnce ayar: TUN pini (Mod seçimi) durumuna göre ivmelenme hızı
                if (HAL_GPIO_ReadPin(TUN_GPIO_Port, TUN_Pin)) {
                    pwm_value += (RAMP_STEP_VALUE + 1); // Spor mod: Daha hızlı artış
                } else {
                    pwm_value += RAMP_STEP_VALUE;       // Ekonomi mod: Daha yavaş artış
                }

                previusIncreaseTime = HAL_GetTick();
            }
        }
        else {
            // Eğer kullanıcı gazı bırakıyorsa, PWM hedefe hemen düşebilir
            // veya motorun aniden yığılmaması için buraya da bir düşüş rampası eklenebilir.
            pwm_value = target_pwm;
        }

        // Sınır kontrolü
        if (pwm_value >= MAX_PWM_VALUE) {
            pwm_value = MAX_PWM_VALUE;
        }

        return pwm_value;
    } else {
        return 0;
    }
}



void rpmPidReset(void) {
	integral = 0;
	previous_current = 0;
}
/////////////////////////////////////////////////////////////////////////////////////////Yeni


double current_pid_control(double insted_current, double current_set) {

	error = current_set - insted_current; // Hata hesapla

	integral += error; // Hatanın integralini hesapla

	/*if (integral >= 8000) {
		integral = 8000;
	}*/

	//    yeni
		if (integral >= 8000) {
			integral = 8000;
		} else if (integral <= -8000) {
			integral = -8000; // İntegralin eksi yönde de şişmesini engelle
		}


	double derivative = insted_current - previous_current;// TÜREV DARBESİ ÖNLEME: Hatanın değil, ölçülen akımın türevi alınır!
	//double derivative = error - previous_error; // Hatanın türevini hesapla

	// PID denklemi
	control_signal = Kp * error + Ki * integral - Kd * derivative;

/*
	// Türev darbesini önlemek için ölçülen değerin türevini al
	double derivative = insted_current - previous_current;

		// PID denklemi (Türev ölçümden alındığı için aradaki işaret eksi olur)
		control_signal = (Kp * error) + (Ki * integral) - (Kd * derivative);
*/
	if (control_signal > MAX_PID_VALUE) {
		control_signal = MAX_PID_VALUE;
	} else if (control_signal < 0) {
		control_signal = 0;
		//integral = 0;yeni düzende bunu sil
	}
	previous_current = insted_current;
	//previous_error = error; // Bir sonraki döngü için önceki hatayı sakla
	return control_signal / 1000.0;
}

/////////////////////////////////////////////////////////////////////////////////

int ntcAdcOku(void) {

	uint32_t temperature_adc = adc_buf[0];   // DMA buffer’dan oku
    return (int)termistor_hesapla(temperature_adc);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {

	if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK) {

		if (RxData[0] == 0x124) //rx ilk byte bizim adresimizse yani mesaj bize gelmişse
				{

		}

	}
}

void CAN_FilterConfig(void) {
	CAN_FilterTypeDef sFilterConfig;

	sFilterConfig.FilterBank = 0;
	sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
	sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
	sFilterConfig.FilterIdHigh = 0x0000;
	sFilterConfig.FilterIdLow = 0x0000;
	sFilterConfig.FilterMaskIdHigh = 0x0000;
	sFilterConfig.FilterMaskIdLow = 0x0000;
	sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO0;
	sFilterConfig.FilterActivation = ENABLE;

	if (HAL_CAN_ConfigFilter(&hcan, &sFilterConfig) != HAL_OK) {
		Error_Handler(); // filtre hatası
	}
}

void CAN_SendMessage() {
	TxData[0] = (uint8_t) rpmValue;
	TxData[1] = (uint8_t) ((uint16_t) rpmValue >> 8); // ilk 2 byte rmp TxData[0]low byte TxData[1] high byte
	TxData[2] = drive_status_val; // TxData[2] sürüş durumları bilgileri yer almakta 0. bit voltaj hatası hatası 1.hal sensör hatası 2. bit sıcaklık hatası 3. bit akım hatası 4. bit ileri geri 5. bit hareket halinde vites değişme acil stop. 6. bit kalkış modu 7. bit sürüş başladı modu
	TxData[3] = (uint8_t) temperatureValue;
	TxData[4] = (uint8_t) ((uint16_t) temperatureValue >> 8); //// ilk 3. ve 4. byte  byte temperatureValue TxData[3]low byte TxData[4] high byte
	TxData[5] = (uint8_t) voltageValue; //5. byte voltaj değeri
	TxData[6] = (uint8_t) currentValue; //6. byte akım değeri
	TxData[7] = 0b11111111; //0xffff
	CAN_TxHeaderTypeDef TxHeader;
	uint32_t TxMailbox;
	TxHeader.StdId = 0x124; //id isteğe göre değişebilir
	TxHeader.ExtId = 0;
	TxHeader.RTR = CAN_RTR_DATA;
	TxHeader.IDE = CAN_ID_STD;
	TxHeader.DLC = 8;
	TxHeader.TransmitGlobalTime = DISABLE;

	HAL_CAN_AddTxMessage(&hcan, &TxHeader, TxData, &TxMailbox);

}

void surus_kontrol(void) {
	if (speed_in_adc >= gaz_ofseti)

	{

		if (speed_in_adc >= (gaz_ofseti + 10)) {
			rpm_set = gazHesapla(speed_in_adc);
			if (HAL_GPIO_ReadPin(TUN_GPIO_Port, TUN_Pin)) {
				rpmPidVal = rpm_set * current_pid_control((double) currentValue,
				BOOST_CURRENT * (rpm_set / MAX_PWM_VALUE));
				//rpmPidVal = rpm_set;

			} else {
				rpmPidVal = rpm_set * current_pid_control((double) currentValue,
				MAX_CURRENT * (rpm_set / MAX_PWM_VALUE));
				//rpmPidVal = rpm_set;
			}

			if (voltageValue > 180 || voltageValue < 15) { //gerilim aralık dışında ise kapat
				HAL_GPIO_WritePin(MSFT_SD_GPIO_Port, MSFT_SD_Pin, 1); // over current yani aşırı akım  interruptı
				drive_status_val |= 0b00000001; //ilk bit voltaj hatası olarak döner. silemk için hazı tekrar bas çek
			}
			if ((!HAL_GPIO_ReadPin(SEN_A_GPIO_Port, SEN_A_Pin)
					&& !HAL_GPIO_ReadPin(SEN_B_GPIO_Port, SEN_B_Pin)
					&& !HAL_GPIO_ReadPin(SEN_C_GPIO_Port, SEN_C_Pin))
					|| (HAL_GPIO_ReadPin(SEN_A_GPIO_Port, SEN_A_Pin)
							&& HAL_GPIO_ReadPin(SEN_B_GPIO_Port, SEN_B_Pin)
							&& HAL_GPIO_ReadPin(SEN_C_GPIO_Port, SEN_C_Pin))) {
				HAL_GPIO_WritePin(MSFT_SD_GPIO_Port, MSFT_SD_Pin, 1);
				drive_status_val |= 0b00000010; //ikinci bit sensör bağlantı hatası olarak döner.
			}

			if (temperatureValue >= 70) {
				HAL_GPIO_WritePin(MSFT_SD_GPIO_Port, MSFT_SD_Pin, 1); // over current yani aşırı akım  interruptı
				drive_status_val |= 0b00000100; //üçüncü bit aşırı ısınma hatası olarak döner
			}

			if (currentValue >= 60) {
				HAL_GPIO_WritePin(MSFT_SD_GPIO_Port, MSFT_SD_Pin, 1); // over current yani aşırı akım  interruptı
				drive_status_val |= 0b00001000; //dördüncü bit aşırı akım hatası olarak döner.
			}

		}

		if (!run_status) {
			drive_status_val = 0b00000000;
			run_status = true;
			HAL_GPIO_WritePin(MSFT_SD_GPIO_Port, MSFT_SD_Pin, 0); //
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL
			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL
			if (rpmValue == 0) {

				FRW_RW = HAL_GPIO_ReadPin(FR_RW_GPIO_Port, FR_RW_Pin);

				if (FRW_RW) {
					drive_status_val |= 0b00010000;
				} else {
					drive_status_val &= 0b11101111;
				}
			}
			drive_status_val |= 0b10000000; //8. ci bit sürüş başlatıldı demek
		}
		if (rpmValue < 15) {
			Ramp_Up();
			drive_status_val |= 0b01000000; //7. ci bit kalkış modunda demek
		} else {
			drive_status_val &= 0b10111111; //7. ci biti 0 yapıp kalkışın bittiğini onaylıyoruz kalkış modunda demek
		}

		if (FRW_RW != HAL_GPIO_ReadPin(FR_RW_GPIO_Port, FR_RW_Pin)) {
			HAL_GPIO_WritePin(MSFT_SD_GPIO_Port, MSFT_SD_Pin, 1); // over current yani aşırı akım  interruptı
			drive_status_val |= 0b00100000; //5. BİT SÜRÜŞ SIRASINDA VİTES DEĞİŞTİ.
		}

	} else if (run_status) {
		pwm_value=0;
		rpm_set = 0;
		rpmPidVal = 0;
		rpmPidReset();
		rpmPidVal = current_pid_control(0, 0);
		drive_status_val &= 0b01111111;
		HAL_GPIO_WritePin(MSFT_SD_GPIO_Port, MSFT_SD_Pin, 1); // over current yani aşırı akım  interruptı
		run_status = false;
		HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=L
		HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=L
		__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=L
		__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=L
		HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=H
		__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=H PWM

	}

}

void Ramp_Up(void) { //KALKI�? KÖR SÜRME
	if (rpmValue < 15) {
		step = 0;
		step |= Astatus = HAL_GPIO_ReadPin(SEN_A_GPIO_Port, SEN_A_Pin); //HAL DURUMU KONTROL ET
		step = step << 1;
		step |= Bstatus = HAL_GPIO_ReadPin(SEN_B_GPIO_Port, SEN_B_Pin); //HAL DURUMU KONTROL ET
		step = step << 1;
		step |= Cstatus = HAL_GPIO_ReadPin(SEN_C_GPIO_Port, SEN_C_Pin); //HAL DURUMU KONTROL ET
		brake_per = HAL_GPIO_ReadPin(BRAKE_GPIO_Port, BRAKE_Pin);
		if (HAL_GPIO_ReadPin(BRAKE_GPIO_Port, BRAKE_Pin)) {
			step = 0;
			pwm_value = duty_value = 0;
		} else {
			duty_value = (uint32_t) rpmPidVal;
		}
		if (FRW_RW) {
			switch (step) {

			case 1:
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=L
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=0
				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=L
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 1); //BL=1
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,duty_value); //CH=H PWM

				break;
			case 2:
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=0
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=0
				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=0
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 1); //AL=1
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,duty_value); //BH=H PWM

				break;
			case 3:
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=0
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=0
				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=0
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 1); //AL=1
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,duty_value); //CH=H PWM

				break;
			case 4:
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=0
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=0
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=0
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=0
				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 1); //CL=1
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,duty_value); //AH=H PWM

				break;
			case 5:
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=0
				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=0
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=0
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 1); //BL=1
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,duty_value); //AH=H PWM

				break;
			case 6:
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=L
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=L
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=L
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=L
				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 1); //CL=H
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,duty_value); //BH=H PWM

				break;
			default:

				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=L
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=L
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=L
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=L
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=H
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=H PWM

				break;

			}
		} else {
			switch (step) {

			case 1:
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=L
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=L
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=L
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=L
				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 1); //CL=H
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,duty_value); //BH=H PWM
				break;
			case 2:
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=0
				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=0
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=0
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 1); //BL=1
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,duty_value); //AH=H PWM
				break;
			case 3:
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=0
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=0
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=0
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=0
				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 1); //CL=1
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,duty_value); //AH=H PWM
				break;
			case 4:
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=0
				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=0
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=0
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 1); //AL=1
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,duty_value); //CH=H PWM
				break;
			case 5:
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=0
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=0
				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=0
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 1); //AL=1
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,duty_value); //BH=H PWM

				break;
			case 6:
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=L
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=0
				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=L
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 1); //BL=1
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,duty_value); //CH=H PWM

				break;
			default:

				HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=L
				HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=L
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=L
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=L
				HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=H
				__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=H PWM

				break;

			}
		} //ELSE END

	}
}

/*float akimOku(void) {

	uint32_t raw = adc_buf[1];    // DMA buffer'dan tek örnek al
    current_adc += raw;

	filterCounter++;
	if (filterCounter >= 20) {
		filtred_current = current_adc / filterCounter;
		current_adc = 0;
		filterCounter = 0;
	}

	if (filtred_current > 80) {
		return ((filtred_current -80) / 40.194);
	} else {
		return 0;
	}

}*/

float akimOkuAcs758(void) {

    uint32_t raw = adc_buf[1];    // ACS758 analog çıkışı DMA buffer'da 2. kanal

    float v_adc    = ((float)raw * ADC_REF_VOLT) / ADC_MAX_COUNTS;
    float v_sensor = v_adc / ACS758_SENSOR_TO_ADC_GAIN;
    float current  = (v_sensor - ACS758_ZERO_VOLT) / ACS758_SENS_V_PER_A;

    if (current < 0.0f) {
        current = 0.0f;
    }

    // IIR Düşük Geçiren Filtre (Her 1 ms'de yumuşak güncellenir)
        // %10 yeni okuma, %90 önceki değer ağırlığı
    static float current_filtered = 0.0f;
    current_filtered = (current_filtered * 0.90f) + (current * 0.10f);

    return current_filtered;
}


float akimOkuAcs770(void) {

    uint32_t raw = adc_buf[1];    // ACS770-100U analog çıkışı DMA buffer'da 2. kanal

    float v_adc    = ((float)raw * ADC_REF_VOLT) / ADC_MAX_COUNTS;
    float v_sensor = v_adc / ACS770_SENSOR_TO_ADC_GAIN;
    float current  = (v_sensor - ACS770_ZERO_VOLT) / ACS770_SENS_V_PER_A;

    if (current < 0.0f) {
        current = 0.0f;
    }

    // IIR Düşük Geçiren Filtre (Her 1 ms'de yumuşak güncellenir)
    // %10 yeni okuma, %90 önceki değer ağırlığı
    static float current_filtered = 0.0f;
    current_filtered = (current_filtered * 0.90f) + (current * 0.10f);

    return current_filtered;
}



uint8_t voltajOku(void)
{
    uint32_t in_voltage_adc = adc_buf[2];   // DMA buffer'dan oku
    return (uint8_t)(in_voltage_adc * 0.080f);
}


uint32_t gazPedalOku(void)
{
    return adc_buf[3];   // DMA buffer'dan direkt oku
}

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	interrupt_ok = false; // diğer fonsiyonlar için interrupt bildirimi
	if (HAL_GPIO_ReadPin(OV_CURRENT_GPIO_Port, OV_CURRENT_Pin)) {
		HAL_GPIO_WritePin(MSFT_SD_GPIO_Port, MSFT_SD_Pin, 1); // over current yani aşırı akım  interruptı
		drive_status_val |= 0b00001000; //dördüncü bit aşırı akım hatası olarak döner.

	}

	step = 0;
	step |= Astatus = HAL_GPIO_ReadPin(SEN_A_GPIO_Port, SEN_A_Pin); //HAL DURUMU KONTROL ET
	step = step << 1;
	step |= Bstatus = HAL_GPIO_ReadPin(SEN_B_GPIO_Port, SEN_B_Pin); //HAL DURUMU KONTROL ET
	step = step << 1;
	step |= Cstatus = HAL_GPIO_ReadPin(SEN_C_GPIO_Port, SEN_C_Pin); //HAL DURUMU KONTROL ET

	if (step == 6) {
		step_True = true;
	}
	if (step == 1 && step_True) {
		step_True = false;
		revolationCounter++;
		if (revolationCounter >= 10) {
			revolationTimerMs = HAL_GetTick() - previusRevolationTimerMs;
			previusRevolationTimerMs = HAL_GetTick();
			if (revolationTimerMs > 0)
			    rpmValue = 600000 / (revolationTimerMs * MOTOR_KUTUP_SAYISI);

			revolationCounter = 0;

		}

	}
	if (HAL_GPIO_ReadPin(BRAKE_GPIO_Port, BRAKE_Pin)) {
		step = 0;
		pwm_value = duty_value = 0;
	} else {
		duty_value = (uint32_t) rpmPidVal;
	}
	if (FRW_RW) {
		switch (step) {

		case 1:
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=L
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=0
			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=L
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 1); //BL=1
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,duty_value); //CH=H PWM

			break;
		case 2:
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=0
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=0
			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=0
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 1); //AL=1
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,duty_value); //BH=H PWM

			break;
		case 3:
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=0
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=0
			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=0
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 1); //AL=1
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,duty_value); //CH=H PWM

			break;
		case 4:
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=0
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=0
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=0
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=0
			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 1); //CL=1
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,duty_value); //AH=H PWM

			break;
		case 5:
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=0
			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=0
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=0
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 1); //BL=1
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,duty_value); //AH=H PWM

			break;
		case 6:
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=L
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=L
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=L
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=L
			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 1); //CL=H
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,duty_value); //BH=H PWM

			break;
		default:

			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=L
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=L
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=L
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=L
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=H
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=H PWM

			break;

		}
	} else {
		switch (step) {

		case 1:
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=L
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=L
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=L
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=L
			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 1); //CL=H
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,duty_value); //BH=H PWM
			break;
		case 2:
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=0
			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=0
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=0
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 1); //BL=1
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,duty_value); //AH=H PWM
			break;
		case 3:
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=0
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=0
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=0
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=0
			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 1); //CL=1
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,duty_value); //AH=H PWM
			break;
		case 4:
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=0
			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=0
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=0
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 1); //AL=1
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,duty_value); //CH=H PWM
			break;
		case 5:
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=0
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=0
			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=0
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 1); //AL=1
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,duty_value); //BH=H PWM

			break;
		case 6:
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=L
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=0
			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=0
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=L
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 1); //BL=1
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,duty_value); //CH=H PWM

			break;
		default:

			HAL_GPIO_WritePin(C_L_IN_GPIO_Port, C_L_IN_Pin, 0); //CL=L
			HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, 0); //AL=L
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0); //BH=L
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0); //CH=L
			HAL_GPIO_WritePin(B_L_IN_GPIO_Port, B_L_IN_Pin, 0); //BL=H
			__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0); //AH=H PWM

			break;

		}
	} //ELSE END

	previusİnterruptTime = HAL_GetTick();
	//interrupt_ok = true; //diğer fonksiyonların çalışmaya devam edebilmesi için interrupt bildirimi

}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_CAN_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM2) {
	  brake_per = HAL_GPIO_ReadPin(BRAKE_GPIO_Port, BRAKE_Pin);

	  if (HAL_GetTick() - previusİnterruptTime >= 100) {
		  rpmValue = 0;
	  }
	  speed_in_adc = gazPedalOku();
	 // currentValue = akimOku();
	 currentValue = akimOkuAcs758();
	 //currentValue = akimOkuAcs770();
	  surus_kontrol();
    // 1ms işler
  } else if (htim->Instance == TIM3) {
    // 200ms işler
	  temperatureValue = ntcAdcOku();
	  voltageValue = voltajOku();
	  CAN_SendMessage();
	  HAL_GPIO_TogglePin(TEST_LED_GPIO_Port, TEST_LED_Pin);
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_CAN_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buf, 4);
    HAL_CAN_Start(&hcan);
	HAL_TIM_Base_Start_IT(&htim2);
	HAL_TIM_Base_Start_IT(&htim3);
	HAL_GPIO_WritePin(MSFT_SD_GPIO_Port, MSFT_SD_Pin, 1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);


	// CAN_FilterConfig();

	// HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1) {







    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	}
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV8;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 4;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief CAN Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */

  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */

  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 18;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_2TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = DISABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = ENABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */

  /* USER CODE END CAN_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 5;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 1000;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 7199;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 1999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(TEST_LED_GPIO_Port, TEST_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(A_L_IN_GPIO_Port, A_L_IN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, B_L_IN_Pin|C_L_IN_Pin|MSFT_SD_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : TEST_LED_Pin */
  GPIO_InitStruct.Pin = TEST_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(TEST_LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : A_L_IN_Pin */
  GPIO_InitStruct.Pin = A_L_IN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(A_L_IN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : B_L_IN_Pin C_L_IN_Pin */
  GPIO_InitStruct.Pin = B_L_IN_Pin|C_L_IN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : SEN_C_Pin SEN_B_Pin SEN_A_Pin */
  GPIO_InitStruct.Pin = SEN_C_Pin|SEN_B_Pin|SEN_A_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : TUN_Pin */
  GPIO_InitStruct.Pin = TUN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(TUN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : FR_RW_Pin BRAKE_Pin */
  GPIO_InitStruct.Pin = FR_RW_Pin|BRAKE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : OV_CURRENT_Pin */
  GPIO_InitStruct.Pin = OV_CURRENT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(OV_CURRENT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : MSFT_SD_Pin */
  GPIO_InitStruct.Pin = MSFT_SD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MSFT_SD_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  HAL_NVIC_SetPriority(TIM2_IRQn, 1, 0);   // 1ms kontrol
  HAL_NVIC_EnableIRQ(TIM2_IRQn);

  HAL_NVIC_SetPriority(TIM3_IRQn, 3, 0);   // 200ms CAN/LED
  HAL_NVIC_EnableIRQ(TIM3_IRQn);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
	HAL_GPIO_WritePin(MSFT_SD_GPIO_Port, MSFT_SD_Pin, 1); // over current yani aşırı akım  interruptı
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1) {

	}
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
	HAL_GPIO_WritePin(MSFT_SD_GPIO_Port, MSFT_SD_Pin, 1);
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
