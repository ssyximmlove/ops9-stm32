#include "imu.h"
#include "usart.h"
#include "delay.h"

#define IMU_DATA_LEN	11

IMU_RX_Data_t	IMU_RX_Data;
IMU_para_t		IMU_para;

uint8_t imu_buffer;
uint8_t imu_receive_data[IMU_DATA_LEN];
uint8_t imu_data_cnt;
uint8_t imu_receive_state;
uint8_t imu_data_sum;

uint8_t reset_z_axis[] = {0xFF, 0xAA, 0x01, 0x00, 0x00};
uint8_t unlock[] = {0xFF, 0xAA, 0x69, 0x88, 0xB5};
uint8_t save[] = {0xFF, 0xAA, 0x00, 0x00, 0x00};

void USART1_IRQHandler(void)
{
  /* USER CODE BEGIN USART1_IRQn 0 */

  /* USER CODE END USART1_IRQn 0 */
  HAL_UART_IRQHandler(&huart1);
  /* USER CODE BEGIN USART1_IRQn 1 */
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1, imu_receive_data, IMU_DATA_LEN); 
  
  /* USER CODE END USART1_IRQn 1 */
}

void IMU_dma_init(void)
{
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1, imu_receive_data, IMU_DATA_LEN);
}

void IMU_zero_angle(void)
{
	HAL_UART_Transmit(&huart1,unlock,sizeof(unlock),10);

	delay_ms(20);
	while(IMU_para.yaw != 0)
	{
		HAL_UART_Transmit(&huart1, reset_z_axis, sizeof(reset_z_axis), 10);
		delay_ms(20);
	}
	HAL_UART_Transmit(&huart1,save,sizeof(save),10);
}



void IMU_check_task(void)
{
	if(IMU_para.get_data_flag == 0)
	{
		IMU_dma_init();
	}
}

void IMU_init(void)
{
	IMU_dma_init();
	IMU_zero_angle();
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	for(int i = 0; i < Size - 10; i++)
	{
		if(imu_receive_data[i] == 0x55 && imu_receive_data[i+1] == 0x53)
		{
			short yaw_raw = (short)((imu_receive_data[i+7] << 8) | imu_receive_data[i+6]);
			IMU_para.yaw = (float)yaw_raw / 32768.0f * PI;
			IMU_para.get_data_flag = 1;
			break;
		}
	}
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1,imu_receive_data, IMU_DATA_LEN);
}


const IMU_para_t *get_imu_para_point(void)
{
	return &IMU_para;
}


