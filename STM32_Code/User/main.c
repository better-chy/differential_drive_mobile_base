/*
* 串口1 与上位机通讯
* 串口2 备用
* 串口3 485总线
* 串口4 串口5 备用
* 串口6 用于打印调试信息 printf() 函数
*/
#include "stm32f4xx.h"
#include "bsp_systick.h" 
#include "bsp_gpio.h"
#include "bsp_uart.h" 
#include "bsp_timer.h"
#include "bsp_can.h"
#if defined(SBUS_UART_DIAGNOSTIC) || defined(SBUS_CHASSIS_CONTROL)
#include "SBUS/SBUS.h"
#endif
#ifdef JY901P_UART_DIAGNOSTIC
#include "JY901P/JY901P.h"
#include <stdio.h>
#endif
#ifdef ZLAC8015D_SINGLE_WHEEL
#include "MOTOR_ZLAC8015D/ZLAC8015D_Console.h"
#endif
#include "bsp_adc.h" 
#include "key.h" 
#include "led.h" 

#include "MOTOR_APSL2DB/MOTOR_APSL2DB.h" 
#include "MOTOR_RMD/MOTOR_RMD.h" 
#include "Battery/Battery.h"
#include "Mick_IO/Mick_IO.h"
#include "MOTOR_Control/MOTOR_Control.h"  
#include "MOTOR_EULER.h" 

#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
#include "mpu6050.h"
#include "IO_IIC.h"
#include "IMU.h"
#include "MickRobot_V3.h"

#include "w25q128.h"

#include "lwip/tcp.h"
#include "netconf.h"
#include "tcp_echoclient.h"
#include "stm32f4x7_phy.h"

extern  __IO uint16_t ADC_ConvertedValue[1]; // AD转换DMA数据存储  用于测量输入电压 若低于24V则报警

extern volatile Battery battery; //电池结构体数据


volatile uint32_t Timer2_Counter2=0; //检测上位机 通讯是否超时
volatile uint32_t Timer2_Counter3=0; //电池读取
volatile uint32_t Timer2_Counter4=0; //IO上传任务
volatile uint32_t Timer2_Counter5=0; // 
volatile uint32_t Timer6_Counter2=0;  // IMU上传
  

volatile uint8_t UART1_Flag;

volatile uint8_t UART3_Flag; //串口6中断标志位  接收电池
volatile uint8_t USART3_RX_BUF[RS485_RX_Len];  // 串口6 接收缓存
extern volatile uint8_t RS485_Recv_Data[RS485_RX_Len];//电池接收数据
 
volatile uint8_t flag_can1 = 0 ,flag_can1_2=0;		 //用于标志是否接收到数据，在中断函数中赋值
volatile uint8_t flag_can2 = 0;		  
//volatile CanTxMsg CAN2_TxMessage;		 //发送缓冲区
volatile CanRxMsg CAN1_RxMessage;		  //接收缓冲区
volatile CanRxMsg CAN2_RxMessage;		  //接收缓冲区
//extern uint8_t data_can[8];

extern volatile moto_measure_t moto_chassis[4];

volatile uint8_t motor_errors_cnt=0; //电机报错次数
volatile uint8_t motor_detect_cnt=0; //电机状态监测次数

// 以太网测试变量
extern __IO uint8_t EthLinkStatus;
__IO uint32_t LocalTime = 0;


static void TIM3_Config(uint16_t period,uint16_t prescaler);
void Main_Delay(unsigned int delayvalue);
void Test_Mick_IO(void);

#ifdef JY901P_UART_DIAGNOSTIC
static void RunJY901PDiagnostic(void)
{
    static JY901P_Sample sample;
    const uint32_t interval_us = 200000u;
    const double degrees_per_count = 180.0 / 32768.0;
    uint32_t last_read = micros() - interval_us;
    uint32_t now;
    JY901P_Result result;
    char line[128];

    My_Config_USART_Init(UART4, 115200u, 0u);
    UART_send_string(UART4, "\r\nJY901P I2C1 PB6=SCL PB7=SDA address=0x50\r\n");
    JY901P_Init();

    for (;;) {
        now = micros();
        if ((uint32_t)(now - last_read) < interval_us) {
            continue;
        }
        last_read = now;
        result = JY901P_ReadSample(&sample);
        if (result == JY901P_OK) {
            snprintf(line, sizeof(line),
                     "IMU t=%lu us Roll=%+.2f Pitch=%+.2f Yaw=%+.2f deg gyro_raw=%d,%d,%d\r\n",
                     (unsigned long)sample.timestamp_us,
                     sample.angle_raw[0] * degrees_per_count,
                     sample.angle_raw[1] * degrees_per_count,
                     sample.angle_raw[2] * degrees_per_count,
                     (int)sample.gyro_raw[0], (int)sample.gyro_raw[1], (int)sample.gyro_raw[2]);
        } else {
            const char *reason;

            switch (result) {
            case JY901P_NO_ACK: reason = "no ACK"; break;
            case JY901P_BUS_BUSY: reason = "bus busy"; break;
            case JY901P_TIMEOUT: reason = "timeout"; break;
            default: reason = "bus error"; break;
            }
            snprintf(line, sizeof(line), "IMU read failed at 0x50: %s\r\n", reason);
        }
        // UART_send_string(UART4, line); //陀螺仪测试数据 串口打印
    }
}
#endif

int main(void)
{
#if defined(SBUS_UART_DIAGNOSTIC)
    Initial_micros();
    SBUS_RunDiagnostic();
    return 0;
#elif defined(JY901P_UART_DIAGNOSTIC)
    Initial_micros();
    RunJY901PDiagnostic();
    return 0;
#elif defined(ZLAC8015D_SINGLE_WHEEL)
    Initial_micros();
    Init_Mick_GPIO();
#ifdef SBUS_CHASSIS_CONTROL
    SBUS_InitReceiver();
#endif
    ZLAC8015D_RunWheelTest();
    return 0;
#else
	uint8_t motor_i=0;
	uint8_t main_counter = 0,IMU_Init_Flag=0;
	uint8_t W25QXX_ID;
	uint8_t W25QXX_SendData[] = "W25Q128读写测试";
	uint8_t W25QXX_Recv[256];
	
	
	SysTick_Init(); //滴答定时器初始化
	Initial_micros(); //TIM2 TIM3级联
	
	Init_Mick_GPIO();// 初始化LED 隔离型输出端口

 
	//上位机通讯 串口1
	My_Config_USART_Init(USART1,115200,1);
	UART_send_string(USART1,"USART1 Chassiss for MickRobot-V3 .....\n");

	//printf 占用串口6
	My_Config_USART_Init(USART6,256000,1);
	UART_send_string(USART6,"USART6 Chassiss for MickRobot-V3 .....\n");
	
	// LED-only diagnostic; stay here before sensor and motor startup.
	Test_Mick_IO();

	// FLASH芯片初始化
	W25QXX_Init();
	W25QXX_ID = W25QXX_ReadID();
	printf("ID:%X\r\n",W25QXX_ID);
	
	// MPU 6050初始化
	printf("Start Init MPU6050 ... \n");
    LED1_FLIP;
	while (mpu_dmp_init() && main_counter<10)
	{
		LED1_FLIP;
		printf("MPU6050 ReInit... \r\n");
		Delay_10us(9000);
		main_counter++;
	}
	if(main_counter<10)
	{
		IMU_Init_Flag = 1;
		printf("MPU6050 Start Success   \r\n");
	}
	else
	{
		printf("MPU6050 Init Failed   \r\n");
	}
	
	// CAN初始化
	printf("CAN1 Init ...\n");	
	CAN_Config(CAN1); //行进电机
	printf("CAN1 Init Successful !\n");	
	
	printf("MOTOR_APSL2DB Init ... \n");
	MOTOR_APSL2DB_Init();
	printf("MOTOR_APSL2DB Init Successful !\n");	
 
    Timer_2to7_Init(TIM6,10*1000);// 10ms
	Timer_start(TIM6);
	
    Timer_2to7_Init(TIM7,50*1000);// 50 ms
	Timer_start(TIM7);
 
	printf("mickrobot-V3 Init seccessful...\n");	
	while(1)
	{
		if(flag_can1)
		{
			flag_can1_2++;
			if(flag_can1_2>3)
			{
				flag_can1_2 = 0;
				LED3_FLIP;
			}
				
			//printf("\nStdId: 0x%x   FMI: 0x%x \n",RxMessage.StdId,RxMessage.FMI); 
			//MOTOR_APSL2DB_PDO_Debug();
			
			if((moto_chassis[0].driver_status != 0x00) //表示有报警
				|| (moto_chassis[1].driver_status != 0x00) 
				|| (moto_chassis[2].driver_status != 0x00) 
				|| (moto_chassis[3].driver_status != 0x00))
			{
				motor_errors_cnt++; //每隔1秒清除一次计数	
				motor_i=0;
				for(motor_i=0;motor_i<4;motor_i++)
				{
					if((moto_chassis[0].driver_status != 0x00)) //表示有报警
					{
						 printf("Motor ID: %d  with warning !!!\n",motor_i);	
						if(((moto_chassis[motor_i].error_code_LSB & 0x80) || (moto_chassis[motor_i].error_code_HSB & 0x08)) 
							&& motor_errors_cnt<10) //驱动器输出短路 
						{
							    printf("Motor ID: %d  is overhead, now clear the error flag with reset APSL2DB\n",motor_i);	
								MOTOR_APSL2DB_Init();
						}
						else
						{
							Set_Isolated_Output(4,1);//红
						}
					}
				}				
			}
			else
			{
				Set_Isolated_Output(4,0);//红
			}
			if(Send_Motor_Message)
				Chassis_Motor_Upload_Message();
			if(Send_Odom_Message)
				Chassis_Odom_Upload_Message();
			flag_can1=0;
		}
		// IMU 数据读取 上传
		if(IMU_Init_Flag && Timer6_Counter2 > 1) //10ms  100HZ 读取DMP
		{
			IMU_Routing();	
			if(Send_IMU_Message)
			{
				IMU_Upload_Message();	
			}
			Timer6_Counter2=0;
		}
		
		// -----IO 状态上传
		if(Timer2_Counter4>= 20*1) //1秒读取一次 IO状态
		{
			Isolated_IO_Upload_Message();
			Timer2_Counter4=0;
		}
		
		//------电机状态监测
		if(Timer2_Counter5>= 20*1) //1秒读取一次电机状态
		{
			Timer2_Counter5=0;
			
			motor_errors_cnt=0;  //电机报警次数清零
			
			motor_detect_cnt++;
			if(motor_detect_cnt<5)
				APS_L2DB_Read_Temp(motor_detect_cnt);
			else
			{
				motor_detect_cnt =0;
				if((moto_chassis[0].Temp >= 60) //表示有报警
					|| (moto_chassis[1].Temp >= 60) 
					|| (moto_chassis[2].Temp >= 60) 
					|| (moto_chassis[3].Temp >= 60))
				{
					printf("Motor ID 1-4 tempture: %d, %d, %d, %d \n",moto_chassis[0].Temp,moto_chassis[1].Temp,moto_chassis[2].Temp,moto_chassis[3].Temp);	
					Set_Isolated_Output(4,0);//红
				}
			}
		}
	}
#endif
}

 //延时函数 6.3ms
void Main_Delay(unsigned int delayvalue)
{
	unsigned int i;
	while(delayvalue-->0)
	{	
		i=5000;
		while(i-->0);
	}
}

void Test_Mick_IO(void)
{
    Set_Isolated_Output(1, 0);
    Set_Isolated_Output(2, 0);
    Set_Isolated_Output(3, 0);
    Set_Isolated_Output(4, 0);
    BUZZER_OFF;

    UART_send_string(USART1, "LED-only diagnostic: isolated outputs and buzzer OFF.\r\n");
    UART_send_string(USART6, "LED-only diagnostic: isolated outputs and buzzer OFF.\r\n");
    while(1)
    {
        LED1_FLIP;
        LED2_FLIP;
        LED3_FLIP;
        Delay_10ms(50); // Toggle every 500 ms; full blink period is 1 second.
    }
}
