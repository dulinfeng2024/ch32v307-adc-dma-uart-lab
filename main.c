#include "debug.h"
#include <stdio.h>
#define ADC_CH_NUM 2 /* 两个采集通道 */
#define SAMPLE_ROUNDS 8 /* 每通道采样 8 次做均值滤波 */
#define ADC_BUF_LEN (ADC_CH_NUM * SAMPLE_ROUNDS)
volatile u16 adcBuf[ADC_BUF_LEN] = {0};
/* ---------- ADC 引脚：PA0、PA1 模拟输入 ---------- */
void ADC_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6); /* ADC 时钟 144M/6 = 24MHz */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}
/* ---------- DMA1 通道 1：ADC1 循环搬运 ---------- */
void DMA1_Init(void)
{
    DMA_InitTypeDef DMA_InitStructure = {0};
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    DMA_DeInit(DMA1_Channel1);
    DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)&ADC1->RDATAR;
    DMA_InitStructure.DMA_MemoryBaseAddr = (u32)adcBuf;
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;
    DMA_InitStructure.DMA_BufferSize = ADC_BUF_LEN;
    DMA_InitStructure.DMA_PeripheralInc =
        DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize =
        DMA_PeripheralDataSize_HalfWord;
    DMA_InitStructure.DMA_MemoryDataSize =
        DMA_MemoryDataSize_HalfWord;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Circular;
    DMA_InitStructure.DMA_Priority = DMA_Priority_High;
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel1, &DMA_InitStructure);
    DMA_Cmd(DMA1_Channel1, ENABLE);
}





/* ---------- ADC1：双通道扫描 + 连续转换 ---------- */
void ADC1_Init(void)
{
   ADC_InitTypeDef ADC_InitStructure = {0};
   ADC_DeInit(ADC1);
   ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
   ADC_InitStructure.ADC_ScanConvMode        = ENABLE;
   ADC_InitStructure.ADC_ContinuousConvMode = ENABLE;
   ADC_InitStructure.ADC_ExternalTrigConv =
       ADC_ExternalTrigConv_None;
   ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
   ADC_InitStructure.ADC_NbrOfChannel = ADC_CH_NUM;
   ADC_Init(ADC1, &ADC_InitStructure);
   ADC_RegularChannelConfig(ADC1, ADC_Channel_0, 1,
                             ADC_SampleTime_55Cycles5);
   ADC_RegularChannelConfig(ADC1, ADC_Channel_1, 2,
                             ADC_SampleTime_55Cycles5);
   ADC_DMACmd(ADC1, ENABLE);
   ADC_Cmd(ADC1, ENABLE);
   /* 上电校准，校准不做完转换结果不准 */
   ADC_ResetCalibration(ADC1);
   while (ADC_GetResetCalibrationStatus(ADC1));
   ADC_StartCalibration(ADC1);
   while (ADC_GetCalibrationStatus(ADC1));
   ADC_SoftwareStartConvCmd(ADC1, ENABLE);
}
/* ---------- UART1：115200 8N1 ---------- */
void UART1_Init(u32 baudrate)
{
   GPIO_InitTypeDef GPIO_InitStructure = {0};
   USART_InitTypeDef USART_InitStructure = {0};
   RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                          RCC_APB2Periph_USART1, ENABLE);
   GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
   GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
   GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
   GPIO_Init(GPIOA, &GPIO_InitStructure);
   GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
   GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
   GPIO_Init(GPIOA, &GPIO_InitStructure);
   USART_InitStructure.USART_BaudRate = baudrate;
   USART_InitStructure.USART_WordLength = USART_WordLength_8b;
   USART_InitStructure.USART_StopBits = USART_StopBits_1;
   USART_InitStructure.USART_Parity = USART_Parity_No;
   USART_InitStructure.USART_HardwareFlowControl =
       USART_HardwareFlowControl_None;
   USART_InitStructure.USART_Mode =
       USART_Mode_Tx | USART_Mode_Rx;
   USART_Init(USART1, &USART_InitStructure);
   USART_Cmd(USART1, ENABLE);
}



/* ---------- 发一个字节，等发送寄存器空再写 ---------- */
void UART_SendData8(u8 dat)
{
   while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
   USART_SendData(USART1, dat);
}
/* ---------- printf 重定向到串口 1 ---------- */
int fputc(int ch, FILE *f)
{
   UART_SendData8((u8)ch);
   return ch;
}
/* ---------- 某个通道多次采样求平均（均值滤波） ---------- */
u16 Adc_Filter(u16 *buf, u8 len)
{
   u16 sum = 0;
   u8 i;
   if (len == 0) return 0;
   for (i = 0; i < len; i++)
       sum += buf[i];
   return sum / len;
}
/* ---------- 取指定通道的滤波结果 ---------- */
u16 Adc_GetChannel(u8 ch)
{
   u16 temp[SAMPLE_ROUNDS];
   u8 i;
   if (ch >= ADC_CH_NUM) return 0;
   for (i = 0; i < SAMPLE_ROUNDS; i++)
       temp[i] = adcBuf[i * ADC_CH_NUM + ch];
   return Adc_Filter(temp, SAMPLE_ROUNDS);
}





int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SystemCoreClockUpdate();
    ADC_GPIO_Init();
    DMA1_Init();
    ADC1_Init();
    UART1_Init(115200);
    while (1)
    {
        /* 先确认这一轮 DMA 已经搬完，再取缓冲区里的新数据 */
        if (DMA_GetFlagStatus(DMA1_FLAG_TC1) != RESET)
        {
            DMA_ClearFlag(DMA1_FLAG_TC1);
            printf("CH0:%d CH1:%d\r\n",
                   Adc_GetChannel(0), Adc_GetChannel(1));
        }
        Delay_Ms(200);
    }
}

