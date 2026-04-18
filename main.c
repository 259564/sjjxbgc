#include "stm32f10x.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#define PWM_PRESCALER   71      
#define PWM_PERIOD      19999   

#define STEPS_PER_DEGREE  4.44f 
#define MOVE_DELAY_MS     500    
#define SMOOTH_STEPS      20     

char RxBuffer[100];
uint8_t RxIndex = 0;

float Current_Angle_A = 90.0f; 
float Current_Angle_B = 90.0f; 
float Current_Angle_C = 90.0f; 
float Current_Angle_D = 90.0f; 
float Current_Angle_E = 90.0f; 
float Current_Angle_F = 30.0f;  

void RCC_Configuration(void);
void GPIO_Configuration(void);
void TIM2_PWM_Configuration(void); 
void TIM3_PWM_Configuration(void); 
void USART3_Configuration(void);
void Set_Servo_Angle(TIM_TypeDef* TIMx, uint8_t Channel, float angle);
void Smooth_Set_Servo_Angle(TIM_TypeDef* TIMx, uint8_t Channel, float current_angle, float target_angle);
void Smooth_Set_Stepper_Angle(float current_angle, float target_angle);
void Parse_And_Execute(char *str);
void Delay_us(uint32_t us);
void Delay_ms(uint32_t ms);
void Go_To_Home_Position(void);
void Return_To_Pickup_Position(void);

int main(void)
{
    RCC_Configuration();
    GPIO_Configuration();
    TIM2_PWM_Configuration();
    TIM3_PWM_Configuration();
    USART3_Configuration();
    
    
    Go_To_Home_Position();

    while (1)
    {
        
    }
}


void Smooth_Set_Servo_Angle(TIM_TypeDef* TIMx, uint8_t Channel, float current_angle, float target_angle)
{
    if(target_angle < 0) target_angle = 0;
    if(target_angle > 180) target_angle = 180;
    
    
    float angle_diff = target_angle - current_angle;
    if(fabs(angle_diff) < 0.1f) 
    {
        
        Set_Servo_Angle(TIMx, Channel, target_angle);
        return;
    }
    
    
    float step_angle = angle_diff / SMOOTH_STEPS;
    
   
    for(int i = 1; i <= SMOOTH_STEPS; i++)
    {
        float intermediate_angle = current_angle + step_angle * i;
        Set_Servo_Angle(TIMx, Channel, intermediate_angle);
        Delay_ms(30);  
    }
}


void Smooth_Set_Stepper_Angle(float current_angle, float target_angle)
{
    if(target_angle < 0) target_angle = 0;
    if(target_angle > 180) target_angle = 180;
    
    float angle_diff = target_angle - current_angle;
    if(fabs(angle_diff) < 0.5f) return;

    
    if(angle_diff > 0)
        GPIO_SetBits(GPIOB, GPIO_Pin_5);   
    else
        GPIO_ResetBits(GPIOB, GPIO_Pin_5); 

    
    int total_steps = (int)(fabs(angle_diff) * STEPS_PER_DEGREE);
    if(total_steps == 0) total_steps = 1;
    
    
    int steps_per_segment = total_steps / SMOOTH_STEPS;
    if(steps_per_segment == 0) steps_per_segment = 1;
    
    
    for(int segment = 0; segment < SMOOTH_STEPS; segment++)
    {
       
        int steps_this_segment = (segment == SMOOTH_STEPS - 1) ? 
                                 (total_steps - steps_per_segment * (SMOOTH_STEPS - 1)) : 
                                 steps_per_segment;
        
        for(int i = 0; i < steps_this_segment; i++)
        {
            GPIO_SetBits(GPIOB, GPIO_Pin_9);
            Delay_us(2000);
            GPIO_ResetBits(GPIOB, GPIO_Pin_9);
            Delay_us(2000);
        }
        
       
        Delay_ms(30);
    }
    
    Current_Angle_A = target_angle;
}


void Go_To_Home_Position(void)
{
    
    Smooth_Set_Stepper_Angle(Current_Angle_A, 90.0f);
    Current_Angle_A = 90.0f;
    Delay_ms(MOVE_DELAY_MS);
    
   
    Smooth_Set_Servo_Angle(TIM3, 1, Current_Angle_B, 90.0f);
    Current_Angle_B = 90.0f;
    Delay_ms(MOVE_DELAY_MS);
    
    
    Smooth_Set_Servo_Angle(TIM2, 1, Current_Angle_C, 90.0f);
    Smooth_Set_Servo_Angle(TIM2, 4, Current_Angle_C, 90.0f);
    Current_Angle_C = 90.0f;
    Delay_ms(MOVE_DELAY_MS);
    
    
    Smooth_Set_Servo_Angle(TIM2, 3, Current_Angle_D, 90.0f);
    Current_Angle_D = 90.0f;
    Delay_ms(MOVE_DELAY_MS);
    
    
    Smooth_Set_Servo_Angle(TIM2, 2, Current_Angle_E, 90.0f);
    Current_Angle_E = 90.0f;
    Delay_ms(MOVE_DELAY_MS);
    
    
    Smooth_Set_Servo_Angle(TIM3, 2, Current_Angle_F, 30.0f);
    Current_Angle_F = 30.0f;
}

void Return_To_Pickup_Position(void)
{
    
    
    Smooth_Set_Servo_Angle(TIM2, 2, Current_Angle_E, 90.0f);
    Current_Angle_E = 90.0f;
    Delay_ms(MOVE_DELAY_MS);
    
   
    Smooth_Set_Servo_Angle(TIM2, 3, Current_Angle_D, 90.0f);
    Current_Angle_D = 90.0f;
    Delay_ms(MOVE_DELAY_MS);
    
   
    Smooth_Set_Servo_Angle(TIM2, 1, Current_Angle_C, 90.0f);
    Smooth_Set_Servo_Angle(TIM2, 4, Current_Angle_C, 90.0f);
    Current_Angle_C = 90.0f;
    Delay_ms(MOVE_DELAY_MS);
    
    
    Smooth_Set_Servo_Angle(TIM3, 1, Current_Angle_B, 90.0f);
    Current_Angle_B = 90.0f;
    Delay_ms(MOVE_DELAY_MS);
    
    
    Smooth_Set_Stepper_Angle(Current_Angle_A, 90.0f);
    Current_Angle_A = 90.0f;
    
   
}

void Delay_us(uint32_t count)
{
    uint32_t i;
    for(i=0; i<count*8; i++) { __NOP(); } 
}

void Delay_ms(uint32_t ms)
{
    for(uint32_t i=0; i<ms; i++)
    {
        Delay_us(1000);
    }
}

void Set_Servo_Angle(TIM_TypeDef* TIMx, uint8_t Channel, float angle)
{
    if(angle < 0) angle = 0;
    if(angle > 180) angle = 180;

    uint16_t pulse = 500 + (uint16_t)(angle * 2000.0f / 180.0f);

    switch(Channel)
    {
        case 1: TIMx->CCR1 = pulse; break;
        case 2: TIMx->CCR2 = pulse; break;
        case 3: TIMx->CCR3 = pulse; break;
        case 4: TIMx->CCR4 = pulse; break; 
    }
}

void Parse_And_Execute(char *str)
{
    
    if(strstr(str, "RETURN") != NULL)
    {
        
        Return_To_Pickup_Position();
        return;
    }
    
    float target_a, target_b, target_c, target_d, target_e, target_f;
    
    if(sscanf(str, "A:%f,B:%f,C:%f,D:%f,E:%f,F:%f", 
              &target_a, &target_b, &target_c, &target_d, &target_e, &target_f) == 6)
    {
        
        
        Smooth_Set_Stepper_Angle(Current_Angle_A, target_a);
        Current_Angle_A = target_a;
        Delay_ms(MOVE_DELAY_MS);
        
        Smooth_Set_Servo_Angle(TIM3, 1, Current_Angle_B, target_b);
        Current_Angle_B = target_b;
        Delay_ms(MOVE_DELAY_MS);
        
        Smooth_Set_Servo_Angle(TIM2, 1, Current_Angle_C, target_c);
        Smooth_Set_Servo_Angle(TIM2, 4, Current_Angle_C, target_c);
        Current_Angle_C = target_c;
        Delay_ms(MOVE_DELAY_MS);
        
        Smooth_Set_Servo_Angle(TIM2, 3, Current_Angle_D, target_d);
        Current_Angle_D = target_d;
        Delay_ms(MOVE_DELAY_MS);
        
        Smooth_Set_Servo_Angle(TIM2, 2, Current_Angle_E, target_e);
        Current_Angle_E = target_e;
        Delay_ms(MOVE_DELAY_MS);
        
        Smooth_Set_Servo_Angle(TIM3, 2, Current_Angle_F, target_f);
        Current_Angle_F = target_f;
    }
}

void USART3_IRQHandler(void)
{
    uint8_t Res;
    if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        Res = USART_ReceiveData(USART3);
        if(Res == '\n') 
        {
            RxBuffer[RxIndex] = '\0';
            Parse_And_Execute(RxBuffer);
            RxIndex = 0; 
        }
        else
        {
            RxBuffer[RxIndex++] = Res;
            if(RxIndex >= 100) RxIndex = 0;
        }
    }
}

void RCC_Configuration(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM3 | RCC_APB1Periph_USART3, ENABLE);
}

void GPIO_Configuration(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10; 
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11; 
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

void TIM2_PWM_Configuration(void)
{
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
    TIM_OCInitTypeDef  TIM_OCInitStructure;

    TIM_TimeBaseStructure.TIM_Period = PWM_PERIOD;
    TIM_TimeBaseStructure.TIM_Prescaler = PWM_PRESCALER;
    TIM_TimeBaseStructure.TIM_ClockDivision = 0;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);

    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 1500;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;

    TIM_OC1Init(TIM2, &TIM_OCInitStructure); 
    TIM_OC2Init(TIM2, &TIM_OCInitStructure); 
    TIM_OC3Init(TIM2, &TIM_OCInitStructure); 
    TIM_OC4Init(TIM2, &TIM_OCInitStructure); 

    TIM_Cmd(TIM2, ENABLE);
}

void TIM3_PWM_Configuration(void)
{
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
    TIM_OCInitTypeDef  TIM_OCInitStructure;

    TIM_TimeBaseStructure.TIM_Period = PWM_PERIOD;
    TIM_TimeBaseStructure.TIM_Prescaler = PWM_PRESCALER;
    TIM_TimeBaseStructure.TIM_ClockDivision = 0;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);

    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 1500;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;

    TIM_OC1Init(TIM3, &TIM_OCInitStructure);
    TIM_OC2Init(TIM3, &TIM_OCInitStructure);
    TIM_Cmd(TIM3, ENABLE);
}

void USART3_Configuration(void)
{
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    USART_InitStructure.USART_BaudRate = 115200;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &USART_InitStructure);

    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    USART_Cmd(USART3, ENABLE);
}