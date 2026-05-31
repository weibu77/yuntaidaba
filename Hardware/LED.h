#ifndef __LED_H
#define __LED_H

#define  Red_ON    		GPIO_SetBits(GPIOC,GPIO_Pin_7)
#define  Red_OFF    	GPIO_ResetBits(GPIOC,GPIO_Pin_7)
#define  White_ON  		GPIO_SetBits(GPIOC,GPIO_Pin_13)
#define  White_OFF  	GPIO_ResetBits(GPIOC,GPIO_Pin_13)



void LED_Init(void);
void LED_ON(void);

#endif
