#include <stdint.h>
#include "TM4C123GH6PM.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

typedef enum {
	IDLE_OPEN,
	IDLE_CLOSED,
	OPENING,
	CLOSING,
	STOPPED_MIDWAY,
	REVERSING
}GATE_STATE;

typedef enum {
	Manual,
	One_Touch
}Modes;
typedef struct
{
    uint8_t source;   // DRIVER or SECURITY
    uint8_t action;   // OPEN or CLOSE

} GateCommand;

uint8_t release[4] = {1, 1, 1, 1};
Modes mode=Manual;
GATE_STATE gate_state = IDLE_CLOSED;
uint8_t gate_source=2;


SemaphoreHandle_t inputWake;
SemaphoreHandle_t safetyWake;
SemaphoreHandle_t gateMutex;

QueueHandle_t actionQueue;




volatile uint32_t status;

void GPIOB_Handler(void)
{
    static TickType_t xLastButtonPressTick = 0; 
    
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
		if(GPIOB->MIS==(1<<0 | 1<<1))
		{
			return;
		}
		if(GPIOB->MIS==(1<<2 | 1<<3))
		{
			return;
		}
    status = GPIOB->MIS;
    
    GPIOB->ICR = status; 

    TickType_t xCurrentTick = xTaskGetTickCountFromISR();

    if( (xCurrentTick - xLastButtonPressTick) > pdMS_TO_TICKS(50) ) 
    {
        xLastButtonPressTick = xCurrentTick; // Update the timestamp
        
        if(status == (1<<6) && gate_state == CLOSING){
            xSemaphoreGiveFromISR(safetyWake, &xHigherPriorityTaskWoken);
        }
        else if(status != (1<<6)){
            xSemaphoreGiveFromISR(inputWake, &xHigherPriorityTaskWoken);
        }
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}


void input(void *pvParameters){
	
	while(1){
		if(xSemaphoreTake(inputWake, portMAX_DELAY)){
			//driver 1 security 0
			//close 0 open 1
			GateCommand cmd;
			if(status == (1<<0)){
				release[2]=(GPIOB->DATA & (1<<0)) ? 1 : 0;
				cmd.source = 1;
				cmd.action = 0;
			}else if(status == (1<<1)){
				release[3] = (GPIOB->DATA & (1<<1)) ? 1 : 0;				
				cmd.source = 1;
				cmd.action = 1;
			}else if(status == (1 << 2)){
				release[0] = (GPIOB->DATA & (1<<2)) ? 1 : 0;
				cmd.source = 0;
				cmd.action = 0;
			}else if(status == (1<<3)){
				release[1] = (GPIOB->DATA & (1<<3)) ? 1 : 0;
				cmd.source = 0;
				cmd.action = 1;
			}else if(status == (1<<4)){
				cmd.source = 2;
				cmd.action = 0;
			}else if(status == (1<<5)){
				cmd.source = 2;
				cmd.action = 1;
			}
			if(cmd.source==0){
				xQueueSendToFront(actionQueue, &cmd, portMAX_DELAY);
			}
			else{
				xQueueSendToBack(actionQueue, &cmd, portMAX_DELAY);	
			}				
			
			
		}
	}
	
}

void gateCtrl(void * pvParameters){
	while(1){
		GateCommand cmd;
		if(xQueueReceive(actionQueue, &cmd, portMAX_DELAY)){
			uint8_t action=cmd.action;
			if(mode==One_Touch){
			if(cmd.source==0){
				
				if(action==0){
					xSemaphoreTake(gateMutex,portMAX_DELAY);
					if(gate_source==0 && gate_state == OPENING)
					{
						gate_state = STOPPED_MIDWAY;
						gate_source=0;
						
					}
					else if(gate_state == IDLE_OPEN || gate_state == STOPPED_MIDWAY || gate_state == OPENING){
					gate_state=CLOSING;
												gate_source=0;

					
					}
					xSemaphoreGive(gateMutex);
				}
				else{
				xSemaphoreTake(gateMutex,portMAX_DELAY);
					if(gate_source==0 && gate_state == CLOSING)
					{
						gate_state = STOPPED_MIDWAY;
						gate_source=0;
						
					}
					else if(gate_state ==IDLE_CLOSED || gate_state == STOPPED_MIDWAY || gate_state == CLOSING){
						gate_state=OPENING;
												gate_source=0;

					}
				xSemaphoreGive(gateMutex);
				}
			}
			else if(cmd.source==1){
				if(action==0){
					xSemaphoreTake(gateMutex,portMAX_DELAY);
					if(gate_source==1 && gate_state == OPENING)
					{
						gate_state = STOPPED_MIDWAY;
						gate_source=1;
						
					}
					else if(gate_state == IDLE_OPEN || gate_state == STOPPED_MIDWAY){
					gate_state=CLOSING;
					gate_source=1;

					}
						
					xSemaphoreGive(gateMutex);
				}
				else{
					xSemaphoreTake(gateMutex,portMAX_DELAY);
					if(gate_source==1 && gate_state == CLOSING)
					{
						gate_state = STOPPED_MIDWAY;
						gate_source=1;
						
					}
					else if(gate_state ==IDLE_CLOSED || gate_state == STOPPED_MIDWAY){
					gate_state=OPENING;
					gate_source=1;

					}
					xSemaphoreGive(gateMutex);
				}
				
			}
			else if(cmd.source==2){
				if(action==0){
					xSemaphoreTake(gateMutex,portMAX_DELAY);
					if(gate_state==CLOSING){
					gate_state=IDLE_CLOSED;
					gate_source=2;

					}
					xSemaphoreGive(gateMutex);
				}
				else{
					xSemaphoreTake(gateMutex,portMAX_DELAY);
					if(gate_state==OPENING){
					gate_state=IDLE_OPEN;
					gate_source=2;
					}
					xSemaphoreGive(gateMutex);
				}
			}
		}
			else{
				
				if(cmd.source==0){
				
				if(action==0){
					if(release[0]==0){
					xSemaphoreTake(gateMutex,portMAX_DELAY);
						if(gate_source==0 && gate_state == OPENING)
					{
						gate_state = STOPPED_MIDWAY;
						gate_source=0;
						
					}
					else if(gate_state == IDLE_OPEN || gate_state == STOPPED_MIDWAY || gate_state == OPENING){
					gate_state=CLOSING;
												gate_source=0;

					
					}
					
					
					xSemaphoreGive(gateMutex);
				}
					else{
						xSemaphoreTake(gateMutex,portMAX_DELAY);
						
						if(gate_state == CLOSING){//001
								gate_state=STOPPED_MIDWAY;
														gate_source=0;

						}
					xSemaphoreGive(gateMutex);

					
					}
				}
				else{
					if(release[1]==0){
				xSemaphoreTake(gateMutex,portMAX_DELAY);
						if(gate_source==0 && gate_state == CLOSING)
					{
						gate_state = STOPPED_MIDWAY;
						gate_source=0;
						
					}
					else if(gate_state ==IDLE_CLOSED || gate_state == STOPPED_MIDWAY || gate_state == CLOSING){
						gate_state=OPENING;
												gate_source=0;

					}
					
				xSemaphoreGive(gateMutex);
			}
					else{
						xSemaphoreTake(gateMutex,portMAX_DELAY);
						if(gate_state ==OPENING){//011
							gate_state=STOPPED_MIDWAY;
							gate_source=0;
						}
						xSemaphoreGive(gateMutex);

					}
					
				}
			}
			else if(cmd.source==1){
				if(action==0){
					if(release[2]==0){
					xSemaphoreTake(gateMutex,portMAX_DELAY);
						if(gate_source==1 && gate_state == OPENING)
					{
						gate_state = STOPPED_MIDWAY;
						gate_source=1;
						
					}
					else if(gate_state == IDLE_OPEN || gate_state == STOPPED_MIDWAY){
					gate_state=CLOSING;
					gate_source=1;

					}
				
						
					xSemaphoreGive(gateMutex);
				}
					else{
						xSemaphoreTake(gateMutex,portMAX_DELAY);
						
						if(gate_state == CLOSING){
								gate_state=STOPPED_MIDWAY;
												gate_source=1;

						}
					xSemaphoreGive(gateMutex);
					}
				}
				else{
					if(release[3]==0){
				xSemaphoreTake(gateMutex,portMAX_DELAY);
						if(gate_source==1 && gate_state == CLOSING)
					{
						gate_state = STOPPED_MIDWAY;
						gate_source=1;
						
					}
					else if(gate_state ==IDLE_CLOSED || gate_state == STOPPED_MIDWAY){
					gate_state=OPENING;
					gate_source=1;

					}
					
				xSemaphoreGive(gateMutex);
			}
					else{
						xSemaphoreTake(gateMutex,portMAX_DELAY);
						if(gate_state ==OPENING){
							gate_state=STOPPED_MIDWAY;
												gate_source=1;

						}
						xSemaphoreGive(gateMutex);

					}
				
			}
		}
			else if(cmd.source==2){
				if(action==0){
					xSemaphoreTake(gateMutex,portMAX_DELAY);
					if(gate_state==CLOSING){
					gate_state=IDLE_CLOSED;
					gate_source=2;

					}
					xSemaphoreGive(gateMutex);
				}
				else{
					xSemaphoreTake(gateMutex,portMAX_DELAY);
					if(gate_state==OPENING){
					gate_state=IDLE_OPEN;
										gate_source=2;

					}
					xSemaphoreGive(gateMutex);
				}
			}
			}
		
	}
		
	}
	
}
void ledCtrl(void * pvParameters){
	while(1){
	if(gate_state == OPENING)
	{
		GPIOF->DATA = 1<<3;
	}
	else if(gate_state == CLOSING ){
				GPIOF->DATA = 1<<1;
	}
	else{
		GPIOF->DATA = 0;
	}
	vTaskDelay(pdMS_TO_TICKS(50));
}
	
}
void safety(void *pvParameters){
	
	while(1){

		xSemaphoreTake(safetyWake,portMAX_DELAY);
		GPIOF->DATA = 0;

		for(int i = 0; i < 4000000; i++);
		xSemaphoreTake(gateMutex,portMAX_DELAY);
		gate_state = REVERSING;
		xSemaphoreGive(gateMutex);

		GPIOF->DATA = 1<<3;
		    for(int i = 0; i < 4000000; i++);

		xSemaphoreTake(gateMutex,portMAX_DELAY);
		gate_state = STOPPED_MIDWAY;
		xSemaphoreGive(gateMutex);	


		
	}
	
}
void initHardware(void)
{
    // Enable clock for Port B (Bit 1) AND Port F (Bit 5)
    SYSCTL->RCGCGPIO |= (1U << 1) | (1U << 5);
    
    //  Wait until BOTH Port B and Port F are ready
    while ((SYSCTL->PRGPIO & ((1U << 1) | (1U << 5))) != ((1U << 1) | (1U << 5))) {}

    
    // Port B Configuration 
    
    GPIOB->DIR &= ~0xFF;  // Set PB0-PB7 as inputs
    GPIOB->PUR |= 0xFF;   // Enable pull-ups on PB0-PB7
    GPIOB->DEN |= 0xFF;   // Enable digital I/O on PB0-PB7

    GPIOB->IS  &= ~0xFF;  // Edge-sensitive
    GPIOB->IBE &= ~0xFF;  // Not both edges
    GPIOB->IEV &= ~0xFF;  // Falling edge trigger
    GPIOB->ICR  =  0xFF;  // Clear any prior interrupt flags
    GPIOB->IM  |=  0xFF;  // Unmask interrupts for PB0-PB7

    // Port F Configuration (Onboard RGB LEDs)
    GPIOF->DIR |= 0x0E;   // Set PF1, PF2, PF3 as outputs
    GPIOF->DEN |= 0x0E;   // Enable digital I/O for PF1, PF2, PF3
    
    // Turn off all LEDs at startup 
    GPIOF->DATA &= ~0x0E; 
		
		if(mode==Manual){
			GPIOB->IBE |= 0x0F;		}

    // NVIC Configuration

    NVIC_SetPriority(GPIOB_IRQn, 5);
    NVIC_EnableIRQ(GPIOB_IRQn);
		
		
}


int main(){
	initHardware();
	xTaskCreate(input , "Input Task" , 256 , NULL , 2 , NULL);
	xTaskCreate(gateCtrl , "Gate Control" , 256 , NULL , 1 , NULL);
	xTaskCreate(ledCtrl , "Led control" , 256 , NULL , 1 , NULL);
	xTaskCreate(safety , "Safety" , 256 , NULL , 3 , NULL);
	inputWake = xSemaphoreCreateBinary();
	safetyWake = xSemaphoreCreateBinary();
	gateMutex=xSemaphoreCreateMutex();
	actionQueue = xQueueCreate(10, sizeof(GateCommand));
	if(actionQueue == NULL){
		
	}

	vTaskStartScheduler();
	while(1);
}