#include "main.h"
#include "stdio.h"
#include "stdbool.h"
#include "string.h"
#include "wifi.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_accelero.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_tsensor.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_magneto.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_gyro.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_hsensor.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_psensor.h"
#include "../../Drivers/SSD1306/ssd1306.h"
#include "../../Drivers/SSD1306/ssd1306_tests.h"

#define MAX_LENGTH 400	// adjust it depending on the max size of the packet you expect to send or receive
#define WIFI_READ_TIMEOUT 10000
#define WIFI_WRITE_TIMEOUT 10000
#define USING_IOT_SERVER // This line should be commented out if using Packet Sender (not IoT server connection)

const char* WiFi_SSID = "lai";				// Replacce mySSID with WiFi SSID for your router / Hotspot
const char* WiFi_password = "LAI12389";	// Replace myPassword with WiFi password for your router / Hotspot
const WIFI_Ecn_t WiFi_security = WIFI_ECN_WPA2_PSK;	// WiFi security your router / Hotspot. No need to change it unless you use something other than WPA2 PSK
const uint16_t SOURCE_PORT = 1234;	// source port, which can be almost any 16 bit number

uint8_t ipaddr[4] = {10, 154, 3, 190}; // IP address of your laptop wireless lan adapter, which is the one you successfully used to test Packet Sender above.
									// If using IoT platform, this will be overwritten by DNS lookup, so the values of x and y doesn't matter
											//(it should still be filled in with numbers 0-255 to avoid compilation errors)

#ifdef USING_IOT_SERVER
	const char* SERVER_NAME = "demo.thingsboard.io"; 	// domain name of the IoT server used
	const uint16_t DEST_PORT = 80;			// 'server' port number. Change according to application layer protocol. 80 is the destination port for HTTP protocol.
#else
	const uint16_t DEST_PORT = 2028;		// 'server' port number - this is the port Packet Sender listens to (as you set in Packer Sender)
												// and should be allowed by the OS firewall
#endif
SPI_HandleTypeDef hspi3;

//====== Threshold Constants for Games

#define THRESHOLD_ACC_LOW  100//for Red Light, Green Light (Accelerometer) in (m s-2)^2
#define THRESHOLD_ACC_HIGH  110 //for Red Light, Green Light (Accelerometer high)
#define THRESHOLD_GYRO_HIGH 1300  //for Red Light, Green Light (Gyroscope) in (dps)^2
#define THRESHOLD_TEMP_HIGH 40 //for Catch and Run (Temperature high) in degree Celcius
#define THRESHOLD_TEMP_LOW 22 //for Catch and Run (Temperature low)
#define THRESHOLD_PRESS_HIGH 1030 //for Catch and Run (Pressure high) in
#define THRESHOLD_PRESS_LOW 980 //for Catch and Run (Pressure low)
#define THRESHOLD_HUMID_HIGH 80 //for Catch and Run (Humidity high)
#define THRESHOLD_HUMID_LOW 40 //for Catch and Run (Humidity low)
#define THRESHOLD_MAGN 0.3 //for Catch and Run (Magnetic Field) in (Gauss)^2

//Constants for Catch and Run
 // distance threshold for led frequency mode (in Gauss^2)
#define mag1 0.3
#define mag2 0.6
#define mag3 0.9

//LED frequency (in milliseconds)
#define lowFreq  100 //1 second
#define midFreq  50 //0.05 second
#define highFreq 10 //0.01 second

//Constants for LED Matrix
/*for LED Matrix */
#define HT16K33_BLINK_CMD 0x80
#define HT16K33_BLINK_DISPLAYON 0x01
#define HT16K33_BLINK_OFF 0
#define HT16K33_BLINK_2HZ  1
#define HT16K33_BLINK_1HZ  2
#define HT16K33_BLINK_HALFHZ  3
#define HT16K33_CMD_BRIGHTNESS 0xE0

// ====== Function Prototypes
// Protocol Initialization
static void MX_GPIO_Init(void);
static void UART1_Init(void);
static void MX_I2C1_Init(void);
static void SPI3_Init(void);
extern void initialise_monitor_handles(void);
void SystemClock_Config(void);
static void acc_config_interrupt(void);
static void HT16K33_Init(void);
static void tap_config(void);
int Wifi_config(void);

//Games Logic
void game_Red_Light_Green_Light(void);
void game_Catch_And_Run(void);
void greenLight(void);
void redLight(void);
void earthquake_mode(void);
void played_these_games(void);

//Helper function
static void buzzerBeep(void);
static void HT16K33_Toggle(const uint16_t pattern1[8], const uint16_t pattern2[8]);
void HT16K33_DisplayStaticImage(const uint16_t pattern[8]);
void Wifi_SendTelemetry_CatchRun(float temperature, float humidity, float pressure);

// ===== Global Variables
//UART
UART_HandleTypeDef huart1;
char msg[128];

//I2C
I2C_HandleTypeDef hi2c1; // Global I2C handle declaration
//SPI3
SPI_HandleTypeDef hspi3; //global spi3 handle declaration

//Button state
volatile uint32_t lastPressTime = 0;
volatile uint8_t pressCount = 0;

//Game state
uint8_t gameMode = 0; //0 for Red Light, Green Light; 1 for Catch and Run
volatile _Bool EarthquakeActive = false; //trigger earthquake mode if tilt is detected and press button to clear
volatile _Bool EarthquakeCleared = false;

//LED Matrix
uint8_t iTxBuffer; //Transmit buffer
const uint16_t LED_ADDR = 0x70 << 1;

//Sensor data
//declarations for sensor variables
typedef struct sensor_data_t {
	float temp_data;
	float humidity_data;
	float pressure_data;

	int16_t accel_data_i16[3]; //raw value
	float accel_data[3]; //final value in ms-2

	float gyro_data_i16[3]; //raw value
	float gyro_data[3]; //final value in dps

	int16_t mag_data_i16[3]; //raw value
	float mag_data[3]; //final value in gauss
} sensor_data_t;

//Intialize 2 structs for different games
sensor_data_t sensor_data_t_RedLightGreenLight;
sensor_data_t sensor_data_t_CatchAndRun;

//LED Matrix pattern
const uint16_t smiley[8] = {0x0000, 0x0042, 0x0042, 0x0000, 0x0000, 0x0042, 0x003C, 0x0000};
const uint16_t smiley_eyes_closed[8] = {0, 0, 0, 0, 0x0000, 0x0042, 0x003C, 0x0000};
const uint16_t blank[8] = {0, 0, 0, 0, 0, 0, 0, 0};
const uint16_t sad[8] = {0x0000, 0x0042, 0x0042, 0x0000, 0x0000, 0x003C, 0x0042, 0x0000};
const uint16_t sad_eyes_closed[8] = {0,0,0,0, 0x0000, 0x003C, 0x0042, 0x0000};
const uint16_t exclaimation[8] = {0x0000, 0x0018, 0x003C, 0x003C, 0x0018, 0x0018, 0x0000, 0x0018};
const uint16_t tick[8] = {0x0000, 0x0001, 0x0002, 0x0004, 0x0088, 0x0050, 0x0020, 0x0000};
const uint16_t cross[8] = {0x0081, 0x0042, 0x0024, 0x0018, 0x0018, 0x0024, 0x0042, 0x0081};
//const uint16_t test_full[8] ={0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};


//======= Interrupt Handler ======= //
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	switch(GPIO_Pin){
	case BUTTON_EXTI13_Pin:
	{
		volatile uint32_t currentTime = HAL_GetTick();
			//sprintf(msg,"Blue button is pressed. \r\n");
			//HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
			if (currentTime - lastPressTime <= 1000)
			{
				pressCount++;
			}
			else
			{
				pressCount = 1;
			}

			lastPressTime = currentTime;
			break;
	}
	case(LSM6DSL_INT1_EXTI11_Pin):
	{
		volatile uint8_t src = SENSOR_IO_Read(LSM6DSL_ACC_GYRO_I2C_ADDRESS_LOW, LSM6DSL_ACC_GYRO_FUNC_SRC);
		//volatile uint8_t tap = SENSOR_IO_Read(LSM6DSL_ACC_GYRO_I2C_ADDRESS_LOW, LSM6DSL_ACC_GYRO_TAP_SRC);
		//printf("INT - SRC:0x%02X, TAP:0x%02X\n", src, tap);
		//printf("Tilt detected. \n");
		if (src & 0x20) //filter for tilt detection only
		{
			//tilt is detected
			EarthquakeActive = true;
			EarthquakeCleared = false;
		}
		else
		{
			//the interrupt not processed is double tap
			//double tap gives a hidden message ;) hehe
			ssd1306_PlayedTheseGames();
			sprintf(msg,"I HAVE PLAYED THESE GAMES BEFORE!!!. \r\n");
			HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
		}
		break;
	}
	case (GPIO_PIN_1):
	{
		SPI_WIFI_ISR();
		break;

	}
	}

}

//main function
int main(void)
{
	initialise_monitor_handles();
	HAL_Init();
	MX_GPIO_Init();
	MX_I2C1_Init();
	UART1_Init();
	SPI3_Init();
	BSP_PB_Init(BUTTON_EXTI13_Pin, BUTTON_MODE_EXTI); //button set as second lowest preempt priority
	BSP_ACCELERO_Init();
	BSP_GYRO_Init();
	BSP_TSENSOR_Init();
	BSP_PSENSOR_Init();
	BSP_HSENSOR_Init();
	BSP_MAGNETO_Init();
	HT16K33_Init();
	ssd1306_Init();
	acc_config_interrupt();
	tap_config();
	Wifi_config();

	sprintf(msg,"Let the Sotong Game begin!\r\n");
	HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
	ssd1306_DrawStartSotongGame();

	while (1)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
		if (EarthquakeActive)
		{
			earthquake_mode();

			if (!EarthquakeCleared)
			{
				sprintf(msg, "Game Over! Restarting Sotong Game ... \r\n");
				HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);

				//Reset all variables
				gameMode = 0;
				pressCount = 0;
				EarthquakeActive = false;
				EarthquakeCleared = false;

				sprintf(msg,"Let the Sotong Game begin!\r\n");
				HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
				ssd1306_DrawStartSotongGame();
				continue;
			}
			else
			{
				EarthquakeActive = false;
				EarthquakeCleared = false;
			}

		}

        if (pressCount > 0) //if the button is pressed
        {
            if (pressCount >= 2) //pressed twice
            {
                gameMode = 1 - gameMode; //switch gameMode
                sprintf(msg,"Double Press Detected. Switching game mode. \r\n");
                HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
            }
            //pressed once do nothing here
            pressCount = 0;
        }

        //Default game is Red Light, Green Light
        if (gameMode == 0)
        {
            game_Red_Light_Green_Light();
        }
        else if (gameMode == 1)
        {
           game_Catch_And_Run();
        }

	}
}

void earthquake_mode()
{
	sprintf(msg, "EARTHQUAKE DETECTED! Press the button within 10 seconds to survive! \r\n");
	HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
	ssd1306_DrawEarthquakeWarning();

	uint32_t earthquakeStartTime = HAL_GetTick();
	uint32_t ledToggleTime = HAL_GetTick();

	//Blink LED during Earthquake
	while (EarthquakeActive && !EarthquakeCleared)
	{
		uint32_t currentTime = HAL_GetTick();

		if (currentTime - ledToggleTime >= 200)
		{
			HAL_GPIO_TogglePin(GPIOB, LED2_Pin);
			HT16K33_Toggle(exclaimation, blank);
			HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_2); //toggle buzzer
			ledToggleTime = currentTime;
		}

		if (pressCount == 1)
		{
			EarthquakeCleared = true;
			HAL_GPIO_WritePin(GPIOB, LED2_Pin, GPIO_PIN_RESET);
			HT16K33_DisplayStaticImage(blank);
			sprintf(msg, "Earthquake cleared! Resuming game. \r\n");
			HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
		}

		if (currentTime - earthquakeStartTime >= 10000 && !EarthquakeCleared) //check if 10 secs has passed
		{
			HAL_GPIO_WritePin(GPIOB, LED2_Pin, GPIO_PIN_RESET);
			HT16K33_DisplayStaticImage(blank);
			sprintf(msg, "Time's Up! Everyone in the game did not survive. \r\n");
			HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
			return;
		}

	}
}


//Red Light Green Light
void game_Red_Light_Green_Light(void)
{
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET); //turn off buzzer
	HT16K33_DisplayStaticImage(blank);
    sprintf(msg,"Entering Red Light, Green Light as Enforcer\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);

    //main game loop
    while (1)
    {
    	if (EarthquakeActive){break;}
    	if (pressCount >= 2){break;}
    	greenLight();
    	redLight();
    }
}

void greenLight(void)
{
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET); //turn off buzzer
	HT16K33_DisplayStaticImage(blank);
	ssd1306_GreenLight();
    sprintf(msg,"Green Light!\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);

    uint32_t lastTempCheck = HAL_GetTick();
    uint32_t greenLightStart = HAL_GetTick();
    uint32_t ledStart = HAL_GetTick();

    //reset sensor value
    sensor_data_t_RedLightGreenLight.temp_data = 0;
    sensor_data_t_RedLightGreenLight.pressure_data = 0;
    sensor_data_t_RedLightGreenLight.humidity_data = 0;
    for (int i = 0; i < 3; i++){
    	sensor_data_t_RedLightGreenLight.accel_data_i16[i]= 0;
    	sensor_data_t_RedLightGreenLight.gyro_data_i16[i] = 0;
    	sensor_data_t_RedLightGreenLight.mag_data_i16[i] = 0;
    }

    while(1) //main loop for green light
    {
    	if (EarthquakeActive){break;}

        uint32_t currentTime = HAL_GetTick();

        //keep LED2 on
        HAL_GPIO_WritePin(GPIOB, LED2_Pin, GPIO_PIN_SET);

        //toggle LEDMatrix
        if (currentTime - ledStart >= 500)
        {
        	HT16K33_Toggle(smiley, smiley_eyes_closed);
        	ledStart = currentTime;
        }

        //read temperature every 2 seconds
        if (currentTime - lastTempCheck >= 2000)
        {
            sensor_data_t_RedLightGreenLight.temp_data = BSP_TSENSOR_ReadTemp();
            sensor_data_t_RedLightGreenLight.pressure_data = BSP_PSENSOR_ReadPressure();
            sensor_data_t_RedLightGreenLight.humidity_data = BSP_HSENSOR_ReadHumidity();

            sprintf(msg,"Temperature: %.2f; Pressure:%.2f; Humidity:%.2f \r\n",
            		sensor_data_t_RedLightGreenLight.temp_data,sensor_data_t_RedLightGreenLight.pressure_data, sensor_data_t_RedLightGreenLight.humidity_data);
            HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);

            lastTempCheck = currentTime;
        }

        //toggle between green light and red light every 10 seconds
        if (currentTime - greenLightStart > 10000 || pressCount >= 2)
        {
        	break;
        }
    }
}


void redLight(void)
{
    sprintf(msg,"Red Light \r\n");
    ssd1306_RedLight();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET); //turn on buzzer
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);

    //reset sensor value
    sensor_data_t_RedLightGreenLight.temp_data = 0;
    sensor_data_t_RedLightGreenLight.pressure_data = 0;
    sensor_data_t_RedLightGreenLight.humidity_data = 0;
    for (int i = 0; i < 3; i++){
        sensor_data_t_RedLightGreenLight.accel_data_i16[i]= 0;
        sensor_data_t_RedLightGreenLight.gyro_data_i16[i] = 0;
        sensor_data_t_RedLightGreenLight.mag_data_i16[i] = 0;
    }


    uint32_t lastPrintCheck = HAL_GetTick();
    uint32_t redLightStart = HAL_GetTick();
    uint32_t ledStart = HAL_GetTick();
    uint32_t buzzerStart = HAL_GetTick();

    while(1)
    {

        if (EarthquakeActive){break;}

        uint32_t currentTime = HAL_GetTick();

        //continously check the sensor reading
        BSP_ACCELERO_AccGetXYZ(sensor_data_t_RedLightGreenLight.accel_data_i16);
        BSP_GYRO_GetXYZ(sensor_data_t_RedLightGreenLight.gyro_data_i16);

        for (int i = 0; i < 3; i++){
        	sensor_data_t_RedLightGreenLight.accel_data[i] =
        	            (float)sensor_data_t_RedLightGreenLight.accel_data_i16[i] * (9.8/1000.0f); //in (ms-2)^2
        	sensor_data_t_RedLightGreenLight.gyro_data[i] =
        	             (float)sensor_data_t_RedLightGreenLight.gyro_data_i16[i]/1000.0f ; //in dps
        }

        float final_acc = 0.0f;
        float final_gyro = 0.0f;

        for (int i = 0; i < 3; i++){
        	final_acc += sensor_data_t_RedLightGreenLight.accel_data[i]*sensor_data_t_RedLightGreenLight.accel_data[i];
        	final_gyro += sensor_data_t_RedLightGreenLight.gyro_data[i]*sensor_data_t_RedLightGreenLight.gyro_data[i];
        }

        if ( (final_acc > THRESHOLD_ACC_HIGH || final_acc < THRESHOLD_ACC_LOW) && (final_gyro > THRESHOLD_GYRO_HIGH))
        {
             sprintf(msg,"Player Out!\r\n");
             ssd1306_RedLightOut();
             buzzerBeep();
             HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
         }

        //toggle LED2 every 0.5 seconds
        if (currentTime - ledStart >= 500)
        {
        	HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14);
        	HT16K33_Toggle(sad, sad_eyes_closed);
        	ledStart = currentTime;
        }

        if (currentTime - buzzerStart >= 100)
        {
        	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET); //turn off buzzer after 0.2 sec
        }

        //print accelerometer and gyroscope reading every 2 seconds
        if (currentTime - lastPrintCheck >= 2000)
        {
          // sprintf(msg,"AccX: %.2f; AccY: %.2f:; AccZ:%.2f\r\n", sensor_data_t_RedLightGreenLight.accel_data[0], sensor_data_t_RedLightGreenLight.accel_data[1],sensor_data_t_RedLightGreenLight.accel_data[2]);
            //HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);

            //sprintf(msg,"GyroX: %.2f; GyroY: %.2f, GyroZ:%.2f\r\n", sensor_data_t_RedLightGreenLight.gyro_data[0], sensor_data_t_RedLightGreenLight.gyro_data[1], sensor_data_t_RedLightGreenLight.gyro_data[2]);
            //HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);

           sprintf(msg, "Acc: %.2f; Gyro: %.2f\r\n", final_acc, final_gyro);
           HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);

            lastPrintCheck = currentTime;
        }

        //toggle between red light and green light every 10 seconds
        if (currentTime - redLightStart > 10000 || pressCount >=2)
        {
        	break;
        }
    }
}

void game_Catch_And_Run(void)
{
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET); //turn off buzzer
	ssd1306_CatchAndRun();
    sprintf(msg,"Entering Catch and Run as Enforcer.\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);

    uint32_t envSensorCheck = HAL_GetTick();
    uint32_t ledStart = HAL_GetTick();
    uint32_t detectionStartTime = 0;
    pressCount = 0; //reset pressCount
    _Bool playerDetected = false;
    _Bool buttonProcessed = false; //track if button has been processed

    //reset sensor value
    sensor_data_t_CatchAndRun.temp_data = 0;
    sensor_data_t_CatchAndRun.humidity_data = 0;
    sensor_data_t_CatchAndRun.pressure_data = 0;
    for (int i = 0; i < 3; i++){
    	sensor_data_t_CatchAndRun.accel_data_i16[i] = 0;
    	sensor_data_t_CatchAndRun.gyro_data_i16[i] = 0;
    	sensor_data_t_CatchAndRun.mag_data_i16[i] = 0;
    }


	//turn off LED initially
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
	HT16K33_DisplayStaticImage(blank);

    while (1)
    {
    	if (EarthquakeActive){break;}

    	uint32_t currentTime = HAL_GetTick();

    	if (pressCount >= 2){break;} //switching game modes

    	//check environment every 1 second
    	if (currentTime - envSensorCheck >= 1000)
    	{
    		sensor_data_t_CatchAndRun.temp_data = BSP_TSENSOR_ReadTemp();
    		sensor_data_t_CatchAndRun.pressure_data = BSP_PSENSOR_ReadPressure();
    		sensor_data_t_CatchAndRun.humidity_data = BSP_HSENSOR_ReadHumidity();

    		Wifi_SendTelemetry_CatchRun(sensor_data_t_CatchAndRun.temp_data, sensor_data_t_CatchAndRun.humidity_data, sensor_data_t_CatchAndRun.pressure_data);
    		//send the data over wifi to things board

    		//sprintf(msg,"Temperature: %.2f; Pressure:%.2f; Humidity:%.2f \r\n", temp_data, pressure_data, humidity_data);
    		//HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
    		envSensorCheck = currentTime;

    		if (sensor_data_t_CatchAndRun.temp_data <= THRESHOLD_TEMP_LOW ||
    				sensor_data_t_CatchAndRun.temp_data >= THRESHOLD_TEMP_HIGH)
    		{
    			sprintf(msg,"Temperature Spike of %.2f Detected!\r\n", sensor_data_t_CatchAndRun.temp_data);
    			HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
    			ssd1306_DangerousEnvironment();
    			buzzerBeep();
    		}

    		if (sensor_data_t_CatchAndRun.pressure_data <= THRESHOLD_PRESS_LOW ||
    				sensor_data_t_CatchAndRun.pressure_data >= THRESHOLD_PRESS_HIGH)
    		{
    			sprintf(msg,"Pressure Spike of %.2f Detected!\r\n", sensor_data_t_CatchAndRun.pressure_data);
    			HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
    			ssd1306_DangerousEnvironment();
    			buzzerBeep();
    		}

    		if (sensor_data_t_CatchAndRun.humidity_data <= THRESHOLD_HUMID_LOW ||
    				sensor_data_t_CatchAndRun.humidity_data >= THRESHOLD_HUMID_HIGH)
    		{
    			sprintf(msg,"Humidity Spike of %.2f Detected!\r\n", sensor_data_t_CatchAndRun.humidity_data);
    			HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
    			ssd1306_DangerousEnvironment();
    			buzzerBeep();
    		}
    	}

    	//check magnetic field continuously
    	BSP_MAGNETO_GetXYZ(sensor_data_t_CatchAndRun.mag_data_i16);

    	for (int i = 0; i < 3; i++){
    		sensor_data_t_CatchAndRun.mag_data[i] = (float)sensor_data_t_CatchAndRun.mag_data_i16[i]/6842.0f;
    		//output from magnetometer is a 16 bit LSB//output from magnetometer is a 16 bit LSB
    	}

    	//sprintf(message_print, "magX: %.2f; magY: %.2f; magZ: %.2f \r\n", mag_data[0],mag_data[1],mag_data[2]);
    	//HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);

    	float final_mag = 0.0f;

    	for (int i = 0; i < 3; i++){
    		final_mag +=  sensor_data_t_CatchAndRun.mag_data[i]*sensor_data_t_CatchAndRun.mag_data[i]; //get resultant
    	}

    	//sprintf(msg, "Magnetic field strength:%.2f\r\n", final_mag);
    	//HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);

    	if (final_mag >= THRESHOLD_MAGN)
    	{
    		if (!playerDetected)
    		{
    			sprintf(msg, "Player is nearby! Move faster. \r\n");
    			HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFF);
    			ssd1306_PlayerDetected();
    			detectionStartTime = currentTime;
    			playerDetected = true;
    			buttonProcessed = false; //reset flag
    			pressCount = 0;
    		}
    		//control led frequency
    		uint32_t currentFreq;
    		if (final_mag >= mag3) {currentFreq = highFreq;}
    		else if (final_mag >= mag2){currentFreq = midFreq;}
    		else if (final_mag >= mag1){currentFreq = lowFreq;}

    		if (currentTime - ledStart >= currentFreq)
    		{
    			HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14);
    			HT16K33_Toggle(exclaimation, blank);
    			ledStart = currentTime;
    		}

    		if (pressCount == 1 && !buttonProcessed) //press once within 3 sec to capture
    		{
    			if (currentTime - detectionStartTime <= 3000)
    			{
    				buzzerBeep();
    				sprintf(msg, "Player is captured, good job! \r\n");
    				HAL_UART_Transmit(&huart1, (uint8_t*) msg, strlen(msg), 0xFFFF);
    				ssd1306_PlayerCaptured();
    				playerDetected = false;
    				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,GPIO_PIN_SET);
    				HT16K33_DisplayStaticImage(tick);
    				buttonProcessed = true; //mark as processed
    			}
    			pressCount = 0;
    		}
    		if(currentTime - detectionStartTime > 3000 && !buttonProcessed) //within 3 sec
    		{
    			sprintf(msg, "Player escaped! Keep trying \r\n");
    			HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
    			ssd1306_PlayerEscaped();
    			playerDetected = false;
    			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
    			HT16K33_DisplayStaticImage(cross);
    			buttonProcessed = true;
    			pressCount = 0;
    		}
    	}
    	else
    	{
    		if(playerDetected)
    		{
    			playerDetected = false;
    			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
    			HT16K33_DisplayStaticImage(blank);
    			pressCount = 0; //reset everything
    			buttonProcessed = false;
    		}
    	}

    }
}


static void MX_GPIO_Init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /*Configure GPIO pin Output Level */
    HAL_GPIO_WritePin(GPIOB, LED2_Pin, GPIO_PIN_RESET);

    // Configuration of LED2 (GPIO-B Pin-14)
    GPIO_InitStruct.Pin = LED2_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // Configuration of LSM6DSL (Accelerometer) Interrupt
    GPIO_InitStruct.Pin = LSM6DSL_INT1_EXTI11_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    //Enable NVIC EXTI line 15_10
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0x0F, 0); //second lowest preempt priority
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

    //Configuration of Buzzer at PB2 (ARD D8)
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    //configure I2C1_SCL on PB8 and I2C1_SDA on PB9
    GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // SPI3 pins: SCK (PC10), MISO (PC11), MOSI (PC12) (Enable all SPI)
    GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF6_SPI3;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    // WiFi Chip Select (PE0)
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = 0;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_SET);

    // WiFi Data Ready interrupt (PE1)
    GPIO_InitStruct.Pin = GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

    // WiFi Reset (PE8)
    GPIO_InitStruct.Pin = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET); // Keep WiFi out of reset

    // WiFi Wakeup (PB13)
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET); // Keep WiFi awake

    // Enable WiFi Data Ready interrupt (PE1)
    HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);
}
static void MX_I2C1_Init(void)
{
	hi2c1.Instance = I2C1;
	hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c1.Init.Timing = DISCOVERY_I2Cx_TIMING;
	hi2c1.Init.OwnAddress1 = 0;
	hi2c1.Init.OwnAddress2 = 0;
	hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

	__I2C1_CLK_ENABLE();
	HAL_I2C_Init(&hi2c1);
}

static void UART1_Init(void)
{
       /* Pin configuration for UART. BSP_COM_Init() can do this automatically */
       __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_USART1_CLK_ENABLE();

        /*Configuring Pin*/
       GPIO_InitTypeDef GPIO_InitStruct = {0};
       GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
       GPIO_InitStruct.Pin = GPIO_PIN_7|GPIO_PIN_6;
       GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
       GPIO_InitStruct.Pull = GPIO_NOPULL;
       GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
       HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

       /* Configuring UART1 */
       huart1.Instance = USART1;
       huart1.Init.BaudRate = 115200;
       huart1.Init.WordLength = UART_WORDLENGTH_8B;
       huart1.Init.StopBits = UART_STOPBITS_1;
       huart1.Init.Parity = UART_PARITY_NONE; //odd and even parity
       huart1.Init.Mode = UART_MODE_TX_RX;
       huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
       huart1.Init.OverSampling = UART_OVERSAMPLING_16;
       huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
       huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
       if (HAL_UART_Init(&huart1) != HAL_OK)
       {
         while(1);
       }

}

static void SPI3_Init(void)
{
	__HAL_RCC_SPI3_CLK_ENABLE();
    // SPI3 parameter configuration
    hspi3.Instance = SPI3;
    hspi3.Init.Mode = SPI_MODE_MASTER;
    hspi3.Init.Direction = SPI_DIRECTION_2LINES;
    hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi3.Init.NSS = SPI_NSS_SOFT;
    hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
    hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi3.Init.CRCPolynomial = 7;

   HAL_SPI_Init(&hspi3);
}

static void acc_config_interrupt(void)
{
	 SENSOR_IO_Write(LSM6DSL_ACC_GYRO_I2C_ADDRESS_LOW, LSM6DSL_ACC_GYRO_CTRL1_XL, 0x20|0x60);
	 SENSOR_IO_Write(LSM6DSL_ACC_GYRO_I2C_ADDRESS_LOW, LSM6DSL_ACC_GYRO_CTRL10_C, 0x0C);
	 SENSOR_IO_Write(LSM6DSL_ACC_GYRO_I2C_ADDRESS_LOW, LSM6DSL_ACC_GYRO_MD1_CFG, 0x02|0x08);
}

static void tap_config(void)
{
	SENSOR_IO_Write(LSM6DSL_ACC_GYRO_I2C_ADDRESS_LOW, LSM6DSL_ACC_GYRO_CTRL1_XL, 0x60|0x20);
	SENSOR_IO_Write(LSM6DSL_ACC_GYRO_I2C_ADDRESS_LOW, LSM6DSL_ACC_GYRO_TAP_CFG1, 0x8E);
	SENSOR_IO_Write(LSM6DSL_ACC_GYRO_I2C_ADDRESS_LOW, LSM6DSL_ACC_GYRO_TAP_THS_6D, 0x8C);
	SENSOR_IO_Write(LSM6DSL_ACC_GYRO_I2C_ADDRESS_LOW, LSM6DSL_ACC_GYRO_INT_DUR2, 0x7F);
	SENSOR_IO_Write(LSM6DSL_ACC_GYRO_I2C_ADDRESS_LOW, LSM6DSL_ACC_GYRO_WAKE_UP_THS, 0x80);
	SENSOR_IO_Write(LSM6DSL_ACC_GYRO_I2C_ADDRESS_LOW, LSM6DSL_ACC_GYRO_MD1_CFG, 0x08|0x02);
}

static void HT16K33_Init()
{
	//setting up a matrix array
	iTxBuffer = 0x21;
	HAL_I2C_Master_Transmit(&hi2c1, LED_ADDR, &iTxBuffer, 1, HAL_MAX_DELAY);

	//set blink rate
	iTxBuffer = (HT16K33_BLINK_CMD | HT16K33_BLINK_DISPLAYON | (HT16K33_BLINK_OFF << 1));
	HAL_I2C_Master_Transmit(&hi2c1, LED_ADDR, &iTxBuffer, 1, HAL_MAX_DELAY);

	//set brightness
	iTxBuffer = (HT16K33_CMD_BRIGHTNESS | 15);
	HAL_I2C_Master_Transmit(&hi2c1, LED_ADDR, &iTxBuffer, 1, HAL_MAX_DELAY);
}

static void buzzerBeep(void){
	uint32_t buzzerTime = HAL_GetTick();
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);
	while(1){
		uint32_t currentTime = HAL_GetTick();
		if (currentTime - buzzerTime >= 100) //within 0.1 sec
		{
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
			break;
		}
	}
}

static void HT16K33_Toggle(const uint16_t pattern1[8],const uint16_t pattern2[8])
{
	static uint8_t blink_state = 0;
	blink_state = !blink_state;
	if (blink_state) HT16K33_DisplayStaticImage(pattern1);
	else HT16K33_DisplayStaticImage(pattern2);

}

void HT16K33_DisplayStaticImage(const uint16_t pattern[8])
{
	uint8_t to_leds_buffer[17]; //led matrix
	to_leds_buffer[0] = 0x00;
	uint8_t j = 0;
	for (int i = 1; i < 17 ; i += 2)
	{
		to_leds_buffer[i] = pattern[j] & 0xFF;
		to_leds_buffer[i+1] = pattern[j] >> 8;
		j++;
	}

	HAL_I2C_Master_Transmit(&hi2c1, LED_ADDR, to_leds_buffer, 17, HAL_MAX_DELAY);
}

int Wifi_config(void)
{
	  HAL_Init();

	  //uint8_t req[MAX_LENGTH];	// request packet
	  //uint8_t resp[MAX_LENGTH];	// response packet
	  //uint16_t Datalen;
	  WIFI_Status_t WiFi_Stat; // WiFi status. Should remain WIFI_STATUS_OK if everything goes well

	  WiFi_Stat = WIFI_Init();						// if it gets stuck here, you likely did not include EXTI1_IRQHandler() in stm32l4xx_it.c as mentioned above
	  WiFi_Stat &= WIFI_Connect(WiFi_SSID, WiFi_password, WiFi_security); // joining a WiFi network takes several seconds. Don't be too quick to judge that your program has 'hung' :)
	  if(WiFi_Stat!=WIFI_STATUS_OK) while(1); 					// halt computations if a WiFi connection could not be established.

	#ifdef USING_IOT_SERVER
	  WiFi_Stat = WIFI_GetHostAddress(SERVER_NAME, ipaddr);	// DNS lookup to find the ip address, if using a connection to an IoT server
	#endif
	  // WiFi_Stat = WIFI_Ping(ipaddr, 3, 200);					// Optional ping 3 times in 200 ms intervals
	  WiFi_Stat = WIFI_OpenClientConnection(1, WIFI_TCP_PROTOCOL, "conn", ipaddr, DEST_PORT, SOURCE_PORT); // Make a TCP connection.
	  	  	  	  	  	  	  	  	  	  	  	  	  	  	  	  	  // "conn" is just a name and serves no functional purpose

	  if(WiFi_Stat!=WIFI_STATUS_OK) while(1); 					// halt computations if a connection could not be established with the server
	  return 0;
}

//	  while (1)
//	  {
//		  int temper = rand()%40; // Just a random value for demo. Use the reading from sensors as appropriate
//	#ifdef USING_IOT_SERVER
//		  char json[100];	// change the size to the max size of the JSON data
//		  sprintf((char*)json,"{\"temperature\":%3d}",temper);
//		  sprintf((char*)req, "POST /api/v1/RhyCol8RDgGBsiZ5atHs/telemetry HTTP/1.1\r\nHost: demo.thingsboard.io\r\nContent-Length: %d\r\n\r\n%s",strlen(json),json);
//		  //Important : Replace myAPIkey with your API key.
//	#else
//		  sprintf((char*)req, "temperature : %d\r", temper);
//	#endif
//		  WiFi_Stat = WIFI_SendData(1, req, (uint16_t)strlen((char*)req), &Datalen, WIFI_WRITE_TIMEOUT);
//
//	#ifdef USING_IOT_SERVER
//	      WiFi_Stat = WIFI_ReceiveData(1, resp, MAX_LENGTH, &Datalen, WIFI_READ_TIMEOUT); // Get response from the server.
//	      // This can also be used with PacketSender if you wish to receive a response. However, make sure that you send the response fast enough that it won't time out.
//	      // This function will block until a response is received, or timeout occurs, whichever is earlier.
//	      // You can print the server response to UART (TeraTerm) if necessary for debugging purposes.
//	      // Thingsboard will send a response similiar to the one below if the telemetry it received is good.
//	      /* HTTP/1.1 200
//	         Content-Length: 0
//	         Date: Sun, 01 Nov 2020 10:25:18 GMT */
//	      resp[Datalen] = '\0'; // to null terminate the response string
//	      if( (Datalen == 0) || !strstr((char *)resp, "200") ) while(1);
//	      // halt computations if the server does not respond (see below) or if the server sends a bad response (likely a wrong API key)
//	      // Thingsboard server closes connection a few seconds after a previous telemetery. Keep this in mind if you pause within this main while() loop.
//	#endif
//		  HAL_Delay(1000);

//	  }


void SPI3_IRQHandler(void)
{
	HAL_SPI_IRQHandler(&hspi3);
}

void Wifi_SendTelemetry_CatchRun(float temperature, float humidity, float pressure)
{
    uint8_t req[MAX_LENGTH];
    //uint8_t resp[MAX_LENGTH];
    uint16_t Datalen;
    WIFI_Status_t WiFi_Stat;

    char json[200];
    sprintf((char*)json,
            "{\"temperature\":%.2f,\"humidity\":%.2f,\"pressure\":%.2f}",
            temperature, humidity, pressure);

    sprintf((char*)req,
            "POST /api/v1/RhyCol8RDgGBsiZ5atHs/telemetry HTTP/1.1\r\n"
            "Host: demo.thingsboard.io\r\n"
            "Content-Length: %d\r\n\r\n%s",
            strlen(json), json);

    // Send the data
    WiFi_Stat = WIFI_SendData(1, req, (uint16_t)strlen((char*)req), &Datalen, WIFI_WRITE_TIMEOUT);

//    if (WiFi_Stat != WIFI_STATUS_OK) {
//        sprintf(msg, "Send failed: %d\r\n", WiFi_Stat);
//        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 0xFFFF);
//        return;
//    }

}



