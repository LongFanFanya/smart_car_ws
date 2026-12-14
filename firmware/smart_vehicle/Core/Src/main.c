/* USER CODE BEGIN Header */

/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <math.h>
#include <stdlib.h>

#include "bsp_motor.h"
#include "bsp_encoder.h"
#include "bsp_oled.h"
#include "bsp_PID.h"
#include "bsp_servo.h"
#include "bsp_mpu6050.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ==================== 小车物理参数 ==================== */
/* 驱动轮直径（米）：2025年由 65mm 更换为 85mm */
#define WHEEL_DIAMETER_M         0.085f
#define WHEEL_TRACK              0.162f
#define WHEELBASE                0.144f

/*
 * 电机前馈模型：PWM = K * 轮速(m/s) + B
 *
 * K、B 来自 65mm 轮径下的实测线性拟合
 * （MATLAB：smart_vehicle_matlab仿真分析/PWM与转速的关系）。
 *
 * K 的物理含义是 PWM / 车速，与轮径成反比：
 * 轮径变大后，同样车速所需电机转速下降，K 应按 65/85 缩放：
 *     A: 6641.4292 * 65 / 85 = 5078.7400
 *     B: 6629.5412 * 65 / 85 = 5069.6492
 *
 * B 是克服静摩擦的死区补偿，与轮径关系很小，暂保持原值，
 * 更换轮子后建议重新实测拟合一次。
 *
 * 注意：bsp_PID.c 里的 PWM 增量增益必须与本组 K 同步修改。
 */
#define MOTOR_FF_K_A             5078.7400f
#define MOTOR_FF_K_B             5069.6492f
#define MOTOR_FF_B_A             113.6428f
#define MOTOR_FF_B_B             186.6601f

#define DEG_TO_RAD               0.01745329252f
#define HEADING_FEEDBACK_SIGN    1.0f
#define WZ_ZERO_THRESHOLD        0.001f

/* ==================== UART4 ==================== */
#define UART4_RX_RING_SIZE       128U
#define UART4_FRAME_SIZE         64U
#define UART4_TX_SIZE            512U

/* 300ms收不到新的控制命令自动停车 */
#define UART4_COMMAND_TIMEOUT    300U

/* 50ms上传一次，即20Hz */
#define UART4_UPLOAD_PERIOD      50U

/* 两种控制协议 */
#define UART_CMD_WZ              1U
#define UART_CMD_ALPHA           2U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* ==================== 车辆目标运动 ==================== */
float target_speedVx = 0.0f;
float target_Wz = 0.0f;

float target_speedA = 0.0f;
float target_speedB = 0.0f;

/* ==================== 编码器状态 ==================== */
float current_speedA = 0.0f;
float current_rpmA = 0.0f;
float distA = 0.0f;

float current_speedB = 0.0f;
float current_rpmB = 0.0f;
float distB = 0.0f;

float current_PWM_A = 0.0f;
float current_PWM_B = 0.0f;

/* ==================== 实际车体状态 ==================== */
float current_vehicle_vx = 0.0f;
float current_vehicle_wz = 0.0f;

/* ==================== 舵机 ==================== */
float target_alpha = 0.0f;
float current_alpha = 0.0f;

/* ==================== MPU6050 ==================== */
float accel_x = 0.0f;
float accel_y = 0.0f;
float accel_z = 0.0f;

float roll = 0.0f;
float pitch = 0.0f;
float yaw = 0.0f;

float current_yaw = 0.0f;
float yaw_ref = 0.0f;
float yaw_relative_deg = 0.0f;
float yaw_relative_rad = 0.0f;

uint8_t mpu_init_status = 0;
volatile uint8_t imu_update_flag = 0;

uint8_t heading_pid_enable = 0;

/* ==================== PID ==================== */
float errorA[3] = {0.0f, 0.0f, 0.0f};
float errorB[3] = {0.0f, 0.0f, 0.0f};
float errorAlpha[3] = {0.0f, 0.0f, 0.0f};

/* ==================== OLED ==================== */
uint32_t oled_tick = 0;

/* ==================== UART4 RX ==================== */
uint8_t uart4_rx_byte = 0;

volatile uint8_t uart4_rx_ring[UART4_RX_RING_SIZE];
volatile uint16_t uart4_rx_head = 0;
volatile uint16_t uart4_rx_tail = 0;

char uart4_frame[UART4_FRAME_SIZE];
uint16_t uart4_frame_index = 0;

uint8_t uart4_receiving = 0;

float uart4_command_vx = 0.0f;
float uart4_command_wz = 0.0f;
float uart4_command_alpha = 0.0f;

uint8_t uart4_command_mode = 0;

uint32_t uart4_last_command_tick = 0;
uint8_t uart4_command_received = 0;
uint8_t uart4_timeout_stopped = 0;

volatile uint32_t uart4_rx_count = 0;

/* ==================== UART4 TX ==================== */
uint32_t uart4_upload_tick = 0;
char uart4_tx_buffer[UART4_TX_SIZE];

volatile uint8_t uart4_tx_busy = 0;
volatile uint32_t uart4_tx_skip_count = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

static float WrapAngle180(float angle);
static void Vehicle_SetMotion(float Vx, float Wz);
static float Vehicle_AlphaToWz(float Vx, float Alpha);
static uint8_t UART4_ReadByte(uint8_t *data);
static uint8_t UART4_ParseFrame(const char *frame, float *vx, float *value, uint8_t *mode);
static void UART4_CommandTask(void);
static uint16_t UART4_AppendString(char *buffer, uint16_t index, const char *str);
static uint16_t UART4_AppendFloat3(char *buffer, uint16_t index, float value);
static void UART4_SendVehicleData(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ============================================================
 * 角度限制到 -180~180°
 * ============================================================ */
static float WrapAngle180(float angle)
{
    while (angle > 180.0f)
        angle -= 360.0f;

    while (angle < -180.0f)
        angle += 360.0f;

    return angle;
}

/* ============================================================
 * 小车统一运动接口
 *
 * 输入：
 *   Vx：小车中心线速度 m/s
 *   Wz：小车车体角速度 rad/s
 *
 * 符号约定：
 *   Wz < 0 左转
 *   Wz > 0 右转
 *
 * A = 左后轮
 * B = 右后轮
 * ============================================================ */
static void Vehicle_SetMotion(float Vx, float Wz)
{
    /* 保存目标 */
    target_speedVx = Vx;
    target_Wz = Wz;

    /* 左右后轮目标速度 */
    target_speedA = target_speedVx + (WHEEL_TRACK / 2.0f) * target_Wz;
    target_speedB = target_speedVx - (WHEEL_TRACK / 2.0f) * target_Wz;

    /* 阿克曼右前轮目标角度 */
    if (fabsf(target_Wz) > WZ_ZERO_THRESHOLD && fabsf(target_speedVx) > 0.001f)
    {
        target_alpha = atanf(WHEELBASE / (target_speedVx / target_Wz - WHEEL_TRACK / 2.0f));
    }
    else
    {
        target_alpha = 0.0f;
    }

    /* 舵角限幅 */
    if (target_alpha > 0.32f)
        target_alpha = 0.32f;

    if (target_alpha < -0.32f)
        target_alpha = -0.32f;

    /* 电机前馈 */
    if (fabsf(target_speedA) > 0.001f)
        current_PWM_A = target_speedA * MOTOR_FF_K_A + MOTOR_FF_B_A;
    else
        current_PWM_A = 0.0f;

    if (fabsf(target_speedB) > 0.001f)
        current_PWM_B = target_speedB * MOTOR_FF_K_B + MOTOR_FF_B_B;
    else
        current_PWM_B = 0.0f;

    /* 清空电机PID历史误差 */
    errorA[0] = errorA[1] = errorA[2] = 0.0f;
    errorB[0] = errorB[1] = errorB[2] = 0.0f;

    /* 目前没有舵角传感器，current_alpha暂时代表实际下发给舵机的角度 */
    current_alpha = target_alpha;

    /* 执行输出 */
    Servo_SetFrontWheelAngle(target_alpha);
    Motor_SetBothPWM(current_PWM_A, current_PWM_B);
}

/* ============================================================
 * Alpha -> Wz
 *
 * 上层如果直接给右前轮转角：$ALPHA,Vx,Alpha#
 *
 * 已知：alpha = atan(L / (R - W/2))
 * 反解：R = L/tan(alpha) + W/2
 * 然后：Wz = Vx/R
 * ============================================================ */
static float Vehicle_AlphaToWz(float Vx, float Alpha)
{
    float R;

    /* Alpha≈0认为直线 */
    if (fabsf(Alpha) < 0.001f)
        return 0.0f;

    /* 舵角限幅 */
    if (Alpha > 0.32f)
        Alpha = 0.32f;

    if (Alpha < -0.32f)
        Alpha = -0.32f;

    /* 阿克曼车Vx=0时无法靠前轮转角原地旋转 */
    if (fabsf(Vx) < 0.001f)
        return 0.0f;

    /* 转弯半径 */
    R = WHEELBASE / tanf(Alpha) + WHEEL_TRACK / 2.0f;

    if (fabsf(R) < 0.001f)
        return 0.0f;

    /* 转换成等效车体角速度 */
    return Vx / R;
}

/* ============================================================
 * 从UART4环形buffer取一个Byte
 * ============================================================ */
static uint8_t UART4_ReadByte(uint8_t *data)
{
    if (uart4_rx_tail == uart4_rx_head)
        return 0;

    *data = uart4_rx_ring[uart4_rx_tail];

    uart4_rx_tail++;

    if (uart4_rx_tail >= UART4_RX_RING_SIZE)
        uart4_rx_tail = 0;

    return 1;
}

/* ============================================================
 * 解析控制帧正文
 *
 * 模式1：WZ,0.50,1.00
 * 模式2：ALPHA,0.50,0.20
 *
 * $ 和 # 已经由上一级状态机处理。
 * ============================================================ */
static uint8_t UART4_ParseFrame(const char *frame, float *vx, float *value, uint8_t *mode)
{
    const char *p;
    char *end_ptr;

    /* 判断协议类型 */
    if (strncmp(frame, "WZ,", 3) == 0)
    {
        *mode = UART_CMD_WZ;
        p = frame + 3;
    }
    else if (strncmp(frame, "ALPHA,", 6) == 0)
    {
        *mode = UART_CMD_ALPHA;
        p = frame + 6;
    }
    else
    {
        return 0;
    }

    /* Vx */
    *vx = strtof(p, &end_ptr);
    if (end_ptr == p)
        return 0;

    while (*end_ptr == ' ' || *end_ptr == '\t')
        end_ptr++;

    if (*end_ptr != ',')
        return 0;

    end_ptr++;

    /* Wz / Alpha */
    p = end_ptr;
    *value = strtof(p, &end_ptr);

    if (end_ptr == p)
        return 0;

    while (*end_ptr == ' ' || *end_ptr == '\t')
        end_ptr++;

    /* 后面不能有其他正文 */
    if (*end_ptr != '\0')
        return 0;

    return 1;
}

/* ============================================================
 * UART4控制任务
 *
 * 协议1：$WZ,Vx,Wz#
 * 协议2：$ALPHA,Vx,Alpha#
 *
 * 示例：
 *   $WZ,0.50,1.00#
 *   $ALPHA,0.50,0.20#
 *   $WZ,0.00,0.00#
 *
 * 不需要换行。
 * ============================================================ */
static void UART4_CommandTask(void)
{
    uint8_t data;
    uint8_t mode;
    float vx;
    float value;
    float wz;

    while (UART4_ReadByte(&data))
    {
        /* 帧头 */
        if (data == '$')
        {
            uart4_receiving = 1;
            uart4_frame_index = 0;
        }
        /* 帧尾 */
        else if (data == '#' && uart4_receiving)
        {
            uart4_frame[uart4_frame_index] = '\0';

            if (UART4_ParseFrame(uart4_frame, &vx, &value, &mode))
            {
                if (mode == UART_CMD_WZ)
                {
                    wz = value;
                    uart4_command_alpha = 0.0f;
                }
                else if (mode == UART_CMD_ALPHA)
                {
                    uart4_command_alpha = value;
                    wz = Vehicle_AlphaToWz(vx, value);
                }
                else
                {
                    uart4_receiving = 0;
                    uart4_frame_index = 0;
                    continue;
                }

                /* 保存当前命令 */
                uart4_command_mode = mode;
                uart4_command_vx = vx;
                uart4_command_wz = wz;

                /* 统一进入底盘Vx/Wz控制接口 */
                Vehicle_SetMotion(vx, wz);

                /* 刷新通信看门狗 */
                uart4_last_command_tick = HAL_GetTick();
                uart4_command_received = 1;
                uart4_timeout_stopped = 0;
            }

            uart4_receiving = 0;
            uart4_frame_index = 0;
        }
        /* 帧正文 */
        else if (uart4_receiving)
        {
            /* 即使串口软件额外发CR/LF也忽略 */
            if (data == '\r' || data == '\n')
                continue;

            if (uart4_frame_index < UART4_FRAME_SIZE - 1U)
            {
                uart4_frame[uart4_frame_index++] = (char)data;
            }
            else
            {
                /* 帧过长，直接丢弃 */
                uart4_receiving = 0;
                uart4_frame_index = 0;
            }
        }
    }

    /* 通信超时保护：收到过有效命令以后，超过300ms没收到新命令自动停车 */
    if (uart4_command_received &&
        HAL_GetTick() - uart4_last_command_tick > UART4_COMMAND_TIMEOUT)
    {
        if (!uart4_timeout_stopped)
        {
            Vehicle_SetMotion(0.0f, 0.0f);
            uart4_timeout_stopped = 1;
        }
    }
}

/* ============================================================
 * 向字符串buffer后面追加字符串
 * ============================================================ */
static uint16_t UART4_AppendString(char *buffer, uint16_t index, const char *str)
{
    while (*str != '\0' && index < UART4_TX_SIZE - 1U)
    {
        buffer[index++] = *str++;
    }

    return index;
}

/* ============================================================
 * float -> ASCII，固定保留3位小数
 *
 * 例如：
 *   0.5     -> 0.500
 *   -0.0312 -> -0.031
 *   1.2356  -> 1.236
 *
 * 不使用sprintf，避免引入浮点printf库。
 * ============================================================ */
static uint16_t UART4_AppendFloat3(char *buffer, uint16_t index, float value)
{
    int32_t scaled;
    uint32_t integer_part;
    uint32_t decimal_part;
    char temp[12];
    uint8_t temp_index = 0;

    /* 四舍五入到0.001 */
    if (value >= 0.0f)
        scaled = (int32_t)(value * 1000.0f + 0.5f);
    else
        scaled = (int32_t)(value * 1000.0f - 0.5f);

    /* 负数 */
    if (scaled < 0)
    {
        if (index < UART4_TX_SIZE - 1U)
            buffer[index++] = '-';

        scaled = -scaled;
    }

    integer_part = (uint32_t)scaled / 1000U;
    decimal_part = (uint32_t)scaled % 1000U;

    /* 整数部分转字符串 */
    if (integer_part == 0U)
    {
        if (index < UART4_TX_SIZE - 1U)
            buffer[index++] = '0';
    }
    else
    {
        while (integer_part > 0U && temp_index < sizeof(temp))
        {
            temp[temp_index++] = (char)('0' + integer_part % 10U);
            integer_part /= 10U;
        }

        while (temp_index > 0U)
        {
            if (index >= UART4_TX_SIZE - 1U)
                break;

            buffer[index++] = temp[--temp_index];
        }
    }

    /* 小数点 */
    if (index < UART4_TX_SIZE - 1U)
        buffer[index++] = '.';

    /* 固定3位小数 */
    if (index < UART4_TX_SIZE - 1U)
        buffer[index++] = (char)('0' + decimal_part / 100U);

    if (index < UART4_TX_SIZE - 1U)
        buffer[index++] = (char)('0' + (decimal_part / 10U) % 10U);

    if (index < UART4_TX_SIZE - 1U)
        buffer[index++] = (char)('0' + decimal_part % 10U);

    return index;
}

/* ============================================================
 * 上传车辆实时数据
 *
 * 协议：$DATA,VL,VR,VX,WZ,ALPHA#
 *
 * 数据意义：
 *   VL：左后轮实际编码器速度 m/s
 *   VR：右后轮实际编码器速度 m/s
 *   VX：实际车体中心速度 m/s
 *   WZ：根据实际左右轮速度反算的车体角速度 rad/s
 *   ALPHA：当前右前轮下发角度 rad
 *
 * 例如：$DATA,0.498,0.503,0.501,-0.031,0.200#
 * ============================================================ */
static void UART4_SendVehicleData(void)
{
    uint16_t index = 0;

    /* UART4仍在发送上一次状态帧时，绝对不改写它使用的发送缓冲区。 */
    if (uart4_tx_busy) { uart4_tx_skip_count++; return; }

    /* 根据编码器实际轮速计算车体状态 */
    current_vehicle_vx = (current_speedA + current_speedB) / 2.0f;
    current_vehicle_wz = (current_speedA - current_speedB) / WHEEL_TRACK;

    index = UART4_AppendString(uart4_tx_buffer, index, "$DATA,");

    /* 左轮速 */
    index = UART4_AppendFloat3(uart4_tx_buffer, index, current_speedA);
    uart4_tx_buffer[index++] = ',';

    /* 右轮速 */
    index = UART4_AppendFloat3(uart4_tx_buffer, index, current_speedB);
    uart4_tx_buffer[index++] = ',';

    /* 中心速度 */
    index = UART4_AppendFloat3(uart4_tx_buffer, index, current_vehicle_vx);
    uart4_tx_buffer[index++] = ',';

    /* 实际Wz */
    index = UART4_AppendFloat3(uart4_tx_buffer, index, current_vehicle_wz);
    uart4_tx_buffer[index++] = ',';

    /* 当前右前轮角度 */
    index = UART4_AppendFloat3(uart4_tx_buffer, index, current_alpha);

    if (index >= UART4_TX_SIZE - 2U) { uart4_tx_skip_count++; return; }
    /* 追加帧尾，使用中断发送。 */
    uart4_tx_buffer[index++] = '#';
    uart4_tx_buffer[index] = '\0';
    uart4_tx_busy = 1;
    if (HAL_UART_Transmit_IT(&huart4, (uint8_t *)uart4_tx_buffer, index) != HAL_OK)
    {
        uart4_tx_busy = 0;
        uart4_tx_skip_count++;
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
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  MX_UART4_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */

    /* BSP初始化 */
    Motor_Init();
    Encoder_Init();
    Servo_Init();
    OLED_Init();

    /* MPU6050 */
    mpu_init_status = BSP_MPU6050_Init();

    if (mpu_init_status == 0)
    {
        BSP_MPU6050_Update();
        current_yaw = BSP_MPU6050_GetYaw();
        yaw = current_yaw;
    }

    OLED_ShowDetail();

    /* 轮径：编码器脉冲 -> 车速 / 里程 */
    Encoder_SetBothWheelDiameter(WHEEL_DIAMETER_M);

    /* 上电停车 */
    Vehicle_SetMotion(0.0f, 0.0f);

    /* UART4开始中断接收 */
    if (HAL_UART_Receive_IT(&huart4, &uart4_rx_byte, 1) != HAL_OK)
    {
        Error_Handler();
    }

    /* TIM5 5ms */
    if (HAL_TIM_Base_Start_IT(&htim5) != HAL_OK)
    {
        Error_Handler();
    }

    oled_tick = HAL_GetTick();
    uart4_upload_tick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* 1. 接收上层命令 */
        UART4_CommandTask();

        /* 2. 20Hz向上层上传底盘实时数据 */
        if (HAL_GetTick() - uart4_upload_tick >= UART4_UPLOAD_PERIOD)
        {
            uart4_upload_tick = HAL_GetTick();
            UART4_SendVehicleData();
        }

        /* 3. OLED 100ms刷新 */
        if (HAL_GetTick() - oled_tick >= 100U)
        {
            oled_tick = HAL_GetTick();

            OLED_ShowFloat(50, 1, current_speedA, 2);
            OLED_ShowFloat(50, 2, current_rpmA, 2);
            OLED_ShowFloat(50, 4, yaw_relative_deg, 2);
            OLED_ShowFloat(50, 5, current_speedB, 2);
            OLED_ShowFloat(50, 6, current_rpmB, 2);
            OLED_ShowSignedNumber(50, 8, Motor_GetCurrentPWM_A(), 4);
        }
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
}

/* USER CODE BEGIN 4 */

/* ============================================================
 * UART4 RX完成回调
 *
 * 这里只：
 *   1. 收Byte
 *   2. 塞ring buffer
 *   3. 继续下一Byte
 * 不进行协议解析。
 * ============================================================ */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint16_t next_head;

    if (huart != &huart4)
        return;

    uart4_rx_count++;

    next_head = uart4_rx_head + 1U;

    if (next_head >= UART4_RX_RING_SIZE)
        next_head = 0;

    /* 环形buffer没满 */
    if (next_head != uart4_rx_tail)
    {
        uart4_rx_ring[uart4_rx_head] = uart4_rx_byte;
        uart4_rx_head = next_head;
    }

    /* 重新开启下一Byte接收 */
    HAL_UART_Receive_IT(&huart4, &uart4_rx_byte, 1);
}

/* UART4非阻塞发送完成后允许下一帧更新发送buffer。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart4) uart4_tx_busy = 0;
}

/* 串口接收出错时重新使能接收。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart4) HAL_UART_Receive_IT(&huart4, &uart4_rx_byte, 1);
}

/* ============================================================
 * TIM5
 * 200Hz = 5ms
 * 编码器 + 电机速度PID
 * ============================================================ */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM5)
    {
        /* 编码器更新 */
        Encoder_UpdateSpeed();

        /* A左轮 */
        current_speedA = Encoder_GetSpeed(ENCODER_A);
        current_rpmA   = Encoder_GetRPM(ENCODER_A);
        distA          = Encoder_GetTotalDistance(ENCODER_A);

        /* B右轮 */
        current_speedB = Encoder_GetSpeed(ENCODER_B);
        current_rpmB   = Encoder_GetRPM(ENCODER_B);
        distB          = Encoder_GetTotalDistance(ENCODER_B);

        /* A轮误差 */
        errorA[2] = errorA[1];
        errorA[1] = errorA[0];
        errorA[0] = target_speedA - current_speedA;

        /* B轮误差 */
        errorB[2] = errorB[1];
        errorB[1] = errorB[0];
        errorB[0] = target_speedB - current_speedB;

        /* 电机PID */
        setSpeed_byPID(errorA, current_PWM_A, errorB, current_PWM_B);

        current_PWM_A = return_current_PWMA();
        current_PWM_B = return_current_PWMB();

        /* MPU航向补偿目前保持关闭 */
        imu_update_flag = 0;
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
