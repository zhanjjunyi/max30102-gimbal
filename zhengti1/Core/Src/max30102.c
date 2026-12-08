/* ============================================================================
 * 【学习导读】max30102.c —— MAX30102 传感器驱动
 * ----------------------------------------------------------------------------
 * 文件位置：Core/Src/max30102.c（自定义文件，CubeMX 不会生成也不会覆盖）
 * 依赖：CubeMX 生成的 i2c.c 里的 hi2c1（PB6=SCL，PB7=SDA，100kHz）
 *
 * 什么是"驱动"？就是"芯片手册 → C 代码"的翻译工作。
 * 芯片手册告诉你：往地址 0x0A 写 0x27 就能设置成 100Hz 采样。
 * 驱动把这些操作封装成 max30102_init() 这样的函数，别人不用翻手册。
 *
 * I2C 通信的两种基本操作（本文件只用这两种）：
 *   写寄存器：START → 器件地址(写) → 寄存器地址 → 数据 → STOP
 *   读寄存器：START → 器件地址(写) → 寄存器地址 → 重新 START → 器件地址(读) → 数据 → STOP
 * HAL 库已经把它们封装成 HAL_I2C_Mem_Write / HAL_I2C_Mem_Read，我们直接调用。
 * ==========================================================================*/
#include "max30102.h"

/* ---- 第 1 步：把手册里的"数字"定义成有名字的宏 --------------------------------
 * 好处：代码里写 REG_FIFO_DATA 比写 0x07 容易看懂；以后查手册改值只改一处。
 */
#define MAX30102_ADDR            (0x57U << 1)   /* 7 位地址 0x57 左移一位，见下方说明 */
#define MAX30102_PART_ID         0x15U          /* 器件 ID 寄存器(0xFF) 应该读到的值 */
#define MAX30102_I2C_TIMEOUT_MS  100U           /* 每次 I2C 操作最多等 100ms，超时就放弃 */
#define MAX30102_RESET_WAIT_MS   100U           /* 复位最多轮询 100 次（每次 1ms） */
/* MAX30102_MAX_READ_NUM 定义在 max30102.h：单次最多读 16 组，一组 6 字节 */
#define MAX30102_SAMPLE_BYTES    6U             /* FIFO 里一组样本 = 红光3字节 + 红外3字节 */

/* 为什么地址要左移一位？
 * I2C 总线上传输的是 8 位：高 7 位是器件地址，最低位是读写标志（0=写 1=读）。
 * 手册给的 0x57 是不含读写位的 7 位地址。HAL 接口要求传入"左移后的 8 位形式"，
 * 它会在最低位自动填上读写位。所以写 (0x57 << 1) = 0xAE。
 */

/* 寄存器地址（见 MAX30102 数据手册寄存器表）*/
#define REG_FIFO_WR_PTR   0x02U     /* FIFO 写指针：传感器写到第几组了 */
#define REG_FIFO_RD_PTR   0x04U     /* FIFO 读指针：我们读到第几组了 */
#define REG_FIFO_DATA     0x07U     /* FIFO 数据口：从这里连续读，每读 1 字节地址自动 +1 */
#define REG_FIFO_CONFIG   0x08U     /* FIFO 配置 */
#define REG_MODE_CONFIG   0x09U     /* 模式配置 */
#define REG_SPO2_CONFIG   0x0AU     /* SpO2 配置：LED 量程、采样率、脉宽 */
#define REG_LED1_PA       0x0CU     /* LED1（红光）电流 */
#define REG_LED2_PA       0x0DU     /* LED2（红外）电流 */
#define REG_PART_ID       0xFFU     /* 器件 ID */

/* REG_FIFO_CONFIG：bit7 FIFO_RST，bit[6:5] 采样平均，bit4 循环覆盖使能 */
#define FIFO_CFG_RESET     0x80U    /* 只置 bit7：把读写指针清零，丢掉旧数据 */
#define FIFO_CFG_NO_AVG    0x10U    /* 不平均(bit6:5=00) + FIFO 满了新数据覆盖旧数据(bit4=1) */

/* REG_MODE_CONFIG：bit6 复位，bit[1:0] 工作模式 */
#define MODE_RESET         0x40U
#define MODE_SPO2_RED_IR   0x03U    /* SpO2 模式：红光 + 红外交替亮 */

/* REG_SPO2_CONFIG：LED 电流量程 15.6mA(bit6:5=01) + 100Hz(bit4:2=001) + 411us 脉宽 18 位(bit1:0=11)
 * 手册规定 100Hz 采样必须用 411us 脉宽，411us 脉宽对应 18 位数据，三者是绑定的。
 * 拼成二进制 001 001 11 = 0x27 */
#define SPO2_CFG_VALUE     0x27U

#define LED_CURRENT        0x64U    /* LED 电流 0x64 = 100，范围 0~255，越大越亮、耗电越多 */

/* hi2c1 这个变量定义在 CubeMX 生成的 i2c.c 里。
 * extern 的意思是"这个变量在别的文件里，这里只是告诉编译器有它"。 */
extern I2C_HandleTypeDef hi2c1;

/* ---- 第 2 步：两个最底层的"工具函数" -----------------------------------------
 * 后面所有操作都靠这两个函数完成。static 表示只在本文件内部用，别的文件看不到。
 */

/* 写单个寄存器：往传感器的 reg 地址写入一个字节 value
 * I2C_MEMADD_SIZE_8BIT：寄存器地址本身占 1 字节 */
static HAL_StatusTypeDef max30102_write_reg(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c1, MAX30102_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                             &value, 1U, MAX30102_I2C_TIMEOUT_MS);
}

/* 从 reg 开始连续读 len 字节（FIFO 读取必须用连续读，地址自增）
 * 读 1 字节也是它，len 填 1 即可 */
static HAL_StatusTypeDef max30102_read_regs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1, MAX30102_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                            buf, len, MAX30102_I2C_TIMEOUT_MS);
}

/* ---- 第 3 步：软复位 ----------------------------------------------------------
 * 往 0x09 写 0x40 触发复位。复位是芯片内部自己完成的，需要一点时间。
 * 芯片约定：复位完成后这一位会自动变回 0。所以我们每 1ms 读一次，读到 0 就说明复位完成。
 * 这种"反复查询直到满足条件"的写法叫"轮询"。
 */
static HAL_StatusTypeDef max30102_reset(void)
{
    uint8_t value = 0U;
    uint32_t i;
    HAL_StatusTypeDef status;

    status = max30102_write_reg(REG_MODE_CONFIG, MODE_RESET);
    if (status != HAL_OK)
    {
        return status;                 /* 写都写不进去：总线有问题，直接上报 */
    }

    for (i = 0U; i < MAX30102_RESET_WAIT_MS; i++)
    {
        HAL_Delay(1U);                 /* 等 1ms 再查。只有初始化阶段才用这种阻塞延时 */
        status = max30102_read_regs(REG_MODE_CONFIG, &value, 1U);
        if (status != HAL_OK)
        {
            return status;
        }
        if ((value & MODE_RESET) == 0U) /* 用按位与只看 bit6，其它位不管 */
        {
            return HAL_OK;            /* 复位位已清零：复位完成 */
        }
    }

    return HAL_TIMEOUT;                /* 等了 100ms 还没完成：按超时处理 */
}

/* ---- 第 4 步：配置工作参数 ------------------------------------------------------
 * 每一步都检查返回值，任何一步失败立刻返回，不继续往下做。
 * 原则："能跑就行"在医疗相关项目里是不行的，配置没写成功却当成功，后面读到的都是假数据。
 */
static HAL_StatusTypeDef max30102_config(void)
{
    HAL_StatusTypeDef status;

    status = max30102_write_reg(REG_FIFO_CONFIG, FIFO_CFG_RESET);  /* 清空 FIFO 指针，丢掉复位前的旧数据 */
    if (status != HAL_OK)
    {
        return status;
    }
    status = max30102_write_reg(REG_FIFO_CONFIG, FIFO_CFG_NO_AVG); /* 采样不平均，保持 100Hz 原始数据 */
    if (status != HAL_OK)
    {
        return status;
    }
    status = max30102_write_reg(REG_SPO2_CONFIG, SPO2_CFG_VALUE); /* 100Hz、18 位、LED 量程 */
    if (status != HAL_OK)
    {
        return status;
    }
    status = max30102_write_reg(REG_LED1_PA, LED_CURRENT);          /* 红光 LED 电流 */
    if (status != HAL_OK)
    {
        return status;
    }
    status = max30102_write_reg(REG_LED2_PA, LED_CURRENT);         /* 红外 LED 电流 */
    if (status != HAL_OK)
    {
        return status;
    }
    /* 切模式放最后：写完这一句传感器就开始采样。其它参数必须在这之前写好 */
    return max30102_write_reg(REG_MODE_CONFIG, MODE_SPO2_RED_IR);
}

/* ---- 第 5 步：初始化总入口 ------------------------------------------------------
 * main.c 上电时只调用这一个函数。顺序：先确认"人在线"，再复位，再配置。
 */
HAL_StatusTypeDef max30102_init(void)
{
    uint8_t part_id = 0U;
    HAL_StatusTypeDef status;

    /* 1. 读器件 ID：总线上没人应答返回 HAL_ERROR/HAL_TIMEOUT，ID 不对也按失败处理。
     *    这一步相当于"点名"：读不到或者答的不是 0x15，说明没接好、没供电或者不是这颗芯片 */
    status = max30102_read_regs(REG_PART_ID, &part_id, 1U);
    if (status != HAL_OK)
    {
        return status;
    }
    if (part_id != MAX30102_PART_ID)
    {
        return HAL_ERROR;
    }

    /* 2. 复位：让芯片回到一个已知的干净状态，不受上次断电前的配置影响 */
    status = max30102_reset();
    if (status != HAL_OK)
    {
        return status;
    }

    /* 3. 配置：按我们的需求设置采样参数 */
    return max30102_config();
}

/* ---- 第 6 步：读 FIFO（主循环每 20ms 调一次）------------------------------------
 * 什么是 FIFO？可以想象成传感器内部的一条"传送带"：它每 10ms 采一组数据放上去，
 * 我们定期来取。我们取得慢一点也没关系，数据不会丢（最多存 32 组）。
 *
 * 两个指针：写指针 WR = 传感器已经放到第几组；读指针 RD = 我们已经取到第几组。
 * WR - RD 就是"还没取走的组数"。
 */
HAL_StatusTypeDef max30102_read(max30102_sample_t *buf, uint8_t max_num, uint8_t *num)
{
    /* 0x02 写指针、0x03 溢出计数、0x04 读指针。三个寄存器地址挨着，一次读 3 字节最省总线时间 */
    uint8_t ptr[3];
    uint8_t data[MAX30102_MAX_READ_NUM * MAX30102_SAMPLE_BYTES];  /* 原始字节缓冲区：16组 × 6字节 = 96 字节 */
    uint8_t count;
    uint8_t i;
    const uint8_t *p;
    HAL_StatusTypeDef status;

    /* 防御式编程：调用方传了空指针，直接报错，不去读会崩溃的地址 */
    if ((buf == NULL) || (num == NULL) || (max_num == 0U))
    {
        return HAL_ERROR;
    }
    *num = 0U;                          /* 先把输出清零，出错时调用方看到的是 0 组而不是垃圾值 */

    /* 1. 用 写指针 - 读指针 算 FIFO 里有几组样本。
     *    指针是 5 位的（0~31 循环），所以 & 0x1F 只保留低 5 位。
     *    两个 5 位数直接相减再取低 5 位，即使写指针绕回 0 也能算对（这是循环队列的技巧） */
    status = max30102_read_regs(REG_FIFO_WR_PTR, ptr, 3U);
    if (status != HAL_OK)
    {
        return status;
    }
    count = (uint8_t)((ptr[0] - ptr[2]) & 0x1FU);
    if (count == 0U)
    {
        return HAL_OK;                  /* 暂时没有新数据：不是错误 */
    }
    if (count > MAX30102_MAX_READ_NUM)
    {
        count = MAX30102_MAX_READ_NUM;  /* 积压太多分几次读，下次继续 */
    }
    if (count > max_num)
    {
        count = max_num;                /* 不能超过调用方的数组大小，否则会写越界 */
    }

    /* 2. 一次把 count 组样本连续读出来，避免逐组读占用太多总线时间 */
    status = max30102_read_regs(REG_FIFO_DATA, data, (uint16_t)count * MAX30102_SAMPLE_BYTES);
    if (status != HAL_OK)
    {
        return status;
    }

    /* 3. 拆字节。每组 6 字节：前 3 字节红光，后 3 字节红外，每个值 18 位。
     *    一个字节 8 位，3 个字节共 24 位，高 6 位永远是 0，所以实际 18 位。
     *    拼法（以红光为例）：p[0] 是最高 8 位 → 左移 16 位；p[1] 是中间 8 位 → 左移 8 位；
     *    p[2] 是最低 8 位。然后用按位或 | 把三段拼在一起。
     *    (uint32_t) 是先把 8 位数据转成 32 位，否则左移 16 位会溢出丢数据。 */
    for (i = 0U; i < count; i++)
    {
        p = &data[(uint16_t)i * MAX30102_SAMPLE_BYTES];
        buf[i].red = ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | (uint32_t)p[2];
        buf[i].ir  = ((uint32_t)p[3] << 16) | ((uint32_t)p[4] << 8) | (uint32_t)p[5];
    }
    *num = count;                       /* 把实际组数"带出来"给调用方 */

    return HAL_OK;
}
